"""The scene model: what the harness believes is on the table, kept across the whole run.

Objects come from perception (boxes fitted to what the scene camera sees, re-measured around every
motion) and from the agent (segment() from a pixel, define_object() from numbers; perception never
replaces those). Each has an id that stays with it while it is pushed, picked, carried and put
down. The model is mirrored into MoveIt's planning scene as collision objects, so every plan is
checked against it, and the object in the jaws is attached to the gripper.

The model's state and rules are scene_model.py; this file is the agent's calls, the cameras and the
adapter that sends the model's changes to MoveIt.

Calls follow so101-amp (objects, reperceive, segment, define_object, forget_object), which follows
Apple's AMP1.
"""

import math
import time

import cv2
import numpy as np

from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneWorld
from shape_msgs.msg import SolidPrimitive

from . import geometry as G
from .perception import boxes as P
from .perception import geom
from .perception.boxes import Obj
from .cameras import Camera
from .perception.camera import height_map
from .rpc import HarnessError
from .scene_model import ArmScene, SceneModel
from .world import RealWorld

PROTECTED = {"table"}


class SceneMixin:
    # ------------------------------------------------------------------ setup
    def _init_scene(self, world=None):
        # in the cell every arm looks at one scene model through its own view (what it holds and may touch is its own)
        self.scene = ArmScene(self.shared.scene.model if self.shared else SceneModel(), self.name) if self.in_cell else SceneModel()
        self._grasp = None  # the newest grasp proposal, for the viewer
        self._looked_t = 0.0
        self.world, self.cams = RealWorld(), {}  # world.py; cams: name -> Camera: 'scene' (perception), 'overhead' (watches the gripper marker while calibrating), 'wrist'
        pc = self.cfg.get("perception", {})
        self.segmenter = pc.get("segmenter", "colour")
        self.prompts = pc.get("prompts", [])  # with segmenter sam3: what perception asks SAM 3 for in every look ("cube", ...)
        backend = world or pc.get("backend", "none")
        if backend == "sim":
            from .simworld import SimWorld
            s = dict(self.cfg.get("sim", {}))
            boxes = s.pop("boxes", [])
            self.world = SimWorld(n_joints=len(self.arm.joints), jaw_max=self.cfg["gripper"]["jaw_max_m"], table_z=self.cfg["table_z"], **s)
            self.cams["scene"] = Camera(self.world, T=self.world.T_world_cam_believed)
            for b in boxes:
                self.world.add_box(**b)
        elif backend == "ros":
            from .roscam import RosCamera
            self.cams["scene"] = Camera(RosCamera(self.ros.node, **pc["scene"]))
            if pc.get("wrist"):
                self.cams["wrist"] = Camera(RosCamera(self.ros.node, pc["wrist"]["rgb_topic"], pc["wrist"]["info_topic"]), on_tool=True, nominal=self._wrist_nominal)
            if pc.get("overhead"):
                self.cams["overhead"] = Camera(RosCamera(self.ros.node, **pc["overhead"]))
        elif backend != "none":
            raise HarnessError(f"perception backend must be sim, ros or none, not {backend!r}")
        self._init_calib()
        if self.shared is None:
            self.ros.clear_scene()   # nothing from an earlier server stays in MoveIt: this server's model starts empty
        self._add_table()

    def _add_table(self):
        if self.in_cell and self.shared is not None:   # one table for the cell: the first arm's harness put it there
            self._table = self.shared._table
            self.ros.set_allowed("table", self._table_links(), True)
            return
        z = self.cfg["table_z"]
        self._table = Obj("table", "table", (176, 196, 214), np.array([0.0 if self.in_cell else 0.2, 0.0, z - 0.026]), np.array([1.2, 1.2, 0.05]), 0.0, z - 0.051, source="harness", kind="table")
        self.ros.apply_scene(PlanningScene(world=PlanningSceneWorld(collision_objects=[self._co(self._table)])))
        self.ros.set_allowed("table", self._table_links(), True)   # the base stands on it

    def _table_links(self):
        """The links that stand on the table and may touch it: `table_links` in the config, else the base."""
        return list(self.cfg.get("table_links") or [self.cfg.get("base_link", "base_link")])

    def _region(self):
        """The part of the table this arm looks at for objects: its workspace box and 5 cm around, as ((x0, x1), (y0, y1)) in the
        frame positions are given in (in the cell the box is turned with the arm's base: the rectangle around it, cut to the cell's area)."""
        ws = self.cfg["workspace"]
        c = np.array([[x, y, 0.0, 1.0] for x in (ws["x"][0] - 0.05, ws["x"][1] + 0.05) for y in (ws["y"][0] - 0.05, ws["y"][1] + 0.05)]) @ self.T_wb.T
        (x0, x1), (y0, y1) = (float(c[:, 0].min()), float(c[:, 0].max())), (float(c[:, 1].min()), float(c[:, 1].max()))
        a = self.cfg.get("cell_area")   # in the cell: never past the table between the arms (cell.yaml `area`)
        if a:
            x0, x1, y0, y1 = max(x0, a["x"][0]), min(x1, a["x"][1]), max(y0, a["y"][0]), min(y1, a["y"][1])
        return (x0, x1), (y0, y1)

    # ------------------------------------------------------------------ the arm's outline
    def capsules(self, q: dict, offsets=None) -> list:
        """The arm as line segments with a radius: (p0, p1, radius, name). For masking it out of the picture."""
        links = self.cfg.get("capsule_links") or self.arm.links
        F = self.arm.pose(q, offsets, links)
        r = self.cfg.get("arm_radius", 0.028)
        caps = [(F[a][:3, 3], F[b][:3, 3], r, b) for a, b in zip(links, links[1:])]
        caps[-1] = (*caps[-1][:2], self.cfg.get("gripper_radius", 0.04), "gripper")
        T_tm = getattr(self, "T_tcp_marker", None)
        if T_tm is not None:   # the camera mount and its tag plate branch off the chain: a tube from the gripper's base to where calibration found the tag
            tag = (F[links[-1]] @ np.asarray(T_tm))[:3, 3]
            caps.append((caps[-1][0], tag, self.cfg.get("tag_mount_radius", 0.03), "tag mount"))
        return caps

    def _sync_world(self):
        def outline(off):
            q = self.q_now()
            return self.arm.pose(q, off), self.capsules(q, off)
        self.world.follow(outline)

    # ------------------------------------------------------------------ cameras
    def _cam(self, cam, posed=True):
        """The picture source for 'scene' (perception), 'wrist' or 'overhead' (calibration); `posed`: its place in the robot's frame must be known."""
        src = self.cams.get(cam)
        if src is None:
            raise HarnessError(f"no camera {cam!r} is set up (cameras: 'scene', 'wrist', 'overhead'; start the server with --world sim or --world ros, "
                               "or define objects by hand with define_object)")
        if posed and src.T is None:
            raise HarnessError(f"the {cam} camera's pose is not known yet: run calibrate_{'wrist' if cam == 'wrist' else 'scene'}() (rgb() works without it)")
        return src

    def _scene_only(self, cam):
        self._cam(cam)
        if cam != "scene":
            raise HarnessError("only the scene camera measures objects on the table")

    def rgb(self, cam="scene", fresh=True):
        """The camera's picture now, BGR uint8 (h, w, 3). Not `fresh`: the newest one it has, without waiting for the next."""
        src = self._cam(cam, posed=False)
        self._sync_world()
        return src.rgb(fresh)

    def depth(self, cam="scene", fresh=True):
        """Depth aligned to the picture: metres along the optical axis, or None without a depth camera."""
        src = self._cam(cam, posed=False)
        self._sync_world()
        return src.depth(fresh)

    def height_map(self, cam="scene"):
        """Height above the table of what each pixel sees (m), or None without depth."""
        self._scene_only(cam)
        d = self.depth(cam)
        c = self.cams["scene"]
        return None if d is None else height_map(d, c.model, c.T, self.cfg["table_z"])

    @staticmethod
    def _visible_area(cam, table_z, n=8, far=1.5):
        """The border of what a camera sees of the table: where the edge of its picture meets the table plane, as a closed
        line of [x, y, z] points. Edge points whose rays miss the table, or meet it more than `far` m from the camera, are
        left out (a camera looking level sees to the horizon)."""
        w, h = cam.model.size
        s = np.linspace(0.0, 1.0, n, endpoint=False)
        edge = np.concatenate([np.column_stack([s * (w - 1), np.zeros(n)]), np.column_stack([np.full(n, w - 1.0), s * (h - 1)]),
                               np.column_stack([(1 - s) * (w - 1), np.full(n, h - 1.0)]), np.column_stack([np.zeros(n), (1 - s) * (h - 1)])])
        p = cam.model.to_plane(cam.T, edge, table_z)
        p = p[np.isfinite(p).all(axis=1)]
        p = p[np.hypot(*(p[:, :2] - cam.T[:2, 3]).T) <= far]
        return [] if len(p) < 3 else np.vstack([p, p[:1]]).round(4).tolist()

    def camera(self, cam="scene"):
        src, T = self._cam_pose(cam)
        return {"K": src.model.K.tolist(), "dist": src.model.dist.ravel().tolist(), "size": list(src.model.size), "T_world_cam": T.tolist(), "depth": src.has_depth}

    # ------------------------------------------------------------------ perception
    def _perceive(self, outlines=()):
        """`outlines`: masks to treat as objects in this look, besides what the configured prompts give."""
        c = self.cams.get("scene")
        if c is None or c.T is None:
            return
        img, depth = self.rgb(), self.depth()
        m, Tbc, tz = c.model, c.T, self.cfg["table_z"]
        Tcb = geom.inv(Tbc)
        q = self.q_now()
        T, own = self.arm.pose(q), self.capsules(q)
        g0, g1 = next(c for c in own if c[3] == "gripper")[:2]   # the jaws' tube (a calibrated arm's tag mount comes after it)
        caps = own + [c for h in self.peers if h is not self for c in h.capsules(q)]   # every arm of the cell is masked out of the picture
        (x0, x1), (y0, y1) = region = self._region()
        objs = {o.id: o for o in self.scene.all()}
        held_o = self.scene.carry(T)
        stacked = [{"xy": o.center[:2].copy(), "colour": P.colour_name(np.array(o.color[::-1])), "z": objs[o.on].top_z, "r": 0.03}
                   for o in objs.values() if o.on in objs and o.state != "held"]
        masks = ()
        if self.segmenter == "sam3" and self.prompts:  # whole outlines, white and tagged faces too; colour and depth fill in what it misses
            from .perception import sam
            masks = [mk for mk, _, _ in sam.segment_text(img, self.prompts) or []]
        masks = list(masks) + list(outlines)
        hm = height_map(depth, m, Tbc, tz) if depth is not None else None
        dets, notes = P.perceive(img, m, Tbc, tz, caps, region, stacked=stacked,
                                 occluders=[held_o.corners()] if held_o is not None else [], height_map=hm, masks=masks)
        for d in dets:  # a blob right at the gripper is the gripper or half hidden by it: never a new object
            if min(g0[2], g1[2]) - tz < d.top_z - tz + 0.06 and geom.seg_dist_xy(d.center[:2], g0[:2], g1[:2]) < 0.05:
                d.occluded = True
        under = [objs[o.on] for o in objs.values() if o.on in objs and o.state != "held"]
        for d in dets:  # what something stands on shows only its sides: keep the box measured when it stood free
            dn = P.colour_name(np.array(d.color[::-1]))
            if any(dn == P.colour_name(np.array(u.color[::-1])) and np.hypot(*(d.center[:2] - u.center[:2])) < 0.04 for u in under):
                d.keep_pose = True
        blockers = P.arm_mask(m, Tcb, caps, img.shape, 20, height_map=hm, table_z=tz)
        if held_o is not None:
            # the held object seen in the jaws reads, lifted to the table, as a box further along the camera's ray through
            # it: drop detections of its colour on the stretch of table from under the jaws to where that ray meets the table
            same = P.colour_name(np.array(held_o.color[::-1]))
            ray = T[:3, 3] - Tbc[:3, 3]
            far = T[:3, 3] + ray * (max(0.0, T[2, 3] - tz) / max(1e-6, -ray[2])) if ray[2] < -1e-6 else T[:3, 3]
            reach = max(held_o.size[:2]) / 2 + 0.03
            dets = [d for d in dets if not (P.colour_name(np.array(d.color[::-1])) == same and geom.seg_dist_xy(d.center[:2], T[:2, 3], far[:2]) < reach)]
            blockers |= cv2.dilate(P.box_mask(m, Tcb, held_o, img.shape).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
        # not finding an object is a reason to forget it only where this look could have found it: in this arm's region, in view
        self.scene.update(dets, unseen=lambda o: not (x0 <= o.center[0] <= x1 and y0 <= o.center[1] <= y1) or P.hidden_fraction(m, Tcb, o, blockers) > 0.3)
        self.scene.notes = notes
        self._looked_t = time.time()
        self._mirror()

    # ------------------------------------------------------------------ MoveIt's copy
    def _co(self, o, op=CollisionObject.ADD):
        """`o`: an object to add, or with op REMOVE the id of one to take out."""
        co = CollisionObject(id=o if op == CollisionObject.REMOVE else o.id, operation=op)
        co.header.frame_id = self.arm.frame
        if op == CollisionObject.REMOVE:
            return co
        s = [float(v) for v in o.size]
        if o.shape == "cylinder":
            prim = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[s[2], s[0] / 2])
        elif o.shape == "sphere":
            prim = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[s[0] / 2])
        else:
            prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=s)
        qx, qy, qz, qw = G.yaw_quat(math.radians(o.yaw_deg))
        co.primitives = [prim]
        co.primitive_poses = [Pose(position=Point(x=float(o.center[0]), y=float(o.center[1]), z=float(o.bottom_z + o.size[2] / 2)),
                                   orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))]
        return co

    def _mirror(self):
        """Send MoveIt what the scene model says its copy lacks."""
        gone, changed = self.scene.changes()
        cos = [self._co(i, CollisionObject.REMOVE) for i in gone] + [self._co(o) for o in changed]
        if cos:
            self.ros.apply_scene(PlanningScene(world=PlanningSceneWorld(collision_objects=cos)))

    def _bump(self):
        self.scene_version += 1

    # ------------------------------------------------------------------ the agent's calls
    def _json(self, o: Obj) -> dict:
        return {**o.to_json(), "touch_allowed": o.id in self.scene.touch}

    def objects(self) -> list:
        """The scene model: every object with id, label, color, obb {center, size, yaw_deg}, aabb, top, state
        (visible | hidden | held), source (perception | agent), note."""
        return [self._json(o) for o in self.scene.all()]

    def reperceive(self) -> list:
        """Look again now and return objects(). (The harness also looks before and after every motion.)"""
        self._cam("scene")
        self._perceive()
        return self.objects()

    @staticmethod
    def _in_outline(cam, o, masks) -> bool:
        """Whether the middle of an object's top is inside one of the outlines in the camera's picture."""
        uv, z = cam.model.project(geom.inv(cam.T), np.array([[o.center[0], o.center[1], o.top_z]]))
        u, v = int(round(uv[0, 0])), int(round(uv[0, 1]))
        return bool(z[0] > 0 and 0 <= u < cam.model.size[0] and 0 <= v < cam.model.size[1] and any(m[v, u] for m in masks))

    def look_for(self, words) -> list:
        """Objects that fit a description in words ("a bolt", "the red cup", "a hex nut"), also ones never seen before:
        SAM 3 outlines what fits the words in the scene camera's picture, this look measures those outlines as objects,
        and the objects inside them are returned (as objects() gives them). [] when nothing fits. Needs segmenter sam3."""
        self._cam("scene")
        if self.segmenter != "sam3":
            raise HarnessError("look_for needs SAM 3 (perception.segmenter: sam3 in this robot's config)")
        from .perception import sam
        c = self.cams["scene"]
        masks = [mk for mk, _, _ in sam.segment_text(self.rgb(), [str(words)]) or []]
        if not masks:
            return []
        self._perceive(outlines=masks)
        return [self._json(o) for o in self.scene.all() if self._in_outline(c, o, masks)]

    def segment(self, cam, u, v, color_tol=None, label=None) -> dict:
        """One object from a pixel of the camera picture (SAM 3 mask when the setup has it, else colour flood-fill),
        as a box on the table with its height from depth. For what perception missed or got wrong."""
        self._scene_only(cam)
        self._sync_world()
        c, tz = self.cams["scene"], self.cfg["table_z"]
        img = c.rgb()
        mask = P.object_mask(img, u, v, self.segmenter, color_tol)
        if mask.sum() < 30:
            raise HarnessError("the region from that pixel is too small: click inside the object, or give color_tol (0.08..0.2)")
        cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        hm = self.height_map(cam)
        m8 = mask.astype(np.uint8)
        h = None if hm is None else P.blob_height(hm, m8, m8 * 255, np.zeros(mask.shape, bool))
        fit = P.lift_blob(c.model, c.T, max(cnts, key=cv2.contourArea).reshape(-1, 2), tz, img.shape, img, height=h)
        if fit is None:
            raise HarnessError("could not fit a box standing on the table to that region")
        col = np.median(img[mask], axis=0)
        l, w = fit["size"]
        o = Obj(self.scene.new_id(), label or f"{P.colour_name(col)} · {l * 100:.0f}x{w * 100:.0f}x{fit['height'] * 100:.0f} cm (segmented)",
                tuple(int(x) for x in col[::-1]), np.array([*fit["center"], tz + fit["height"] / 2]), np.array([l, w, fit["height"]]),
                float(fit["yaw"]), tz, source="agent", n_px=int(mask.sum()))
        self.scene.add(o)
        self._mirror()
        self._bump()
        return self._json(o)

    def define_object(self, aabb=None, obb=None, label=None, kind=None, replace=(), color=None, shape="box", id=None) -> dict:
        """An object from numbers: obb {"center": [x, y, z], "size": [l, w, h], "yaw_deg"} or aabb [[lo], [hi]].
        A 2-value centre stands it on the table. shape: box | cylinder (size = [d, d, h]) | sphere."""
        if shape not in ("box", "cylinder", "sphere"):
            raise HarnessError("shape must be box, cylinder or sphere")
        if obb is not None:
            s, yaw = np.asarray(obb["size"], float), float(obb.get("yaw_deg", 0.0))
            c = np.asarray(obb["center"], float)
            if len(c) == 2:
                c = np.array([c[0], c[1], self.cfg["table_z"] + s[2] / 2])
        elif aabb is not None:
            lo, hi = np.asarray(aabb[0], float), np.asarray(aabb[1], float)
            c, s, yaw = (lo + hi) / 2, hi - lo, 0.0
        else:
            raise HarnessError("give obb={'center', 'size', 'yaw_deg'} or aabb=[[lo], [hi]]")
        if len(s) != 3 or np.any(s <= 0):
            raise HarnessError("size must be three positive numbers (metres)")
        if id is not None and (id in PROTECTED or self.scene.get(str(id)) is not None):
            raise HarnessError(f"the id {id!r} is taken")
        for r in replace:   # no block: the agent object hides a perceived copy at its place, and a real object moved there later must be seen
            self.scene.forget(r, block=False)
        o = Obj(str(id) if id is not None else self.scene.new_id(), label or f"defined · {s[0] * 100:.0f}x{s[1] * 100:.0f}x{s[2] * 100:.0f} cm",
                tuple(color or (200, 200, 200)), c.copy(), s, yaw, float(c[2] - s[2] / 2), source="agent", kind=kind or "object", shape=shape)
        self.scene.add(o)
        self._mirror()
        self._bump()
        return self._json(o)

    def forget_object(self, ref) -> dict:
        """Take an object out of the model (a phantom, or one you are about to define better). Perception will
        not add it again at that place."""
        self.scene.forget(ref)
        self._mirror()
        self._bump()
        return {"ok": True}

    def allow_touch(self, ref, allowed=True):
        """Let the gripper touch an object (needed to reach around the one you are about to grasp)."""
        o = self.scene.obj(ref)
        self.ros.set_allowed(o.id, self.cfg["touch_links"], bool(allowed))
        self.scene.allow_touch(o.id, bool(allowed))
        self._bump()
        return True

    def allow_contact(self, a, b, allowed=True):
        """Let two things touch each other: an object and the table ("table"), or two objects. For a part that must rest on
        something while it is held or worked on (a bolt held with its head on the table, a nut set on a bolt): without this
        MoveIt refuses every plan in which they meet. Take it back (allowed=False) when the work is done."""
        ids = [x["id"] if isinstance(x, dict) else str(x) for x in (a, b)]
        for i in ids:
            if i != "table":
                self.scene.obj(i)   # refused when the model has no such object
        if ids[0] == ids[1]:
            raise HarnessError("allow_contact takes two different things")
        self.ros.set_allowed(ids[0], [ids[1]], bool(allowed), add=True)
        self._bump()
        return True

    def attach(self, ref):
        """Fix an object to the gripper: MoveIt then carries it along and checks it against the scene."""
        o = self.scene.obj(ref)
        if self.scene.held:
            raise HarnessError(f"already holding '{self.scene.held['id']}'")
        T_tcp = self.arm.pose(self.q_now())
        T_obj = geom.make_T(G.matrix_from_quat(G.yaw_quat(math.radians(o.yaw_deg))), [o.center[0], o.center[1], o.bottom_z + o.size[2] / 2])
        rel = np.linalg.inv(T_tcp) @ T_obj
        if np.linalg.norm(rel[:3, 3]) > 0.08:
            raise HarnessError(f"'{o.id}' is {np.linalg.norm(rel[:3, 3]) * 100:.1f} cm from the jaws; move to it before attaching")
        co = self._co(o)
        co.header.frame_id = self.tcp
        q = G.quat_from_matrix(rel[:3, :3])
        co.primitive_poses[0] = Pose(position=Point(x=rel[0, 3], y=rel[1, 3], z=rel[2, 3]), orientation=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]))
        ps = PlanningScene()  # MoveIt drops the world copy of the object itself when it attaches it
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name=self.tcp, object=co, touch_links=list(self.cfg["touch_links"]))]
        self.ros.apply_scene(ps)
        self.scene.attach(o, rel)
        self._bump()
        return True

    def detach(self):
        """Release the held object into the world where it is now (call after opening the gripper)."""
        if not self.scene.held:
            raise HarnessError("nothing is attached")
        o, T_tcp = self.scene.obj(self.scene.held["id"]), self.arm.pose(self.q_now())
        ps = PlanningScene()
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name=self.tcp, object=CollisionObject(id=o.id, operation=CollisionObject.REMOVE))]
        self.ros.apply_scene(ps)
        self.scene.detach(T_tcp, self.cfg["table_z"])
        self._mirror()
        if o.id in self.scene.touch:
            self.ros.set_allowed(o.id, self.cfg["touch_links"], True)
        self._bump()
        return self._json(o)

    def view(self, path=None, cam="scene"):
        """The camera picture with the model drawn on it: annotate() with nothing extra. Returns a PNG path (show() it)."""
        return self.annotate(cam, path=path)

    # ------------------------------------------------------------------ practice world (sim only)
    def sim_setup(self, boxes=(), clear=True, targets=False):
        """Practice world only: lay out boxes [{id, color, size, xy, yaw_deg}]. The model is not told: look to find them.
        `targets`: also the calibration targets (the marker board on the table, a marker on the gripper)."""
        w = self.world.practice()  # the real world refuses
        if self.scene.held:
            raise HarnessError("open the gripper and detach() first")
        if clear:
            w.clear()
            self.scene.clear()
            self._mirror()
            self._bump()
        for b in boxes:
            w.add_box(**b)
        w.targets = bool(targets)
        return True

    def sim_truth(self):
        """Practice world ground truth, for tests and scoring (refused unless the server allows it)."""
        if not self.allow_truth:
            raise HarnessError("ground truth is not available to the agent")
        return self.world.truth()  # the real world refuses in the same words
