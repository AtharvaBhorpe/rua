"""The scene model: what the harness believes is on the table, kept across the whole run.

Objects come from perception (boxes fitted to what the scene camera sees, re-measured around every
motion) and from the agent (segment() from a pixel, define_object() from numbers; perception never
replaces those). Each has an id that stays with it while it is pushed, picked, carried and put
down. The model is mirrored into MoveIt's planning scene as collision objects, so every plan is
checked against it, and the object in the jaws is attached to the gripper.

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
from .perception.camera import height_map

PROTECTED = {"table"}
MOVED_M, MOVED_DEG = 0.004, 4.0  # MoveIt's copy of an object is replaced when the model's has changed by this much


class HarnessError(Exception):
    pass


def _quad(h: int, w: int) -> np.ndarray:
    """Quadratic terms of every pixel (u, v scaled to -1..1), one row per pixel: the depth bias is a fit of these."""
    u, v = np.meshgrid(np.linspace(-1, 1, w), np.linspace(-1, 1, h))
    u, v = u.ravel(), v.ravel()
    return np.column_stack([np.ones_like(u), u, v, u * u, u * v, v * v])


def _wrap90(a):
    return (a + 90.0) % 180.0 - 90.0


class SceneMixin:
    # ------------------------------------------------------------------ setup
    def _init_scene(self, world=None):
        self.tracker = P.Tracker()
        self.held = None
        self._mirrored = {}  # id -> (centre, size, yaw, shape) as MoveIt has it
        self._touch = set()
        self._grasp = None  # the newest grasp proposal, for the viewer
        self._looked_t = 0.0
        self.world, self.cam, self.wrist, self.cam_model, self.T_base_cam = None, None, None, None, None  # cam: where the scene pictures come from
        self.overhead = self.T_base_overhead = None  # a second fixed camera that only watches the gripper marker, for calibrating
        pc = self.cfg.get("perception", {})
        self.segmenter = pc.get("segmenter", "colour")
        backend = world or pc.get("backend", "none")
        if backend == "sim":
            from .simworld import SimWorld
            s = dict(self.cfg.get("sim", {}))
            boxes = s.pop("boxes", [])
            self.world = SimWorld(n_joints=len(self.arm_joints), jaw_max=self.cfg["gripper"]["jaw_max_m"], table_z=self.cfg["table_z"], **s)
            self.cam, self.cam_model, self.T_base_cam = self.world, self.world.model, self.world.T_world_cam_believed
            for b in boxes:
                self.world.add_box(**b)
        elif backend == "ros":
            from .roscam import RosCamera
            self.cam = RosCamera(self.ros.node, **pc["scene"])
            self.cam_model = self.cam.model
            if pc.get("wrist"):
                self.wrist = RosCamera(self.ros.node, pc["wrist"]["rgb_topic"], pc["wrist"]["info_topic"])
            if pc.get("overhead"):
                self.overhead = RosCamera(self.ros.node, **pc["overhead"])
        elif backend != "none":
            raise HarnessError(f"perception backend must be sim, ros or none, not {backend!r}")
        self._init_calib()
        self._add_table()

    def _add_table(self):
        z = self.cfg["table_z"]
        self._table = Obj("table", "table", (176, 196, 214), np.array([0.2, 0.0, z - 0.026]), np.array([1.2, 1.2, 0.05]), 0.0, z - 0.051, source="harness", kind="table")
        self.ros.apply_scene(PlanningScene(world=PlanningSceneWorld(collision_objects=[self._co(self._table)])))

    # ------------------------------------------------------------------ the arm's outline
    def capsules(self, q: dict) -> list:
        """The arm as line segments with a radius: (p0, p1, radius, name). For masking it out of the picture."""
        links = self.cfg.get("capsule_links") or self.link_chain
        F = self.fk(q, links)
        r = self.cfg.get("arm_radius", 0.028)
        caps = [(F[a][:3, 3], F[b][:3, 3], r, b) for a, b in zip(links, links[1:])]
        caps[-1] = (*caps[-1][:2], self.cfg.get("gripper_radius", 0.04), "gripper")
        return caps

    def _q_true(self, q: dict) -> dict:
        """Practice world only: where the joints really are (each encoder reads a little off)."""
        return {j: q[j] + o for j, o in zip(self.arm_joints, self.world.joint_offsets)}

    def _sync_world(self):
        if self.world is not None:
            qt = self._q_true(self.q_now())
            self.world.set_arm(self.fk(qt), self.capsules(qt))

    # ------------------------------------------------------------------ cameras
    def _cam(self, cam, posed=True):
        """The picture source for 'scene' (perception), 'wrist' or 'overhead' (calibration); `posed`: its place in the robot's frame must be known."""
        src = {"scene": self.cam, "wrist": self.wrist, "overhead": self.overhead}.get(cam)
        if src is None:
            raise HarnessError(f"no camera {cam!r} is set up (cameras: 'scene', 'wrist', 'overhead'; start the server with --world sim or --world ros, "
                               "or define objects by hand with define_object)")
        if posed and {"scene": self.T_base_cam, "wrist": self.T_tcp_wrist, "overhead": self.T_base_overhead}[cam] is None:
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
        return src.rgb() if fresh or self.world is not None else src.rgb(fresh=False)

    def depth(self, cam="scene", fresh=True):
        """Depth aligned to the picture: metres along the optical axis, or None without a depth camera."""
        src = self._cam(cam, posed=False)
        self._sync_world()
        d = None if not src.has_depth else src.depth() if fresh or self.world is not None else src.depth(fresh=False)
        if d is not None and self.depth_bias is not None:  # what calibrate_depth() found stereo to read too far
            d = d - (_quad(*d.shape) @ self.depth_bias).reshape(d.shape)
        return d

    def height_map(self, cam="scene"):
        """Height above the table of what each pixel sees (m), or None without depth."""
        self._scene_only(cam)
        d = self.depth(cam)
        return None if d is None else height_map(d, self.cam_model, self.T_base_cam, self.cfg["table_z"])

    def camera(self, cam="scene"):
        src, T = self._cam_pose(cam)
        return {"K": src.model.K.tolist(), "dist": src.model.dist.ravel().tolist(), "size": list(src.model.size), "T_world_cam": T.tolist(), "depth": src.has_depth}

    # ------------------------------------------------------------------ perception
    def _perceive(self):
        if self.T_base_cam is None:
            return
        img, depth = self.rgb(), self.depth()
        m, Tbc, tz = self.cam_model, self.T_base_cam, self.cfg["table_z"]
        Tcb = geom.inv(Tbc)
        q = self._q_cal(self.q_now())
        T, caps = self.fk(q), self.capsules(q)
        g0, g1 = caps[-1][0], caps[-1][1]
        objs = {o.id: o for o in self.tracker.all()}
        held_o = objs.get(self.held["id"]) if self.held else None
        if held_o is not None:
            self._carry(held_o, T)
        stacked = [{"xy": o.center[:2].copy(), "colour": P.colour_name(np.array(o.color[::-1])), "z": objs[o.on].top_z, "r": 0.03}
                   for o in objs.values() if o.on in objs and o.state != "held"]
        ws = self.cfg["workspace"]
        dets, notes = P.perceive(img, m, Tbc, tz, caps, ((ws["x"][0] - 0.05, ws["x"][1] + 0.05), (ws["y"][0] - 0.05, ws["y"][1] + 0.05)), stacked=stacked,
                                 occluders=[held_o.corners()] if held_o is not None else [], height_map=height_map(depth, m, Tbc, tz) if depth is not None else None)
        for d in dets:  # a blob right at the gripper is the gripper or half hidden by it: never a new object
            if min(g0[2], g1[2]) - tz < d.top_z - tz + 0.06 and geom.seg_dist_xy(d.center[:2], g0[:2], g1[:2]) < 0.05:
                d.occluded = True
        under = [objs[o.on] for o in objs.values() if o.on in objs and o.state != "held"]
        for d in dets:  # what something stands on shows only its sides: keep the box measured when it stood free
            dn = P.colour_name(np.array(d.color[::-1]))
            if any(dn == P.colour_name(np.array(u.color[::-1])) and np.hypot(*(d.center[:2] - u.center[:2])) < 0.04 for u in under):
                d.keep_pose = True
        blockers = P.arm_mask(m, Tcb, caps, img.shape, 20)
        if held_o is not None:
            # the held object seen in the jaws reads, lifted to the table, as a box further along the camera's ray through
            # it: drop detections of its colour on the stretch of table from under the jaws to where that ray meets the table
            same = P.colour_name(np.array(held_o.color[::-1]))
            ray = T[:3, 3] - Tbc[:3, 3]
            far = T[:3, 3] + ray * (max(0.0, T[2, 3] - tz) / max(1e-6, -ray[2])) if ray[2] < -1e-6 else T[:3, 3]
            reach = max(held_o.size[:2]) / 2 + 0.03
            dets = [d for d in dets if not (P.colour_name(np.array(d.color[::-1])) == same and geom.seg_dist_xy(d.center[:2], T[:2, 3], far[:2]) < reach)]
            blockers |= cv2.dilate(P.box_mask(m, Tcb, held_o, img.shape).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
        now = time.time()
        for o in self.tracker.objects.values():  # not seeing what the camera cannot see is no reason to forget it
            if (held_o is None or o.id != held_o.id) and P.hidden_fraction(m, Tcb, o, blockers) > 0.3:
                o.seen_t = now
        self.tracker.update(dets, held_o.id if held_o is not None else None, now=now)
        for o in self.tracker.objects.values():
            if o.state == "hidden" and not o.note:
                o.note = "not seen in the last look: kept where it was last measured"
        self.tracker.notes = notes
        self._looked_t = time.time()
        self._mirror()

    def _carry(self, o: Obj, T_tcp):
        T = T_tcp @ np.array(self.held["T_rel"])
        o.center, o.bottom_z = T[:3, 3].copy(), float(T[2, 3] - o.size[2] / 2)
        o.yaw_deg, o.state = _wrap90(math.degrees(math.atan2(T[1, 0], T[0, 0]))), "held"

    # ------------------------------------------------------------------ MoveIt's copy
    def _co(self, o: Obj, op=CollisionObject.ADD):
        co = CollisionObject(id=o.id, operation=op)
        co.header.frame_id = self.frame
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

    def _mirror(self) -> bool:
        """Bring MoveIt's collision objects in line with the model. True if anything changed."""
        want = {o.id: o for o in self.tracker.all() if not (self.held and self.held["id"] == o.id)}
        cos = [self._co(Obj(i, "", (0, 0, 0), np.zeros(3), np.ones(3), 0.0, 0.0), CollisionObject.REMOVE) for i in self._mirrored if i not in want]
        for i in [i for i in self._mirrored if i not in want]:
            del self._mirrored[i]
            self._touch.discard(i)
        for i, o in want.items():
            sig = (np.array([o.center[0], o.center[1], o.bottom_z]), np.array(o.size, float), float(o.yaw_deg), o.shape)
            old = self._mirrored.get(i)
            if old is None or np.abs(sig[0] - old[0]).max() > MOVED_M or np.abs(sig[1] - old[1]).max() > MOVED_M or abs(_wrap90(sig[2] - old[2])) > MOVED_DEG or sig[3] != old[3]:
                cos.append(self._co(o))
                self._mirrored[i] = sig
        if cos:
            self.ros.apply_scene(PlanningScene(world=PlanningSceneWorld(collision_objects=cos)))
        return bool(cos)

    def _bump(self):
        self.scene_version += 1

    # ------------------------------------------------------------------ the agent's calls
    def _json(self, o: Obj) -> dict:
        return {**o.to_json(), "touch_allowed": o.id in self._touch}

    def objects(self) -> list:
        """The scene model: every object with id, label, color, obb {center, size, yaw_deg}, aabb, top, state
        (visible | hidden | held), source (perception | agent), note."""
        return [self._json(o) for o in self.tracker.all()]

    def reperceive(self) -> list:
        """Look again now and return objects(). (The harness also looks before and after every motion.)"""
        self._cam("scene")
        self._perceive()
        return self.objects()

    def _obj(self, ref) -> Obj:
        oid = ref["id"] if isinstance(ref, dict) else str(ref)
        o = self.tracker.get(oid)
        if o is None:
            raise HarnessError(f"unknown object {oid!r}: call objects() and find it again by position, size or colour ({[x.id for x in self.tracker.all()]})")
        return o

    def segment(self, cam, u, v, color_tol=None, label=None) -> dict:
        """One object from a pixel of the camera picture (SAM 3 mask when the setup has it, else colour flood-fill),
        as a box on the table with its height from depth. For what perception missed or got wrong."""
        self._scene_only(cam)
        self._sync_world()
        img, tz = self.cam.rgb(), self.cfg["table_z"]
        mask = P.object_mask(img, u, v, self.segmenter, color_tol)
        if mask.sum() < 30:
            raise HarnessError("the region from that pixel is too small: click inside the object, or give color_tol (0.08..0.2)")
        cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        hm = self.height_map(cam)
        m8 = mask.astype(np.uint8)
        h = None if hm is None else P.blob_height(hm, m8, m8 * 255, np.zeros(mask.shape, bool))
        fit = P.lift_blob(self.cam_model, self.T_base_cam, max(cnts, key=cv2.contourArea).reshape(-1, 2), tz, img.shape, img, height=h)
        if fit is None:
            raise HarnessError("could not fit a box standing on the table to that region")
        col = np.median(img[mask], axis=0)
        l, w = fit["size"]
        o = Obj(self.tracker.new_id(), label or f"{P.colour_name(col)} · {l * 100:.0f}x{w * 100:.0f}x{fit['height'] * 100:.0f} cm (segmented)",
                tuple(int(x) for x in col[::-1]), np.array([*fit["center"], tz + fit["height"] / 2]), np.array([l, w, fit["height"]]),
                float(fit["yaw"]), tz, source="agent", n_px=int(mask.sum()))
        self._drop_perceived_under(o)
        self.tracker.agent[o.id] = o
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
        if id is not None and (id in PROTECTED or self.tracker.get(str(id)) is not None):
            raise HarnessError(f"the id {id!r} is taken")
        for r in replace:
            self.forget_object(r)
        o = Obj(str(id) if id is not None else self.tracker.new_id(), label or f"defined · {s[0] * 100:.0f}x{s[1] * 100:.0f}x{s[2] * 100:.0f} cm",
                tuple(color or (200, 200, 200)), c.copy(), s, yaw, float(c[2] - s[2] / 2), source="agent", kind=kind or "object", shape=shape)
        self._drop_perceived_under(o)
        self.tracker.agent[o.id] = o
        self._mirror()
        self._bump()
        return self._json(o)

    def _drop_perceived_under(self, a: Obj):
        """The agent's box stands for what perception had at that place."""
        for o in list(self.tracker.objects.values()):
            if np.hypot(*(o.center[:2] - a.center[:2])) < max(a.size[:2]) * 0.6 and abs(o.top_z - a.top_z) < 0.015 and not (self.held and self.held["id"] == o.id):
                del self.tracker.objects[o.id]

    def forget_object(self, ref) -> dict:
        """Take an object out of the model (a phantom, or one you are about to define better). Perception will
        not add it again at that place."""
        o = self._obj(ref)
        if self.held and self.held["id"] == o.id:
            raise HarnessError(f"'{o.id}' is in the jaws: open the gripper and detach() first")
        self.tracker.objects.pop(o.id, None)
        self.tracker.agent.pop(o.id, None)
        if o.source == "perception":
            self.tracker.forgotten.append((o.center[:2].copy(), max(0.015, max(o.size[:2]) * 0.6)))
        self._mirror()
        self._bump()
        return {"ok": True}

    def allow_touch(self, ref, allowed=True):
        """Let the gripper touch an object (needed to reach around the one you are about to grasp)."""
        o = self._obj(ref)
        self.ros.set_allowed(o.id, self.cfg["touch_links"], bool(allowed))
        (self._touch.add if allowed else self._touch.discard)(o.id)
        self._bump()
        return True

    def attach(self, ref):
        """Fix an object to the gripper: MoveIt then carries it along and checks it against the scene."""
        o = self._obj(ref)
        if self.held:
            raise HarnessError(f"already holding '{self.held['id']}'")
        T_tcp = self.fk(self.q_now())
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
        self._mirrored.pop(o.id, None)
        self.held = {"id": o.id, "T_rel": rel.round(5).tolist(), "size": [float(v) for v in o.size], "shape": o.shape}
        o.state, o.on = "held", None
        self._bump()
        return True

    def detach(self):
        """Release the held object into the world where it is now (call after opening the gripper)."""
        if not self.held:
            raise HarnessError("nothing is attached")
        o = self._obj(self.held["id"])
        self._carry(o, self.fk(self.q_now()))
        tz = self.cfg["table_z"]
        under = [u for u in self.tracker.all() if u.id != o.id and np.hypot(*(u.center[:2] - o.center[:2])) < max(u.size[:2]) / 2 and u.top_z <= o.bottom_z + 0.02]
        if under:  # let go above something: it now stands on that
            top = max(under, key=lambda u: u.top_z)
            o.on, o.bottom_z = top.id, top.top_z
        else:
            o.on, o.bottom_z = None, tz
        o.center[2] = o.bottom_z + o.size[2] / 2
        o.state, o.seen_t, o.misses = "visible", time.time(), 0
        ps = PlanningScene()
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name=self.tcp, object=CollisionObject(id=o.id, operation=CollisionObject.REMOVE))]
        self.ros.apply_scene(ps)
        self.held = None
        self._mirror()
        if o.id in self._touch:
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
        if self.world is None:
            raise HarnessError("there is no practice world: the server was not started with --world sim")
        if self.held:
            raise HarnessError("open the gripper and detach() first")
        if clear:
            self.world.clear()
            self.tracker = P.Tracker()
            self._mirror()
            self._bump()
        for b in boxes:
            self.world.add_box(**b)
        self.world.targets = bool(targets)
        return True

    def sim_truth(self):
        """Practice world ground truth, for tests and scoring (refused unless the server allows it)."""
        if self.world is None or not self.allow_truth:
            raise HarnessError("ground truth is not available to the agent")
        return self.world.truth()
