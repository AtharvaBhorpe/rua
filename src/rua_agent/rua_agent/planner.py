"""cuRobo v2 in place of MoveIt: FK, IK, collision-free joint-space plans, the collision scene, the held object.

Plain data in and out: joint angles as {name: rad}, poses as 4x4 matrices or (pos, quat xyzw), objects as
(id, shape, size, 4x4 pose of the centre). The robot model is config/curobo/<robot>.yml (scripts/build_curobo.py).

What MoveIt's allowed-collision matrix did, done here without one (cuRobo has no per-link, per-object matrix):
  - the links that stand on the table (`table_links`) may touch it: the table's top is put just under their spheres;
  - the jaws may touch the object being grasped (`allow_touch`): that object is switched off as an obstacle entirely;
  - a held object may touch the gripper (`touch_links`): those pairs are in the self-collision ignore list.
"""

import threading
from pathlib import Path

import numpy as np
import torch
import yaml

from . import geometry as G

ROOT = Path(__file__).resolve().parents[3]   # the repo (src/rua_agent/rua_agent/planner.py)
HELD = "_held"   # suffix of the link a tool carries its object on: <tcp>_held


def _T(el):
    from scipy.spatial.transform import Rotation
    o = el.find("origin") if el is not None else None
    T = np.eye(4)
    if o is not None:
        T[:3, :3] = Rotation.from_euler("xyz", [float(v) for v in o.get("rpy", "0 0 0").split()]).as_matrix()
        T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
    return T


def _set_T(el, T):
    import xml.etree.ElementTree as E
    from scipy.spatial.transform import Rotation
    o = el.find("origin")
    if o is None:
        o = E.SubElement(el, "origin")
    o.set("xyz", " ".join(f"{v:.9g}" for v in T[:3, 3]))
    o.set("rpy", " ".join(f"{v:.9g}" for v in Rotation.from_matrix(T[:3, :3]).as_euler("xyz")))


def principal_axes(xml):
    """cuRobo takes only joint axes along +-x, y or z; the ElRobot's CAD export tilts them by up to 1 deg. Each tilted joint
    is rewritten exactly: its origin turned by R (z onto the axis), the axis z, and everything placed in its child link
    (visuals, collisions, inertia, the joints below) turned back by R^T. Only that link's frame turns, about the joint;
    every other frame, the tool and the cameras included, stays where it was."""
    import xml.etree.ElementTree as E
    from scipy.spatial.transform import Rotation
    r = E.fromstring(xml)
    for j in r.findall("joint"):
        a = j.find("axis")
        if a is None or j.get("type") == "fixed":
            continue
        ax = np.array([float(v) for v in a.get("xyz").split()])
        ax /= np.linalg.norm(ax)
        if np.isclose(np.abs(ax).max(), 1.0, atol=1e-9):
            continue
        R = np.eye(4)
        R[:3, :3] = Rotation.align_vectors([ax], [[0, 0, 1]])[0].as_matrix()   # R @ z = ax
        _set_T(j, _T(j) @ R)
        a.set("xyz", "0 0 1")
        child = j.find("child").get("link")
        link = next(l for l in r.findall("link") if l.get("name") == child)
        Rt = R.T
        for el in [*link.findall("visual"), *link.findall("collision"), *link.findall("inertial"),
                   *[k for k in r.findall("joint") if k.find("parent").get("link") == child]]:
            _set_T(el, Rt @ _T(el))
    return E.tostring(r, encoding="unicode")


def cell_model(urdf_xml, arms, out):
    """cuRobo's model of a cell from its URDF (as the cell publishes it, with the bases as calibrated) and each arm's own
    model: `arms` {prefix: robot}. The spheres, ignore pairs, joint speeds and locked joints of config/curobo/<robot>.yml,
    renamed with the prefix: nothing is fitted again, so a new base calibration needs no rebuild. Writes the URDF to `out`."""
    import xml.etree.ElementTree as E
    r = E.fromstring(principal_axes(urdf_xml))
    kids = {j.find("child").get("link") for j in r.findall("joint")}
    k = {"base_link": next(l.get("name") for l in r.findall("link") if l.get("name") not in kids), "collision_link_names": [], "collision_spheres": {}, "self_collision_ignore": {},
         "self_collision_buffer": {}, "mesh_link_names": [], "lock_joints": {}, "cspace": {}, "load_meshes": False, "tool_frames": []}
    speed = {}
    for prefix, robot in arms.items():
        a = yaml.safe_load((ROOT / "config" / "curobo" / f"{robot}.yml").read_text())["kinematics"]
        P = lambda l: prefix + l
        for j in E.parse(ROOT / a["urdf_path"]).getroot().findall("joint"):
            if j.find("limit") is not None:
                speed[P(j.get("name"))] = j.find("limit").get("velocity")
        k["collision_link_names"] += map(P, a["collision_link_names"])
        k["mesh_link_names"] += map(P, a.get("mesh_link_names") or [])
        k["collision_spheres"].update({P(l): v for l, v in a["collision_spheres"].items()})
        k["self_collision_ignore"].update({P(l): list(map(P, v)) for l, v in a["self_collision_ignore"].items()})
        k["self_collision_buffer"].update({P(l): v for l, v in a["self_collision_buffer"].items()})
        k["lock_joints"].update({P(j): v for j, v in (a.get("lock_joints") or {}).items()})
        for key, v in a["cspace"].items():
            if isinstance(v, list):
                k["cspace"].setdefault(key, []).extend(map(P, v) if key == "joint_names" else v)
            else:
                k["cspace"][key] = v
        k.setdefault("tool_frames", []).extend(map(P, a["tool_frames"]))
    for j in r.findall("joint"):
        if j.get("name") in speed and j.find("limit") is not None:
            j.find("limit").set("velocity", speed[j.get("name")])
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(E.tostring(r, encoding="unicode"))
    k["urdf_path"], k["asset_root_path"] = str(out), str(ROOT)
    return {"kinematics": k}


class Chain:
    """Forward kinematics in float64 on the CPU, from the cuRobo URDF (every joint axis along x, y or z: build_curobo.py).
    cuRobo's own FK is float32 on the GPU: least_squares differentiates the FK by steps of about 1e-8 (calibration solves
    the joint offsets that way), which float32 cannot resolve; and one pose at a time is faster here than a GPU round trip."""

    def __init__(self, urdf_path):
        import xml.etree.ElementTree as E
        from scipy.spatial.transform import Rotation
        r = E.parse(urdf_path).getroot()
        self.joints = []   # in tree order: (name, parent, child, origin 4x4, type, axis index, sign, mimic (joint, mult, off))
        kids = {}
        for j in r.findall("joint"):
            o = j.find("origin")
            T = np.eye(4)
            if o is not None:
                T[:3, :3] = Rotation.from_euler("xyz", [float(v) for v in o.get("rpy", "0 0 0").split()]).as_matrix()
                T[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
            a = j.find("axis")
            ax = np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.array([0, 0, 1.0])
            m = j.find("mimic")
            mim = (m.get("joint"), float(m.get("multiplier", 1)), float(m.get("offset", 0))) if m is not None else None
            kids.setdefault(j.find("parent").get("link"), []).append(
                (j.get("name"), j.find("parent").get("link"), j.find("child").get("link"), T, j.get("type"), int(np.argmax(np.abs(ax))), float(np.sign(ax[np.argmax(np.abs(ax))])), mim))
        children = {c for v in kids.values() for c in (k[2] for k in v)}
        self.root = next(l for l in kids if l not in children)
        todo = [self.root]
        while todo:
            for k in kids.get(todo.pop(), []):
                self.joints.append(k)
                todo.append(k[2])
        self.links = [self.root] + [k[2] for k in self.joints]

    def joints_to(self, link):
        """The moving joints from the root to `link`."""
        on = set(self.path(link))
        return [n for n, _, c, _, kind, *_ in self.joints if c in on and kind != "fixed"]

    def path(self, link):
        """The links from the root's child to `link`, in order along the chain."""
        up = {c: p for _, p, c, *_ in self.joints}
        out = [link]
        while up.get(out[-1], self.root) != self.root:
            out.append(up[out[-1]])
        return out[::-1]

    def fk(self, q: dict, lock=None):
        """{link: 4x4} for every link, in the root frame."""
        q = {**(lock or {}), **q}
        F = {self.root: np.eye(4)}
        for name, parent, child, T, kind, i, sgn, mim in self.joints:
            x = q[mim[0]] * mim[1] + mim[2] if mim else q.get(name, 0.0)
            M = np.eye(4)
            if kind in ("revolute", "continuous"):
                c, s_ = np.cos(sgn * x), np.sin(sgn * x)
                a, b = [(1, 2), (2, 0), (0, 1)][i]
                M[a, a], M[a, b], M[b, a], M[b, b] = c, -s_, s_, c
            elif kind == "prismatic":
                M[i, 3] = sgn * x
            F[child] = F[parent] @ T @ M
        return F


def _pose7(T):
    """4x4 -> cuRobo's [x, y, z, qw, qx, qy, qz]."""
    x, y, z, w = G.quat_from_matrix(T[:3, :3])
    return [*map(float, T[:3, 3]), float(w), float(x), float(y), float(z)]


class Planner:
    def __init__(self, robot, tcp, touch_links=(), table_links=(), table_z=0.0, ik_tol=(0.002, 1.15)):
        """`robot`: a name (config/curobo/<robot>.yml) or a model (cell_model). `tcp`: the tool link, or {tcp: its touch links}
        for a model with several arms (then `touch_links` is not used; `view(tcp, now)` is one arm). ik_tol: (m, deg) an IK
        answer may miss by (the harness's ik_tol_*: the 5-joint SO-101 cannot reach every orientation exactly)."""
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        from curobo.kinematics import Kinematics, KinematicsCfg
        from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
        d = robot if isinstance(robot, dict) else yaml.safe_load((ROOT / "config" / "curobo" / f"{robot}.yml").read_text())
        k = d["kinematics"]
        k["urdf_path"], k["asset_root_path"] = str(ROOT / k["urdf_path"]), str(ROOT / k["asset_root_path"])
        tools = tcp if isinstance(tcp, dict) else {tcp: touch_links}
        self.tcps = list(tools)
        k["tool_frames"] = self.tcps
        k["extra_links"], k["extra_collision_spheres"] = {}, {}
        for t, touch in tools.items():   # a link at each tool for what it carries (attach)
            k["extra_links"][t + HELD] = {"parent_link_name": t, "link_name": t + HELD, "joint_name": t + "_attach_joint", "joint_type": "FIXED",
                                          "fixed_transform": [0, 0, 0, 1, 0, 0, 0]}
            k["extra_collision_spheres"][t + HELD] = 16
            k["self_collision_ignore"][t + HELD] = [l for l in touch if l in k["collision_link_names"]]
            k["self_collision_buffer"][t + HELD] = 0.0
        k["collision_link_names"] = list(k["collision_link_names"]) + [t + HELD for t in tools]
        self.tcp, self.lock = self.tcps[0], dict(k.get("lock_joints") or {})
        self._lock = threading.Lock()   # one GPU solver: one call at a time
        # FK of every link (previews, the cell's arm roots): a kinematics model whose tool frames are all the links
        kfk = dict(k, tool_frames=[l for l in k["collision_link_names"] if not l.endswith(HELD)] + self.tcps)
        self.kin = Kinematics(KinematicsCfg.from_data_dict(kfk))   # joint names, limits
        self.chain = Chain(k["urdf_path"])
        self.joints = [j for j in self.kin.joint_names if j not in self.lock]
        lim = self.kin.get_joint_limits()
        lo, hi = lim.position[0].tolist(), lim.position[1].tolist()
        self.limits = {j: (lo[i], hi[i]) for i, j in enumerate(self.kin.joint_names) if j in self.joints}
        self.vel_limits = {j: float(lim.velocity[1][i]) for i, j in enumerate(self.kin.joint_names) if j in self.joints}
        self.links = self.chain.path(self.tcp)   # the arm's links in order (what MoveIt's arm group listed): previews draw them
        # The table: its top just under the lowest sphere of the links that stand on it (MoveIt let them touch it)
        F = self.fk({j: 0.0 for j in self.joints}, links=[l for l in table_links if l in self.chain.links])
        low = [(F[l] @ [*c["center"], 1.0])[2] - c["radius"] for l in F for c in k["collision_spheres"].get(l, [])]
        self.table_top = min([table_z] + [z - 0.001 for z in low])
        self.objects = {}   # id -> (shape, size, T)
        self.off = set()    # ids switched off (allow_touch)
        self.pairs = set()  # {a, b} that may touch (allow_contact): only matters while one of them is held
        self.held = {}      # tcp -> id
        robot_cfg = {"robot_cfg": d}
        self.mp = MotionPlanner(MotionPlannerCfg.create(robot=robot_cfg, scene_model=self._scene_dict(), collision_cache={"cuboid": 64, "cylinder": 16},
                                                        position_tolerance=ik_tol[0], orientation_tolerance=np.radians(ik_tol[1])))
        self.mp.warmup(enable_graph=True, num_warmup_iterations=2)
        from curobo._src.collision.collision_robot_scene import RobotSceneCollision
        from curobo._src.collision.collision_robot_scene_cfg import RobotSceneCollisionCfg
        c = RobotSceneCollisionCfg.load_from_config(robot_cfg, scene_collision_checker=self.mp.scene_collision_checker, collision_activation_distance=0.0)
        c.kinematics = self.mp.kinematics   # the planner's own: it carries the held object's spheres
        self.checker = RobotSceneCollision(c)
        self.free_ik = InverseKinematics(InverseKinematicsCfg.create(robot=robot_cfg, self_collision_check=False, num_seeds=32,
                                                                     position_tolerance=ik_tol[0], orientation_tolerance=np.radians(ik_tol[1])))
        # warmup() skips joint-space plans and the second IK solver: their first calls compile for 15 s and 2 s. Pay it here.
        q0 = {j: 0.0 for j in self.joints}
        T = self.fk(q0)
        self.ik(T[:3, 3], G.quat_from_matrix(T[:3, :3]), q0, collisions=False)
        self.ik(T[:3, 3], G.quat_from_matrix(T[:3, :3]), q0)
        self.plan(q0, {**q0, self.joints[0]: 0.3}, self.joints)

    # ------------------------------------------------------------------ kinematics
    def _js(self, q: dict, names=None):
        from curobo.types import JointState
        names = names or self.mp.joint_names
        x = [float(q.get(j, self.lock.get(j, 0.0))) for j in names]
        return JointState.from_position(torch.tensor([x], device="cuda", dtype=torch.float32), joint_names=list(names))

    def fk(self, q: dict, links=None, tcp=None):
        """The tool's 4x4 pose (links None), or {link: 4x4}. Float64 (Chain)."""
        F = self.chain.fk({j: float(v) for j, v in q.items()}, self.lock)
        return F[tcp or self.tcp] if links is None else {l: F[l] for l in links}

    def ik(self, pos, quat, seed: dict, collisions=True, tcp=None, margin=0.0):
        """Joint angles (that tool's arm joints) putting tool `tcp` at pos/quat (xyzw), or None. Many seeds in parallel, all
        near `seed` (every joint of the model). The other tools are asked to stay where `seed` has them: their arms stay.
        `margin` (rad): of the answers that reach, the best one this far inside every joint's limits, if there is one (the
        harness refuses poses nearer the ends; cuRobo's best answer may sit 0.5 deg from a limit)."""
        from curobo.types import GoalToolPose, Pose
        tcp = tcp or self.tcp
        F = self.fk(seed, links=self.tcps)
        def pose(p, q_xyzw):
            x, y, z, w = q_xyzw
            return Pose(position=torch.tensor([list(map(float, p))], device="cuda"), quaternion=torch.tensor([[w, x, y, z]], device="cuda", dtype=torch.float32))
        goal = GoalToolPose.from_poses({t: pose(pos, quat) if t == tcp else pose(F[t][:3, 3], G.quat_from_matrix(F[t][:3, :3])) for t in self.tcps},
                                       ordered_tool_frames=self.tcps, num_goalset=1)
        mine = set(self.chain.joints_to(tcp))
        solver = self.mp.ik_solver if collisions else self.free_ik
        with self._lock:
            names = solver.joint_names
            # every seed near the given one (the first exact): a local search, as pick_ik's was. Seeds left out would be random,
            # and a 7-joint arm then answers far from where it is (straight lines need the nearby answer), and differently
            # each call (a grasp check passed or failed by chance). reach() starts again from the named poses on a miss.
            s0 = self._js(seed, names).position.view(1, 1, -1)
            n = solver.config.num_seeds
            free = torch.tensor([j in mine for j in names], device="cuda").view(1, 1, -1)   # the other arms' seeds exact
            near = s0 + torch.randn(1, n, s0.shape[-1], device="cuda") * 0.1 * (torch.arange(n, device="cuda") > 0).view(1, n, 1) * free
            for seed_t in (near, s0):   # s0 alone: the rest random, when no nearby answer keeps the margin (all of them can
                r = solver.solve_pose(goal, current_state=self._js(seed, names), seed_config=seed_t, return_seeds=n)   # end up at one joint's end)
                ok = r.success.view(-1).tolist()
                sols = r.solution.view(-1, len(names)).tolist()
                inside = [k for k, x in enumerate(sols) if ok[k] and all(self.limits[j][0] + margin <= v <= self.limits[j][1] - margin
                                                                         for j, v in zip(names, x) if j in mine and j in self.limits)]
                if inside or not margin:
                    break
        best = inside[:1] or [k for k in range(len(ok)) if ok[k]][:1]
        if not best:
            return None
        sol = sols[best[0]]
        return {j: v for j, v in zip(names, sol) if j in mine and j in self.joints}

    # ------------------------------------------------------------------ plans and checks
    def plan(self, q_start: dict, q_goal: dict, joints):
        """A collision-free path of `joints` [(n, len(joints))] from q_start to q_goal (every joint of the model), the other
        joints held at q_start; or (None, reason). Timing is the caller's."""
        with self._lock:
            r = self.mp.plan_cspace(self._js(q_goal), self._js(q_start), max_attempts=8)
        if r is None or not bool(r.success.view(-1)[0]):
            return None, "no collision-free path found"
        traj = r.get_interpolated_plan()
        names = list(traj.joint_names)
        P = traj.position.reshape(-1, traj.position.shape[-1]).cpu().numpy()
        held = [names.index(j) for j in self.joints if j not in joints]
        if held:   # ponytail: the optimiser may move an arm that should stay (it only starts and ends where it is): hold it
            # there and check every point again. Ceiling: a refusal where such a sidestep was needed; upgrade: one planner per arm set.
            P[:, held] = [q_start[names[i]] for i in held]
            with self._lock:
                cols = [names.index(j) for j in self.checker.kinematics.joint_names]
                ok = self.checker.validate(torch.tensor(np.ascontiguousarray(P[:, cols]), device="cuda", dtype=torch.float32).view(-1, 1, len(cols)))
            if not bool(ok.all()):
                return None, "no path that leaves the other arms where they are"
        return P[:, [names.index(j) for j in joints]], ""

    def valid(self, q: dict):
        """(ok, why): q clear of the scene and of itself, and inside the joint limits."""
        with self._lock:
            ok = bool(self.checker.validate(self._js(q, self.checker.kinematics.joint_names).position.view(1, 1, -1)).view(-1)[0])
        return ok, [] if ok else [("robot", "the scene, itself or a joint limit")]

    # ------------------------------------------------------------------ the scene
    def _scene_dict(self):
        d = {"cuboid": {"table": {"dims": [3.0, 3.0, 0.05], "pose": [0.0, 0.0, self.table_top - 0.025, 1, 0, 0, 0]}}, "cylinder": {}}
        held = set(self.held.values())
        if any(frozenset((h, "table")) in self.pairs for h in held):   # ponytail: no table for any arm while one rests what it holds on it
            del d["cuboid"]["table"]
        for i, (shape, size, T) in self.objects.items():
            if i in self.off or i in held or any(frozenset((h, i)) in self.pairs for h in held):
                continue
            if shape == "cylinder":
                d["cylinder"][i] = {"radius": float(size[0]) / 2, "height": float(size[2]), "pose": _pose7(T)}
            elif shape == "sphere":   # ponytail: a sphere as its bounding box (cuRobo's world takes cuboids, cylinders, meshes)
                d["cuboid"][i] = {"dims": [float(size[0])] * 3, "pose": _pose7(T)}
            else:
                d["cuboid"][i] = {"dims": [float(v) for v in size], "pose": _pose7(T)}
        return d

    def _push(self):
        from curobo.scene import Scene
        if hasattr(self, "mp"):
            with self._lock:
                self.mp.update_world(Scene.create(self._scene_dict()))

    def set_objects(self, changed=(), gone=()):
        """`changed`: [(id, shape, size, T_centre)] added or moved; `gone`: ids taken out."""
        for i in gone:
            self.objects.pop(i, None)
            self.off.discard(i)
        for i, shape, size, T in changed:
            self.objects[i] = (shape, np.asarray(size, float), np.asarray(T, float))
        self._push()

    def clear(self):
        self.objects.clear()
        self.off.clear()
        self.pairs.clear()
        for t in list(self.held):
            self.detach(t)
        self._push()

    def enable(self, i, on=True):
        """# ponytail: allow_touch switches the object off as an obstacle for every link, not just the jaws (cuRobo has no
        per-link ACM). Ceiling: while allowed, the arm may pass through it anywhere; upgrade: per-link sphere masks."""
        (self.off.discard if on else self.off.add)(i)
        self._push()

    def attach(self, i, T_rel, q: dict, tcp=None):
        """Carry object `i` with tool `tcp`: T_rel its centre in the tcp frame; q where the robot is now."""
        tcp = tcp or self.tcp
        from curobo._src.geom.sphere_fit.types import SphereFitType
        from curobo.scene import Cuboid, Cylinder
        shape, size, _ = self.objects[i]
        pose = _pose7(np.asarray(T_rel, float))   # in the tcp frame: the held link is the tcp, and with no world offset the
                                                  # attachment manager takes the fitted spheres as that link's own coordinates
        ob = (Cylinder(name=i, radius=float(size[0]) / 2, height=float(size[2]), pose=pose) if shape == "cylinder"
              else Cuboid(name=i, dims=[float(v) for v in (size if shape != "sphere" else [size[0]] * 3)], pose=pose))
        self.held[tcp] = i
        self._push()   # the world copy goes (it would collide with its own attached spheres)
        with self._lock:
            # inscribed spheres (VOXEL), as many as the link holds: the default fit gave a 3 cm cube one 24 mm sphere, 21 mm
            # into the table the cube stands on, and every lift after a grasp was refused. 1 mm smaller still: an object resting
            # on the table touches it exactly, and an exact touch reads as a collision.
            am = self.mp.attachment_manager
            sph = am.fit_spheres([ob], num_spheres=16, sphere_fit_type=SphereFitType.VOXEL)
            sph[:, 3] = (sph[:, 3] - 0.001).clamp(min=0.001)
            am.update(sph, self._js(q), link_name=tcp + HELD)

    def detach(self, tcp=None):
        tcp = tcp or self.tcp
        if tcp not in self.held:
            return
        with self._lock:
            self.mp.attachment_manager.detach(link_name=tcp + HELD)
        del self.held[tcp]
        self._push()

    def allow_pair(self, a, b, allowed=True):
        """Two things that may touch ("table" or object ids). Objects do not collide with each other here, only with the
        robot: this matters while one of them is held (its spheres are the robot's then), and the other is skipped for it."""
        (self.pairs.add if allowed else self.pairs.discard)(frozenset((a, b)))
        self._push()

    def view(self, tcp, now):
        return ArmView(self, tcp, now)


class ArmView:
    """One arm of a planner (a cell's model has several): its joints, links and tool. `now()` gives every joint of the model
    where it is now: the joints a call leaves out (the other arms') are taken from it. The rest is the planner's."""

    def __init__(self, P, tcp, now):
        self.P, self.tcp, self.now, self.margin = P, tcp, now, 0.0   # margin: the harness's joint margin (rad), for ik
        self.joints = [j for j in P.chain.joints_to(tcp) if j in P.joints]
        self.links = P.chain.path(tcp)
        self.limits = {j: P.limits[j] for j in self.joints}
        self.vel_limits = {j: P.vel_limits[j] for j in self.joints}

    def __getattr__(self, k):
        return getattr(self.P, k)

    def _all(self, q):
        return {**self.now(), **q}

    def fk(self, q, links=None):
        return self.P.fk(q, links, self.tcp)

    def ik(self, pos, quat, seed, collisions=True):
        return self.P.ik(pos, quat, self._all(seed), collisions, self.tcp, self.margin)

    def plan(self, q_start, q_goal):
        q0 = self._all(q_start)
        return self.P.plan(q0, {**q0, **q_goal}, self.joints)

    def valid(self, q):
        return self.P.valid(self._all(q))

    def attach(self, i, T_rel, q):
        self.P.attach(i, T_rel, self._all(q), self.tcp)

    def detach(self):
        self.P.detach(self.tcp)
