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
HELD = "attached_object"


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
    def __init__(self, robot, tcp, touch_links=(), table_links=(), table_z=0.0):
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        from curobo.kinematics import Kinematics, KinematicsCfg
        from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
        d = yaml.safe_load((ROOT / "config" / "curobo" / f"{robot}.yml").read_text())
        k = d["kinematics"]
        k["urdf_path"], k["asset_root_path"] = str(ROOT / k["urdf_path"]), str(ROOT / k["asset_root_path"])
        k["tool_frames"] = [tcp]
        k["extra_links"] = {HELD: {"parent_link_name": tcp, "link_name": HELD, "joint_name": "attach_joint", "joint_type": "FIXED",
                                   "fixed_transform": [0, 0, 0, 1, 0, 0, 0]}}
        k["extra_collision_spheres"] = {HELD: 16}
        k["collision_link_names"] = list(k["collision_link_names"]) + [HELD]
        k["self_collision_ignore"][HELD] = [l for l in touch_links if l in k["collision_link_names"]]
        k["self_collision_buffer"][HELD] = 0.0
        self.tcp, self.lock = tcp, dict(k.get("lock_joints") or {})
        self._lock = threading.Lock()   # one GPU solver: one call at a time
        # FK of every link (previews, the cell's arm roots): a kinematics model whose tool frames are all the links
        kfk = dict(k, tool_frames=[l for l in k["collision_link_names"] if l != HELD] + [tcp])
        self.kin = Kinematics(KinematicsCfg.from_data_dict(kfk))   # joint names, limits
        self.chain = Chain(k["urdf_path"])
        self.joints = [j for j in self.kin.joint_names if j not in self.lock]
        lim = self.kin.get_joint_limits()
        lo, hi = lim.position[0].tolist(), lim.position[1].tolist()
        self.limits = {j: (lo[i], hi[i]) for i, j in enumerate(self.kin.joint_names) if j in self.joints}
        self.vel_limits = {j: float(lim.velocity[1][i]) for i, j in enumerate(self.kin.joint_names) if j in self.joints}
        self.links = self.chain.path(tcp)   # the arm's links in order (what MoveIt's arm group listed): previews draw them
        # The table: its top just under the lowest sphere of the links that stand on it (MoveIt let them touch it)
        F = self.fk({j: 0.0 for j in self.joints}, links=[l for l in table_links if l in self.links])
        low = [(F[l] @ [*c["center"], 1.0])[2] - c["radius"] for l in F for c in k["collision_spheres"].get(l, [])]
        self.table_top = min([table_z] + [z - 0.001 for z in low])
        self.objects = {}   # id -> (shape, size, T)
        self.off = set()    # ids switched off (allow_touch)
        self.pairs = set()  # {a, b} that may touch (allow_contact): only matters while one of them is held
        self.held = None
        robot_cfg = {"robot_cfg": d}
        self.mp = MotionPlanner(MotionPlannerCfg.create(robot=robot_cfg, scene_model=self._scene_dict(), collision_cache={"cuboid": 64, "cylinder": 16},
                                                        position_tolerance=0.002, orientation_tolerance=0.02))
        self.mp.warmup(enable_graph=True, num_warmup_iterations=2)
        from curobo._src.collision.collision_robot_scene import RobotSceneCollision
        from curobo._src.collision.collision_robot_scene_cfg import RobotSceneCollisionCfg
        c = RobotSceneCollisionCfg.load_from_config(robot_cfg, scene_collision_checker=self.mp.scene_collision_checker, collision_activation_distance=0.0)
        c.kinematics = self.mp.kinematics   # the planner's own: it carries the held object's spheres
        self.checker = RobotSceneCollision(c)
        self.free_ik = InverseKinematics(InverseKinematicsCfg.create(robot=robot_cfg, self_collision_check=False, num_seeds=32,
                                                                     position_tolerance=0.002, orientation_tolerance=0.02))
        # warmup() skips joint-space plans and the second IK solver: their first calls compile for 15 s and 2 s. Pay it here.
        q0 = {j: 0.0 for j in self.joints}
        T = self.fk(q0)
        self.ik(T[:3, 3], G.quat_from_matrix(T[:3, :3]), q0, collisions=False)
        self.ik(T[:3, 3], G.quat_from_matrix(T[:3, :3]), q0)
        self.plan(q0, {**q0, self.joints[0]: 0.3})

    # ------------------------------------------------------------------ kinematics
    def _js(self, q: dict, names=None):
        from curobo.types import JointState
        names = names or self.mp.joint_names
        x = [float(q.get(j, self.lock.get(j, 0.0))) for j in names]
        return JointState.from_position(torch.tensor([x], device="cuda", dtype=torch.float32), joint_names=list(names))

    def fk(self, q: dict, links=None):
        """The tcp's 4x4 pose (links None), or {link: 4x4}. Float64 (Chain)."""
        F = self.chain.fk({j: float(v) for j, v in q.items()}, self.lock)
        return F[self.tcp] if links is None else {l: F[l] for l in links}

    def ik(self, pos, quat, seed: dict, collisions=True):
        """Joint angles (arm joints) putting the tcp at pos/quat (xyzw), or None. Many seeds in parallel, all near `seed`."""
        from curobo.types import GoalToolPose, Pose
        x, y, z, w = quat
        goal = GoalToolPose.from_poses({self.tcp: Pose(position=torch.tensor([list(map(float, pos))], device="cuda"),
                                                       quaternion=torch.tensor([[w, x, y, z]], device="cuda", dtype=torch.float32))}, num_goalset=1)
        solver = self.mp.ik_solver if collisions else self.free_ik
        with self._lock:
            names = solver.joint_names
            # every seed near the given one (the first exact): a local search, as pick_ik's was. Seeds left out would be random,
            # and a 7-joint arm then answers far from where it is (straight lines need the nearby answer), and differently
            # each call (a grasp check passed or failed by chance). reach() starts again from the named poses on a miss.
            s0 = self._js(seed, names).position.view(1, 1, -1)
            n = solver.config.num_seeds
            seed_t = s0 + torch.randn(1, n, s0.shape[-1], device="cuda") * 0.1 * (torch.arange(n, device="cuda") > 0).view(1, n, 1)
            r = solver.solve_pose(goal, current_state=self._js(seed, names), seed_config=seed_t)
        if not bool(r.success.view(-1)[0]):
            return None
        sol = r.solution.view(-1, len(names))[0].tolist()
        return {j: v for j, v in zip(names, sol) if j in self.joints}

    # ------------------------------------------------------------------ plans and checks
    def plan(self, q_start: dict, q_goal: dict):
        """A collision-free joint path [(n, len(joints))] from q_start to q_goal, or (None, reason). Timing is the caller's."""
        with self._lock:
            r = self.mp.plan_cspace(self._js(q_goal), self._js(q_start), max_attempts=8)
        if r is None or not bool(r.success.view(-1)[0]):
            return None, "no collision-free path found"
        traj = r.get_interpolated_plan()
        names = list(traj.joint_names)
        P = traj.position.reshape(-1, traj.position.shape[-1]).cpu().numpy()
        idx = [names.index(j) for j in self.joints]
        return P[:, idx], ""

    def valid(self, q: dict):
        """(ok, why): q clear of the scene and of itself, and inside the joint limits."""
        with self._lock:
            ok = bool(self.checker.validate(self._js(q, self.checker.kinematics.joint_names).position.view(1, 1, -1)).view(-1)[0])
        return ok, [] if ok else [("robot", "the scene, itself or a joint limit")]

    # ------------------------------------------------------------------ the scene
    def _scene_dict(self):
        d = {"cuboid": {"table": {"dims": [3.0, 3.0, 0.05], "pose": [0.0, 0.0, self.table_top - 0.025, 1, 0, 0, 0]}}, "cylinder": {}}
        if self.held and frozenset((self.held, "table")) in self.pairs:
            del d["cuboid"]["table"]
        for i, (shape, size, T) in self.objects.items():
            if i in self.off or i == self.held or frozenset((self.held, i)) in self.pairs:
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
        self.detach()
        self._push()

    def enable(self, i, on=True):
        """# ponytail: allow_touch switches the object off as an obstacle for every link, not just the jaws (cuRobo has no
        per-link ACM). Ceiling: while allowed, the arm may pass through it anywhere; upgrade: per-link sphere masks."""
        (self.off.discard if on else self.off.add)(i)
        self._push()

    def attach(self, i, T_rel, q: dict):
        """Carry object `i` with the tool: T_rel its centre in the tcp frame; q where the arm is now."""
        from curobo._src.geom.sphere_fit.types import SphereFitType
        from curobo.scene import Cuboid, Cylinder
        shape, size, _ = self.objects[i]
        pose = _pose7(np.asarray(T_rel, float))   # in the tcp frame: the held link is the tcp, and with no world offset the
                                                  # attachment manager takes the fitted spheres as that link's own coordinates
        ob = (Cylinder(name=i, radius=float(size[0]) / 2, height=float(size[2]), pose=pose) if shape == "cylinder"
              else Cuboid(name=i, dims=[float(v) for v in (size if shape != "sphere" else [size[0]] * 3)], pose=pose))
        self.held = i
        self._push()   # the world copy goes (it would collide with its own attached spheres)
        with self._lock:
            # inscribed spheres (VOXEL), as many as the link holds: the default fit gave a 3 cm cube one 24 mm sphere, 21 mm
            # into the table the cube stands on, and every lift after a grasp was refused. 1 mm smaller still: an object resting
            # on the table touches it exactly, and an exact touch reads as a collision.
            am = self.mp.attachment_manager
            sph = am.fit_spheres([ob], num_spheres=16, sphere_fit_type=SphereFitType.VOXEL)
            sph[:, 3] = (sph[:, 3] - 0.001).clamp(min=0.001)
            am.update(sph, self._js(q), link_name=HELD)

    def detach(self):
        if self.held is None:
            return
        with self._lock:
            self.mp.attachment_manager.detach(link_name=HELD)
        self.held = None
        self._push()

    def allow_pair(self, a, b, allowed=True):
        """Two things that may touch ("table" or object ids). Objects do not collide with each other here, only with the
        robot: this matters while one of them is held (its spheres are the robot's then), and the other is skipped for it."""
        (self.pairs.add if allowed else self.pairs.discard)(frozenset((a, b)))
        self._push()
