"""The harness: the only thing the agent can call to move the robot.

Every motion goes plan -> (preview) -> execute. A plan comes from MoveIt (collision-checked
against the robot itself, the table, the objects you registered and, if enabled, the depth
camera's OctoMap). On top of MoveIt the harness adds its own policy checks (harness.yaml):
the tool must stay inside the workspace box, the tool's speed is capped, and a plan can only be
executed while it is fresh, the arm is still where it starts and the scene has not changed.

Errors the agent should react to are raised as HarnessError with a message that says what to fix.
"""

import itertools
import math
import os
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import yaml

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, MoveItErrorCodes, PlanningScene
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from . import geometry as G
from .ros_client import MoveItClient, RosError

ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if k.isupper() and isinstance(v, int)}
PROTECTED = {"table"}


class HarnessError(Exception):
    pass


def _err(code):
    return ERR.get(code, str(code))


class Harness:
    def __init__(self, cfg_path=None, workdir=None):
        cfg_path = self._resolve_cfg(cfg_path or os.environ.get("RUA_CONFIG") or "so101_pgripper")
        self.cfg = yaml.safe_load(Path(cfg_path).read_text())
        self.workdir = Path(workdir or os.environ.get("RUA_WORKDIR", Path.home() / ".rua"))
        (self.workdir / "images").mkdir(parents=True, exist_ok=True)
        self.group, self.tcp = self.cfg["arm_group"], self.cfg["tcp_link"]
        self.ros = MoveItClient()
        self.ros.wait_ready()
        self._load_model()
        self.objects = {}          # id -> dict(shape, size, center, yaw_deg, label)
        self.held = None
        self.plans = {}
        self._ids = itertools.count(1)
        self.scene_version = 0
        self.log = []
        self._add_table()

    @staticmethod
    def _resolve_cfg(name):
        """A path, or the name of a robot config shipped in rua_agent/config (so101_pgripper, elrobot)."""
        if os.path.isfile(name):
            return name
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("rua_agent"), "config", f"{name}.yaml")

    # ------------------------------------------------------------------ model / FK
    def _load_model(self):
        from moveit.core.robot_model import RobotModel
        from moveit.core.robot_state import RobotState
        d = Path(tempfile.mkdtemp(prefix="rua_model_"))
        (d / "r.urdf").write_text(self.ros.urdf)
        (d / "r.srdf").write_text(self.ros.srdf)
        self.model = RobotModel(urdf_xml_path=str(d / "r.urdf"), srdf_xml_path=str(d / "r.srdf"))
        # All positions are in the planning frame: the robot's root link (base on the table).
        self.frame = self.cfg.get("frame") or self.model.model_frame
        self._state = RobotState(self.model)
        self._fk_lock = threading.Lock()
        jmg = self.model.get_joint_model_group(self.group)
        self.arm_joints = list(jmg.active_joint_model_names)
        self.link_chain = list(jmg.link_model_names)
        b = jmg.active_joint_model_bounds
        self.limits = {j: (bb[0].min_position, bb[0].max_position) for j, bb in zip(self.arm_joints, b)}
        self.vel_limits = {j: bb[0].max_velocity for j, bb in zip(self.arm_joints, b) if bb[0].velocity_bounded}

    def fk(self, q: dict, links=None):
        """World-frame 4x4 transforms of `links` (default: the tool) for joint values q."""
        with self._fk_lock:
            s = self._state
            s.joint_positions = {k: float(v) for k, v in q.items()}
            s.update()
            if links is None:
                return np.array(s.get_global_link_transform(self.tcp))
            return {l: np.array(s.get_global_link_transform(l)) for l in links}

    def q_now(self):
        q, _ = self.ros.joint_positions()
        return q

    # ------------------------------------------------------------------ reading
    def observe(self):
        q = self.q_now()
        T = self.fk(q)
        return {
            "q": {j: round(q[j], 4) for j in self.arm_joints},
            "gripper": round(q.get("gripper", float("nan")), 4),
            "tcp": {"pos": T[:3, 3].round(4).tolist(), "quat": G.quat_from_matrix(T[:3, :3]).round(4).tolist(),
                    "approach": T[:3, 2].round(3).tolist()},
            "held": self.held,
            "objects": self.list_objects(),
            "workspace": self.cfg["workspace"],
            "joint_limits": {j: [round(a, 3), round(b, 3)] for j, (a, b) in self.limits.items()},
            "plans": sorted(self.plans),
        }

    def list_objects(self):
        return [dict(id=k, **v) for k, v in self.objects.items()]

    # ------------------------------------------------------------------ scene
    def _co(self, oid, o, op=CollisionObject.ADD):
        co = CollisionObject(id=oid, operation=op)
        co.header.frame_id = self.frame
        if op == CollisionObject.REMOVE:
            return co
        if o["shape"] == "box":
            prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in o["size"]])
        elif o["shape"] == "cylinder":
            prim = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(o["size"][2]), float(o["size"][0]) / 2])
        else:
            prim = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[float(o["size"][0]) / 2])
        qx, qy, qz, qw = G.yaw_quat(math.radians(o.get("yaw_deg", 0.0)))
        co.primitives = [prim]
        co.primitive_poses = [Pose(position=Point(x=float(o["center"][0]), y=float(o["center"][1]), z=float(o["center"][2])),
                                   orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))]
        return co

    def _add_table(self):
        z = self.cfg["table_z"]
        t = {"shape": "box", "size": [1.2, 1.2, 0.05], "center": [0.2, 0.0, z - 0.025 - 0.001], "yaw_deg": 0.0, "label": "table"}
        self.ros.apply_scene(PlanningScene(world=_world([self._co("table", t)])))
        self._table = t

    def add_object(self, id, shape="box", size=(0.03, 0.03, 0.03), center=None, yaw_deg=0.0, label=None, on_table=True):
        """Register an object so MoveIt avoids it. size = [x, y, z] metres (cylinder: [diameter, diameter, height]).
        center = [x, y, z]; with on_table=True, z may be omitted and is set so it rests on the table."""
        if id in PROTECTED:
            raise HarnessError(f"'{id}' is a protected name")
        if shape not in ("box", "cylinder", "sphere"):
            raise HarnessError("shape must be box, cylinder or sphere")
        size = [float(s) for s in size]
        c = list(map(float, center))
        if len(c) == 2 or on_table and len(c) == 2:
            c = c + [self.cfg["table_z"] + size[2] / 2]
        o = {"shape": shape, "size": size, "center": c, "yaw_deg": float(yaw_deg), "label": label or id}
        self.ros.apply_scene(PlanningScene(world=_world([self._co(id, o)])))
        self.objects[id] = o
        self._bump()
        return dict(id=id, **o)

    def remove_object(self, id):
        if id in PROTECTED:
            raise HarnessError(f"'{id}' is protected and cannot be removed")
        if self.held and self.held["id"] == id:
            raise HarnessError(f"'{id}' is held; detach() it first")
        if id not in self.objects:
            raise HarnessError(f"no object '{id}'. Known: {sorted(self.objects)}")
        self.ros.apply_scene(PlanningScene(world=_world([self._co(id, None, CollisionObject.REMOVE)])))
        del self.objects[id]
        self._bump()
        return True

    def allow_touch(self, id, allowed=True):
        """Let the gripper touch `id` (needed to reach around the object you are about to grasp)."""
        if id not in self.objects:
            raise HarnessError(f"no object '{id}'")
        self.ros.set_allowed(id, self.cfg["touch_links"], bool(allowed))
        self.objects[id]["touch_allowed"] = bool(allowed)
        self._bump()
        return True

    def attach(self, id):
        """Fix `id` to the gripper: MoveIt then carries it along and checks it against the scene."""
        if id not in self.objects:
            raise HarnessError(f"no object '{id}'")
        if self.held:
            raise HarnessError(f"already holding '{self.held['id']}'")
        o = self.objects[id]
        T_tcp = self.fk(self.q_now())
        T_obj = np.eye(4)
        T_obj[:3, :3] = G.matrix_from_quat(G.yaw_quat(math.radians(o["yaw_deg"])))
        T_obj[:3, 3] = o["center"]
        rel = np.linalg.inv(T_tcp) @ T_obj
        if np.linalg.norm(rel[:3, 3]) > 0.08:
            raise HarnessError(f"'{id}' is {np.linalg.norm(rel[:3, 3]) * 100:.1f} cm from the jaws; move to it before attaching")
        co = self._co(id, o)
        co.header.frame_id = self.tcp
        q = G.quat_from_matrix(rel[:3, :3])
        co.primitive_poses[0] = Pose(position=Point(x=rel[0, 3], y=rel[1, 3], z=rel[2, 3]), orientation=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]))
        aco = AttachedCollisionObject(link_name=self.tcp, object=co, touch_links=list(self.cfg["touch_links"]))
        ps = PlanningScene()  # MoveIt drops the world copy of `id` itself when it attaches it
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [aco]
        self.ros.apply_scene(ps)
        self.held = {"id": id, "T_rel": rel.round(5).tolist(), "size": o["size"], "shape": o["shape"]}
        self._bump()
        return True

    def detach(self):
        """Release the held object into the world where it is now (call after opening the gripper)."""
        if not self.held:
            raise HarnessError("nothing is attached")
        id = self.held["id"]
        o = self.objects[id]
        T = self.fk(self.q_now()) @ np.array(self.held["T_rel"])
        o["center"] = T[:3, 3].round(4).tolist()
        o["yaw_deg"] = round(math.degrees(math.atan2(T[1, 0], T[0, 0])), 1)
        aco = AttachedCollisionObject(link_name=self.tcp, object=CollisionObject(id=id, operation=CollisionObject.REMOVE))
        ps = PlanningScene()
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [aco]
        self.ros.apply_scene(ps)
        self.ros.apply_scene(PlanningScene(world=_world([self._co(id, o)])))
        self.held = None
        if o.get("touch_allowed"):
            self.ros.set_allowed(id, self.cfg["touch_links"], True)
        self._bump()
        return dict(id=id, **o)

    def _bump(self):
        self.scene_version += 1

    # ------------------------------------------------------------------ planning
    def _speed(self, speed):
        s = self.cfg["default_speed"] if speed is None else float(speed)
        if not 0 < s <= self.cfg["max_speed"]:
            raise HarnessError(f"speed must be in (0, {self.cfg['max_speed']}]")
        return s

    def _pose_msg(self, pos, quat):
        p = Pose(position=Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2])),
                 orientation=Quaternion(x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3])))
        return p

    def _check_target(self, pos):
        ws = self.cfg["workspace"]
        if not G.in_box(pos, ws):
            raise HarnessError(f"target {np.round(pos, 3).tolist()} is outside the workspace box {ws}")

    def solve_ik(self, pos, pitch_deg=90.0, yaw_deg=None, quat=None):
        """Joint values that put the tool at `pos` with the given approach. Raises if unreachable."""
        pos = np.asarray(pos, float)
        self._check_target(pos)
        quat = G.tool_orientation(pos, pitch_deg, yaw_deg) if quat is None else np.asarray(quat, float)
        q = self._ik(pos, quat, {j: v for j, v in self.q_now().items() if j in self.arm_joints}, tries=8, tol_m=0.005, tol_deg=5.0)
        if q is None:
            raise HarnessError(f"no collision-free IK for pos={pos.round(3).tolist()} pitch={pitch_deg} yaw={yaw_deg}. "
                               "Either the target is inside an obstacle (one you registered, or one the depth camera sees), "
                               "or the arm cannot point that way there: straight down only works low and close to the base, "
                               "so try a lower pitch (45-70), another yaw, or a point nearer the base.")
        return {j: q[j] for j in self.arm_joints}

    def plan_pose(self, pos, pitch_deg=90.0, yaw_deg=None, quat=None, speed=None):
        """Plan a collision-free motion (any path) that ends with the tool at `pos`."""
        q = self.solve_ik(pos, pitch_deg, yaw_deg, quat)
        return self.plan_joints(q, speed, _kind=f"pose {np.round(pos, 3).tolist()} pitch={pitch_deg} yaw={yaw_deg}")

    def plan_joints(self, q, speed=None, _kind=None):
        """Plan to joint values (dict by name, or list in arm order)."""
        if not isinstance(q, dict):
            q = dict(zip(self.arm_joints, q))
        for j, v in q.items():
            if j not in self.limits:
                raise HarnessError(f"unknown joint '{j}'. Arm joints: {self.arm_joints}")
            lo, hi = self.limits[j]
            if not lo <= v <= hi:
                raise HarnessError(f"{j}={v:.3f} is outside its limits [{lo:.3f}, {hi:.3f}]")
        code, traj = self.ros.plan_joints(self.group, q, self._speed(speed))
        if code != MoveItErrorCodes.SUCCESS:
            raise HarnessError(f"MoveIt could not plan: {_err(code)}. The goal may be in collision or boxed in by obstacles.")
        return self._register(traj, _kind or "joints")

    def plan_named(self, name, speed=None):
        named = self.cfg["named_poses"]
        if name not in named:
            raise HarnessError(f"known poses: {sorted(named)}")
        return self.plan_joints(named[name], speed, _kind=f"named {name}")

    def plan_line(self, pos, pitch_deg=90.0, yaw_deg=None, quat=None, speed=None):
        """Plan a straight-line tool motion to `pos` (for approaching and leaving a grasp)."""
        pos = np.asarray(pos, float)
        self._check_target(pos)
        if quat is None:
            if yaw_deg is None and abs(pitch_deg - 90) < 1e-6:
                T = self.fk(self.q_now())  # keep the current jaw yaw for a vertical move
                quat = G.quat_from_matrix(T[:3, :3])
            else:
                quat = G.tool_orientation(pos, pitch_deg, yaw_deg)
        # MoveIt's Cartesian planner makes one IK attempt per step, which pick_ik (stochastic)
        # often misses on this 5-joint arm. So we walk the line ourselves: IK every 5 mm,
        # seeded with the previous step, rejecting flips, then time the joint path.
        q0 = self.q_now()
        start = self.fk(q0)[:3, 3]
        n = max(2, int(math.ceil(np.linalg.norm(pos - start) / 0.005)))
        path = [np.array([q0[j] for j in self.arm_joints])]
        for i in range(1, n + 1):
            p = start + (pos - start) * i / n
            q = self._ik(p, quat, dict(zip(self.arm_joints, path[-1])), tries=6, max_jump=0.35,
                         tol_m=self.cfg.get("ik_tol_m", 0.003), tol_deg=self.cfg.get("ik_tol_deg", 3.0))
            if q is None:
                raise HarnessError(f"straight line blocked after {100 * (i - 1) / n:.0f}% of the way at {p.round(3).tolist()}: "
                                   "something is in the way, or the arm cannot keep that orientation along the line.")
            path.append(np.array([q[j] for j in self.arm_joints]))
        sp = self._speed(speed)
        # straight lines are for approaching and leaving contact: cap the tool at 0.2 m/s x speed
        traj = self._time_path(np.array(path), sp, min_seg=np.linalg.norm(pos - start) / n / (0.2 * sp))
        return self._register(traj, f"line to {pos.round(3).tolist()}")

    def _ik(self, pos, quat, seed: dict, tries=4, max_jump=None, tol_m=0.003, tol_deg=3.0):
        ps = PoseStamped(pose=self._pose_msg(pos, quat))
        ps.header.frame_id = self.frame
        z_goal = G.matrix_from_quat(quat)[:, 2]
        # pick_ik is a stochastic optimiser: when it misses from where the arm is, retry from the
        # named poses (unless the caller needs continuity, as straight lines do).
        seeds = [seed] + ([] if max_jump is not None else [dict(zip(self.arm_joints, v)) for v in self.cfg["named_poses"].values()])
        for k in range(tries):
            sd = seeds[k % len(seeds)]
            js = JointState(name=list(sd), position=[float(v) for v in sd.values()])
            code, sol = self.ros.ik(self.group, self.tcp, ps, js, avoid_collisions=True)
            if code != MoveItErrorCodes.SUCCESS:
                continue
            q = dict(zip(sol.name, sol.position))
            T = self.fk(q)
            if np.linalg.norm(T[:3, 3] - pos) > tol_m or G.angle_between(T[:3, 2], z_goal) > tol_deg:
                continue
            if max_jump is not None and max(abs(q[j] - seed[j]) for j in self.arm_joints) > max_jump:
                continue
            return q
        return None

    def _time_path(self, path, speed, min_seg=0.02):
        """Time a dense joint path: each segment as slow as the slowest joint needs (velocity
        limit x speed), with the first and last 20% eased in and out."""
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        vmax = np.array([self.vel_limits.get(j, 1.5) for j in self.arm_joints]) * speed
        d = np.abs(np.diff(path, axis=0))
        seg = np.maximum((d / vmax).max(axis=1), min_seg)
        k = len(seg)
        ease = np.ones(k)
        m = max(1, k // 5)
        for i in range(m):
            f = 1.0 + 2.0 * (1 - (i + 1) / (m + 1))
            ease[i] = max(ease[i], f)
            ease[k - 1 - i] = max(ease[k - 1 - i], f)
        t = np.concatenate([[0.0], np.cumsum(seg * ease)])
        vel = np.zeros_like(path)
        vel[1:-1] = (path[2:] - path[:-2]) / (t[2:] - t[:-2])[:, None]
        traj = RobotTrajectory()
        jt = traj.joint_trajectory
        jt.header.frame_id = self.frame
        jt.joint_names = list(self.arm_joints)
        for q, v, ti in zip(path, vel, t):
            sec = int(ti)
            jt.points.append(JointTrajectoryPoint(positions=q.tolist(), velocities=v.tolist(),
                                                  time_from_start=Duration(sec=sec, nanosec=int((ti - sec) * 1e9))))
        return traj

    def _register(self, traj, kind):
        jt = traj.joint_trajectory
        names = list(jt.joint_names)
        if len(jt.points) < 2:  # already there: a plan that does nothing
            pid = f"p{next(self._ids)}"
            tcp = self.fk(self.q_now())[:3, 3].round(3).tolist()
            plan = {"id": pid, "kind": kind + " (already there)", "duration": 0.0, "n_points": 0, "start_tcp": tcp, "end_tcp": tcp,
                    "min_z": tcp[2], "peak_tcp_speed": 0.0, "issues": [], "ok": True}
            self.plans[pid] = {**plan, "_noop": True, "_t": time.time(), "_scene": self.scene_version}
            return plan
        qs = np.array([p.positions for p in jt.points])
        ts = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in jt.points])
        tcp = np.array([self.fk(dict(zip(names, q)))[:3, 3] for q in qs])
        issues = []
        ws = self.cfg["workspace"]
        out = [i for i, p in enumerate(tcp) if not G.in_box(p, ws)]
        if out:
            issues.append({"kind": "workspace", "severity": "error",
                           "message": f"the tool leaves the workspace box at {len(out)} of {len(tcp)} points (first at t={ts[out[0]]:.2f}s, {tcp[out[0]].round(3).tolist()})"})
        dt = np.diff(ts)
        v = np.linalg.norm(np.diff(tcp, axis=0), axis=1) / np.maximum(dt, 1e-6)
        vmax = float(v.max()) if len(v) else 0.0
        if vmax > self.cfg["max_tcp_speed"]:
            issues.append({"kind": "speed", "severity": "error",
                           "message": f"tool speed peaks at {vmax:.2f} m/s (limit {self.cfg['max_tcp_speed']}); plan again with a lower speed"})
        pid = f"p{next(self._ids)}"
        plan = {"id": pid, "kind": kind, "duration": round(float(ts[-1]), 2), "n_points": len(ts),
                "start_tcp": tcp[0].round(3).tolist(), "end_tcp": tcp[-1].round(3).tolist(),
                "min_z": round(float(tcp[:, 2].min()), 3), "peak_tcp_speed": round(vmax, 3),
                "issues": issues, "ok": not any(i["severity"] == "error" for i in issues)}
        self.plans[pid] = {**plan, "_traj": traj, "_names": names, "_qs": qs, "_ts": ts, "_tcp": tcp,
                           "_t": time.time(), "_scene": self.scene_version}
        while len(self.plans) > 20:
            self.plans.pop(next(iter(self.plans)))
        return plan

    def _plan(self, plan_id):
        pid = plan_id["id"] if isinstance(plan_id, dict) else plan_id
        if pid not in self.plans:
            raise HarnessError(f"no plan '{pid}' (plans expire; known: {sorted(self.plans)})")
        return self.plans[pid]

    # ------------------------------------------------------------------ preview
    def preview(self, plan_id, path=None):
        from .render import render_plan
        p = self._plan(plan_id)
        if p.get("_noop"):
            raise HarnessError(f"plan {p['id']} does nothing: the arm is already there")
        links = self.link_chain
        frames = [self.fk(dict(zip(p["_names"], q)), links) for q in p["_qs"][[0, len(p["_qs"]) // 2, -1]]]
        arms = [np.array([f[l][:3, 3] for l in links]) for f in frames]
        path = Path(path) if path else self.workdir / "images" / f"plan_{p['id']}_{int(time.time())}.png"
        render_plan(path, p["_tcp"], arms, self.list_objects() + [dict(id="table", **self._table)], self.cfg["workspace"],
                    title=f"{p['id']}: {p['kind']} ({p['duration']} s)", issues=p["issues"])
        return str(path)

    # ------------------------------------------------------------------ motion
    def execute(self, plan_id):
        p = self._plan(plan_id)
        if p.get("_noop"):
            del self.plans[p["id"]]
            return {"done": True, "tcp": p["end_tcp"]}
        if not p["ok"]:
            raise HarnessError(f"plan {p['id']} has errors and will not run: {[i['message'] for i in p['issues']]}")
        if time.time() - p["_t"] > self.cfg["plan_ttl_s"]:
            raise HarnessError(f"plan {p['id']} is older than {self.cfg['plan_ttl_s']} s; plan again")
        if p["_scene"] != self.scene_version:
            raise HarnessError(f"the scene changed after plan {p['id']} was made (objects added, moved, attached); plan again")
        q = self.q_now()
        dev = max(abs(q[n] - v) for n, v in zip(p["_names"], p["_qs"][0]))
        if dev > self.cfg["start_tolerance_rad"]:
            raise HarnessError(f"the arm has moved {dev:.3f} rad since plan {p['id']} was made; plan again")
        # Re-check the path against the current scene (the OctoMap may have changed).
        idx = np.unique(np.linspace(0, len(p["_qs"]) - 1, min(len(p["_qs"]), 15)).astype(int))
        for i in idx:
            js = JointState(name=p["_names"], position=[float(v) for v in p["_qs"][i]])
            ok, contacts = self.ros.state_valid(self.group, js)
            if not ok:
                raise HarnessError(f"plan {p['id']} now collides at t={p['_ts'][i]:.2f}s: {contacts[:3]}. Plan again.")
        self._record("execute", p["id"], p["kind"])
        del self.plans[p["id"]]  # a plan runs at most once
        try:
            code = self.ros.execute(p["_traj"], timeout=p["duration"] + 15)
        except RosError as e:
            raise HarnessError(str(e))
        if code != MoveItErrorCodes.SUCCESS:
            raise HarnessError(f"execution ended with {_err(code)} (stopped, or the controller fell behind). Call observe().")
        return {"done": True, "tcp": self.fk(self.q_now())[:3, 3].round(4).tolist()}

    def gripper(self, position="open", duration=1.0):
        """'open', 'close' or a joint value in rad."""
        g = self.cfg["gripper"]
        if isinstance(position, str):
            if position not in ("open", "close", "closed"):
                raise HarnessError("gripper takes 'open', 'close' or a number")
            v = g["open"] if position == "open" else g["closed"]
        else:
            v = float(position)
            lo, hi = min(g["open"], g["closed"]), max(g["open"], g["closed"])
            if not lo - 0.2 <= v <= hi + 0.2:
                raise HarnessError(f"gripper value must be within [{lo}, {hi}]")
        self._record("gripper", position)
        try:
            self.ros.move_gripper(v, duration=float(duration))
        except RosError as e:
            raise HarnessError(str(e))
        return {"gripper": round(self.q_now().get("gripper", float("nan")), 3)}

    def stop(self):
        n = self.ros.stop()
        self._record("stop", n)
        return {"cancelled": n}

    def _record(self, *a):
        self.log.append((round(time.time(), 2),) + a)


def _world(cos):
    from moveit_msgs.msg import PlanningSceneWorld
    return PlanningSceneWorld(collision_objects=cos)


# Calls the agent may make over RPC (anything else is refused).
API = ["observe", "list_objects", "add_object", "remove_object", "allow_touch", "attach", "detach", "solve_ik", "plan_pose",
       "plan_joints", "plan_named", "plan_line", "preview", "execute", "gripper", "stop"]
