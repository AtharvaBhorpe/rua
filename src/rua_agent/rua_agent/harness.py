"""The harness: the only thing the agent can call to move the robot.

Every motion goes plan -> (preview) -> execute. A plan comes from MoveIt (collision-checked
against the robot itself, the table, the scene model's objects (scene.py) and, if enabled, the
depth camera's OctoMap). The harness looks at the scene before and after every motion. On top of MoveIt the harness adds its own policy checks (harness.yaml):
the tool must stay inside the workspace box, the tool's speed is capped, and a plan can only be
executed while it is fresh, the arm is still where it starts and the scene has not changed.

Errors the agent should react to are raised as HarnessError with a message that says what to fix.
"""

import itertools
import math
import os
import sys
import tempfile
import termios
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.msg import MoveItErrorCodes
from sensor_msgs.msg import JointState

from . import geometry as G
from .ros_client import MoveItClient, RosError
from .assist import AssistMixin
from .calibration import CalibMixin
from .scene import HarnessError, SceneMixin

cv2.setNumThreads(2)  # OpenCV otherwise wakes a thread on every core for each small call: they belong to the arm's control loop

ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if k.isupper() and isinstance(v, int)}

def _err(code):
    return ERR.get(code, str(code))


class Harness(SceneMixin, CalibMixin, AssistMixin):
    def __init__(self, cfg_path=None, workdir=None, world=None, allow_truth=False, confirm=False):
        cfg_path = self._resolve_cfg(cfg_path or os.environ.get("RUA_CONFIG") or "so101_pgripper")
        self.cfg, self.cfg_name = yaml.safe_load(Path(cfg_path).read_text()), Path(cfg_path).stem
        self.workdir = Path(workdir or os.environ.get("RUA_WORKDIR", Path.home() / ".rua"))
        (self.workdir / "images").mkdir(parents=True, exist_ok=True)
        self.group, self.tcp = self.cfg["arm_group"], self.cfg["tcp_link"]
        self.ros = MoveItClient()
        self.ros.wait_ready()
        self._load_model()
        self.plans = {}
        self._view_maps = {}  # camera -> what view() needs to undistort its picture
        self._ids = itertools.count(1)
        self.scene_version = 0
        self.log = []
        self.allow_truth = bool(allow_truth)
        self.confirm = bool(confirm)
        self._init_scene(world or os.environ.get("RUA_WORLD"))
        self._perceive()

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
    def _pct(self, rad):
        g = self.cfg["gripper"]
        return float(np.clip(100.0 * (rad - g["closed"]) / (g["open"] - g["closed"]), 0, 100))

    def observe(self):
        """The robot now. Angles in degrees, lengths in metres, the gripper in percent open."""
        q = self.q_now()
        T = self.fk(q)
        pct = self._pct(q.get("gripper", float("nan")))
        return {
            "q": {j: round(math.degrees(q[j]), 2) for j in self.arm_joints},
            "gripper": round(pct, 1), "jaw_opening_m": round(self.cfg["gripper"]["jaw_max_m"] * pct / 100, 4),
            "jaw_max_m": self.cfg["gripper"]["jaw_max_m"],
            "tcp": {"pos": T[:3, 3].round(4).tolist(), "quat": G.quat_from_matrix(T[:3, :3]).round(4).tolist(),
                    "approach": T[:3, 2].round(3).tolist(), "jaw_yaw_deg": round(math.degrees(math.atan2(T[1, 0], T[0, 0])), 1)},
            "held": self.held,
            "objects": self.objects(),
            "workspace": self.cfg["workspace"],
            "joint_limits": {j: [round(math.degrees(a), 1), round(math.degrees(b), 1)] for j, (a, b) in self.limits.items()},
            "named_poses": sorted(self.cfg["named_poses"]),
            "plans": sorted(self.plans),
            "notes": list(self.tracker.notes),
        }

    def view_state(self, perceive=False, urdf=False):
        """Everything the Rerun viewer (`rua view`) draws, in one call. Not for the agent: it changes nothing, except
        that `perceive` looks at the scene again (the server only passes it on while no other call is running)."""
        if perceive:
            self._perceive()
        q = self._q_cal(self.q_now())  # with the calibrated joint offsets: the twin then lies on the arm in the pictures
        T = self.fk(q)
        cams = {}
        for name, src, Tc in (("scene", self.cam, self.T_base_cam), ("overhead", self.overhead, self.T_base_overhead), ("wrist", self.wrist, None)):
            if src is None:
                continue
            if name == "wrist":  # until calibrate_wrist() has run: where the URDF mounts it, good to about a centimetre
                Tc = self._cam_pose("wrist")[1]
            if name not in self._view_maps:
                # the viewer draws through a plain pinhole: one cached remap takes the lens distortion out and brings the picture
                # down to 1280 wide at most (full-size undistorting eight times a second kept eleven cores busy)
                m, s = src.model, min(1.0, 1280 / src.model.size[0])
                K, size = m.K * [[s], [s], [1]], (round(m.size[0] * s), round(m.size[1] * s))
                self._view_maps[name] = (K, size, *cv2.initUndistortRectifyMap(m.K, m.dist, None, K, size, cv2.CV_16SC2))
            K, size, m1, m2 = self._view_maps[name]
            img = cv2.remap(self.rgb(name, fresh=False), m1, m2, cv2.INTER_LINEAR)
            d = self.depth(name, fresh=False)
            cams[name] = {"jpeg": cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(), "K": K.tolist(), "size": list(size),
                          "T_world_cam": None if Tc is None else np.asarray(Tc).tolist(), "depth": None if d is None else d[::2, ::2].astype(np.float16),
                          "nominal": name == "wrist" and self.T_tcp_wrist is None}
        plan = None
        if self.plans:  # the newest plan is drawn until it has run (a plan that ran is forgotten)
            p = list(self.plans.values())[-1]
            n = len(p.get("_qs", []))
            plan = {"id": p["id"], "ok": bool(p["ok"]), "kind": p["kind"], "steps": [int(i) for i in np.unique(np.linspace(0, n - 1, min(40, n)).astype(int))] if n else [], "n": n,
                    "issues": [i["message"] for i in p["issues"]], "tcp": [t.tolist() for t in self._plan_poses(p)]}
        ws = self.cfg["workspace"]
        out = {"robot": self.cfg_name, "q": {j: float(v) for j, v in q.items()}, "tcp": T.tolist(), "gripper": self._pct(q.get("gripper", float("nan"))) / 100,
               "jaw_max": self.cfg["gripper"]["jaw_max_m"], "box": [*ws["x"], *ws["y"]], "table_z": self.cfg["table_z"], "objects": self.objects(), "held": self.held and self.held["id"],
               "plan": plan, "grasp": self._grasp, "last": [str(x) for x in self.log[-1]] if self.log else [], "notes": list(self.tracker.notes), "cams": cams,
               "board": None if self.T_base_board is None else self.T_base_board.tolist(), "gripper_tag": (self.cfg.get("calibration") or {}).get("gripper_marker", {}).get("id")}
        if urdf:
            out["urdf"] = self.ros.urdf
        return out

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
        """Joint angles (deg) that put the tool at `pos` with the given approach. Raises if unreachable."""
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

    def ik(self, pos, pitch_deg=90.0, yaw_deg=None, quat=None):
        return {j: round(math.degrees(v), 3) for j, v in self.solve_ik(pos, pitch_deg, yaw_deg, quat).items()}

    def plan_pose(self, pos, pitch_deg=90.0, yaw_deg=None, quat=None, speed=None):
        """Plan a collision-free motion (any path) that ends with the tool at `pos`."""
        q = self.solve_ik(pos, pitch_deg, yaw_deg, quat)
        return self.plan_joints(q, speed, _kind=f"pose {np.round(pos, 3).tolist()} pitch={pitch_deg} yaw={yaw_deg}", _rad=True)

    def plan_joints(self, q, speed=None, _kind=None, _rad=False):
        """Plan to joint angles in degrees (dict by name, or list in arm order)."""
        if not isinstance(q, dict):
            if len(q) != len(self.arm_joints):
                raise HarnessError(f"this arm has {len(self.arm_joints)} joints: {self.arm_joints}")
            q = dict(zip(self.arm_joints, q))
        if not _rad:
            q = {j: math.radians(v) for j, v in q.items()}
        for j, v in q.items():
            if j not in self.limits:
                raise HarnessError(f"unknown joint '{j}'. Arm joints: {self.arm_joints}")
            lo, hi = self.limits[j]
            if not lo <= v <= hi:
                raise HarnessError(f"{j}={math.degrees(v):.1f} deg is outside its limits [{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]")
        now = self.q_now()
        q = {**{j: now[j] for j in self.arm_joints}, **q}  # joints not named stay where they are: MoveIt would put them anywhere
        code, traj = self.ros.plan_joints(self.group, q, self._speed(speed))
        if code != MoveItErrorCodes.SUCCESS:
            raise HarnessError(f"MoveIt could not plan: {_err(code)}. The goal may be in collision or boxed in by obstacles.")
        return self._register(traj, _kind or "joints")

    def plan_named(self, name, speed=None):
        named = self.cfg["named_poses"]
        if name not in named:
            raise HarnessError(f"known poses: {sorted(named)}")
        return self.plan_joints(named[name], speed, _kind=f"named {name}", _rad=True)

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
        sp = self._speed(speed)
        ps = PoseStamped(pose=self._pose_msg(pos, quat))
        ps.header.frame_id = self.frame
        code, traj = self.ros.plan_line(self.group, self.tcp, ps, sp)  # Pilz LIN: acceleration-limited, in C++
        if code == MoveItErrorCodes.SUCCESS:
            return self._register(traj, f"line to {pos.round(3).tolist()}")
        # Fallback when Pilz refuses (its one IK answer per step can jump): walk the line ourselves, IK every 5 mm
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
        # straight lines are for approaching and leaving contact: cap the tool at 0.2 m/s x speed
        traj = self._time_path(np.array(path), sp, min_seg=np.linalg.norm(pos - start) / n / (0.2 * sp))
        return self._register(traj, f"line (own walk, Pilz said {_err(code)}) to {pos.round(3).tolist()}")

    def plan_swivel(self, joint, deg, speed=None):
        """Turn one joint by `deg` while the other joints hold the tool where it is (7-joint arms: the elbow swings)."""
        if len(self.arm_joints) < 7:
            raise HarnessError("only a 7-joint arm can move its joints without moving its tool")
        if joint not in self.arm_joints:
            raise HarnessError(f"unknown joint '{joint}'. Arm joints: {self.arm_joints}")
        q0 = self.q_now()
        T0 = self.fk(q0)
        k = self.arm_joints.index(joint)
        rest = [i for i in range(len(self.arm_joints)) if i != k]

        def err(q):  # tool pose error, 6-vector: position (m) and small rotation (rad)
            T = self.fk(dict(zip(self.arm_joints, q)))
            R = T0[:3, :3] @ T[:3, :3].T
            return np.concatenate([T0[:3, 3] - T[:3, 3], 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])])

        q = np.array([q0[j] for j in self.arm_joints])
        n = max(2, int(math.ceil(abs(deg) / 2)))  # 2-degree steps
        path = [q.copy()]
        quat = G.quat_from_matrix(T0[:3, :3])
        for i in range(1, n + 1):
            q[k] += math.radians(deg) / n
            for _ in range(10):  # damped Newton on the other six joints, steps capped: near-singular poses would fling them
                e = err(q)
                D = np.column_stack([(err(q + 1e-4 * np.eye(len(q))[c]) - e) / 1e-4 for c in rest])
                dq = D.T @ np.linalg.solve(D @ D.T + 1e-4 * np.eye(6), e)
                q[rest] -= dq * min(1.0, 0.1 / max(np.abs(dq).max(), 1e-12))
            e = err(q)
            bad = [j for j, v in zip(self.arm_joints, q) if not self.limits[j][0] <= v <= self.limits[j][1]]
            if np.linalg.norm(e[:3]) > 0.002 or np.degrees(np.linalg.norm(e[3:])) > 1.0 or bad:
                raise HarnessError(f"{joint} can turn only {deg * (i - 1) / n:+.0f} deg with the tool held still"
                                   + (f": {bad} would pass their limits" if bad else ": the other joints cannot make up for it"))
            if self._ik(T0[:3, 3], quat, dict(zip(self.arm_joints, q)), tries=1, max_jump=0.05) is None:  # collision-free here?
                raise HarnessError(f"swivel blocked after {deg * (i - 1) / n:+.0f} deg of {joint}: the arm would hit something")
            path.append(q.copy())
        return self._register(self._time_path(np.array(path), self._speed(speed)), f"swivel {joint} {deg:+.0f} deg, tool held")

    def _ik(self, pos, quat, seed: dict, tries=4, max_jump=None, tol_m=0.003, tol_deg=3.0, collisions=True):
        ps = PoseStamped(pose=self._pose_msg(pos, quat))
        ps.header.frame_id = self.frame
        z_goal = G.matrix_from_quat(quat)[:, 2]
        # pick_ik is a stochastic optimiser: when it misses from where the arm is, retry from the
        # named poses (unless the caller needs continuity, as straight lines do).
        seeds = [seed] + ([] if max_jump is not None else [dict(zip(self.arm_joints, v)) for v in self.cfg["named_poses"].values()])
        for k in range(tries):
            sd = seeds[k % len(seeds)]
            js = JointState(name=list(sd), position=[float(v) for v in sd.values()])
            code, sol = self.ros.ik(self.group, self.tcp, ps, js, avoid_collisions=collisions)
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
        objs = [{"id": o.id, "size": [float(v) for v in o.size], "center": [float(o.center[0]), float(o.center[1]), float(o.bottom_z + o.size[2] / 2)],
                 "yaw_deg": float(o.yaw_deg)} for o in self.tracker.all() + [self._table]]
        render_plan(path, p["_tcp"], arms, objs, self.cfg["workspace"],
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
            raise HarnessError(f"the scene changed after plan {p['id']} was made (objects defined, forgotten, attached); plan again")
        if self.T_base_cam is not None and not p["kind"].startswith("line") and time.time() - self._looked_t > self.cfg.get("perception", {}).get("fresh_s", 1.5):
            self._perceive()  # look before a big move (not a short line: the arm hides the target then anyway); the check below catches what moved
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
        self._ask(f"execute {p['id']}: {p['kind']}, {p['duration']} s, tool ends at {p['end_tcp']}")
        self._record("execute", p["id"], p["kind"])
        del self.plans[p["id"]]  # a plan runs at most once
        try:
            code = self.ros.execute(p["_traj"], timeout=p["duration"] + 15)
        except RosError as e:
            raise HarnessError(str(e))
        self._perceive()  # and look after: the model is fresh for the next plan
        if code != MoveItErrorCodes.SUCCESS:
            raise HarnessError(f"execution ended with {_err(code)} (stopped, or the controller fell behind). Call observe().")
        return {"done": True, "tcp": self.fk(self.q_now())[:3, 3].round(4).tolist()}

    def gripper(self, position="open", duration=1.0):
        """'open', 'close', or percent open (0 = closed, 100 = fully open). Returns where the jaws stopped:
        `stalled` means they stopped short of what was asked, which is how a held object shows."""
        g = self.cfg["gripper"]
        if isinstance(position, str):
            if position not in ("open", "close", "closed"):
                raise HarnessError("gripper takes 'open', 'close' or percent open (0..100)")
            pct = 100.0 if position == "open" else 0.0
        else:
            pct = float(position)
            if not 0 <= pct <= 100:
                raise HarnessError("gripper percent must be within 0..100 (0 = closed)")
        self._ask(f"gripper to {pct:.0f} % open")
        self._record("gripper", position)
        goal = pct
        if self.world is not None:  # the practice world decides where the jaws stop, as a box between them would
            self._sync_world()
            goal = 100.0 * self.world.set_jaws(g["jaw_max_m"] * pct / 100)["opening"] / g["jaw_max_m"]
        try:
            self.ros.move_gripper(g["closed"] + (g["open"] - g["closed"]) * goal / 100, duration=float(duration))
        except RosError as e:
            raise HarnessError(str(e))
        got, t_end = None, time.time() + 2.0  # the servo trails the 1 s trajectory by ~0.5 s: read once the jaws stop
        while True:
            prev, got = got, self._pct(self.q_now().get("gripper", float("nan")))
            if (prev is not None and abs(got - prev) < 0.5) or time.time() > t_end:
                break
            time.sleep(0.1)
        if self.world is not None:
            self._sync_world()
        return {"gripper": round(got, 1), "jaw_opening_m": round(g["jaw_max_m"] * got / 100, 4), "stalled": bool(got > pct + 4)}

    def _ask(self, what):
        """Confirm mode (`rua serve --confirm`): whoever sits at the server's terminal lets each motion go with Enter."""
        if not self.confirm:
            return
        try:
            if sys.stdin.isatty():
                termios.tcflush(sys.stdin, termios.TCIFLUSH)  # drop keys typed before the prompt: a queued Enter would approve this motion
            no = input(f"\n>>> {what}\n    Enter = go, anything else = refuse: ").strip()
        except EOFError:
            no = "no terminal to ask at"
        if no:
            raise HarnessError(f"the operator refused this motion ({no}). Ask them why before trying again.")

    def stop(self):
        n = self.ros.stop()
        self._record("stop", n)
        return {"cancelled": n}

    def _record(self, *a):
        self.log.append((round(time.time(), 2),) + a)


# Calls the agent may make over RPC (anything else is refused).
API = ["observe", "objects", "reperceive", "segment", "define_object", "forget_object", "rgb", "depth", "height_map", "camera", "view",
       "allow_touch", "attach", "detach", "ik", "plan_pose", "plan_joints", "plan_named", "plan_line", "plan_swivel", "preview", "execute", "gripper", "stop",
       "sim_setup", "sim_truth",
       "calibrate_scene", "calibrate_depth", "calibrate_wrist", "relocalize_camera", "check_calibration", "annotate", "grasps", "view_state"]
