"""The arm model: the one answer to "where is the tool".

`Arm` is the interface every caller uses. It works in **encoder angles** (what the joints report and
what a trajectory commands) and in **true poses** (where the tool really is):

  pose(q)            the true pose of the tool, or of other links, for encoder angles q
  reach(pos, quat)   encoder angles whose true tool pose is the one asked for, or None
  true(q)            where the joints really are: q with the joint offsets added
  joints, links, limits, vel_limits, frame, offsets

The calibrated joint offsets (calibrate_scene solves them) are applied here and nowhere else: added
on the way into the kinematics, subtracted on the way out. With all offsets zero the arm model
answers exactly as its adapter does.

Behind the seam sits an adapter that knows one arm's kinematics in its own joint angles and nothing
about offsets: `fk(q, links)`, `ik(pos, quat, seed, collisions)`, and the same five facts about the
joints. `MoveItArm` is the real one; `ToyArm` is a four-joint arm in plain Python for tests without ROS.
"""

import tempfile
import threading
from pathlib import Path

import numpy as np

from . import geometry as G
from .perception import geom


class Arm:
    def __init__(self, kin, seeds=()):
        """`kin`: the adapter. `seeds`: joint poses (arm order) for reach() to start again from when it misses."""
        self.kin = kin
        self.joints, self.links, self.limits, self.vel_limits, self.frame = kin.joints, kin.links, kin.limits, kin.vel_limits, kin.frame
        self.seeds = [dict(zip(self.joints, s)) for s in seeds]
        self.offsets = np.zeros(len(self.joints))  # rad, added to the encoders' angles: where the joints really are
        self.margin = 0.0  # rad: reach() keeps this far inside every joint limit (a servo may stall short of the end of its range)

    def true(self, q, offsets=None) -> dict:
        """Where the joints really are for encoder angles q (a dict by joint name, or a sequence in arm order)."""
        q = q if isinstance(q, dict) else dict(zip(self.joints, q))
        return {**q, **{j: q[j] + o for j, o in zip(self.joints, self.offsets if offsets is None else offsets)}}

    def pose(self, q, offsets=None, links=None):
        """The tool's true 4x4 pose in the base frame for encoder angles q, or {link: pose} for `links`.
        `offsets`: other joint offsets than the calibrated ones (calibration tries them while it solves them)."""
        return self.kin.fk(self.true(q, offsets), links)

    def reach(self, pos, quat, seed: dict, tries=4, max_jump=None, tol_m=0.003, tol_deg=3.0, collisions=True):
        """Encoder angles whose true tool pose is (pos, quat) within the tolerances, or None. `seed`: encoder angles
        to start from; `max_jump`: no joint may end further than this from the seed (rad), for continuity along a line."""
        z_goal = G.matrix_from_quat(quat)[:, 2]
        # the solver may be a stochastic optimiser (pick_ik): when it misses from the seed, retry from the
        # other seeds (unless the caller needs continuity, as straight lines do)
        seeds = [seed] + ([] if max_jump is not None else self.seeds)
        for k in range(tries):
            q = self.kin.ik(pos, quat, self.true(seeds[k % len(seeds)]), collisions)
            if q is None:
                continue
            T = self.kin.fk(q)
            if np.linalg.norm(T[:3, 3] - pos) > tol_m or G.angle_between(T[:3, 2], z_goal) > tol_deg:
                continue
            q = self.true(q, -self.offsets)  # the solver answers in true angles: back to what the encoders will read there
            if max_jump is not None and max(abs(q[j] - seed[j]) for j in self.joints) > max_jump:
                continue
            if any(not self.limits[j][0] + self.margin <= q[j] <= self.limits[j][1] - self.margin for j in self.joints):  # the limits hold for the encoders' angles
                continue
            return q
        return None


class MoveItArm:
    """Adapter: MoveIt's own robot model for FK, move_group's IK service (collision-checked against its planning scene) for IK."""

    def __init__(self, ros, group, tcp, frame=None):
        from moveit.core.robot_model import RobotModel
        from moveit.core.robot_state import RobotState
        d = Path(tempfile.mkdtemp(prefix="rua_model_"))
        (d / "r.urdf").write_text(ros.urdf)
        (d / "r.srdf").write_text(ros.srdf)
        model = RobotModel(urdf_xml_path=str(d / "r.urdf"), srdf_xml_path=str(d / "r.srdf"))
        self.ros, self.group, self.tcp = ros, group, tcp
        # All positions are in the planning frame: the robot's root link (base on the table).
        self.frame = frame or model.model_frame
        self._state, self._lock = RobotState(model), threading.Lock()
        jmg = model.get_joint_model_group(group)
        self.joints = list(jmg.active_joint_model_names)
        self.links = list(jmg.link_model_names)
        b = jmg.active_joint_model_bounds
        self.limits = {j: (bb[0].min_position, bb[0].max_position) for j, bb in zip(self.joints, b)}
        self.vel_limits = {j: bb[0].max_velocity for j, bb in zip(self.joints, b) if bb[0].velocity_bounded}

    def fk(self, q: dict, links=None):
        with self._lock:
            s = self._state
            s.joint_positions = {k: float(v) for k, v in q.items()}
            s.update()
            if links is None:
                return np.array(s.get_global_link_transform(self.tcp))
            return {l: np.array(s.get_global_link_transform(l)) for l in links}

    def ik(self, pos, quat, seed: dict, collisions=True):
        from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
        from moveit_msgs.msg import MoveItErrorCodes
        from sensor_msgs.msg import JointState
        ps = PoseStamped(pose=Pose(position=Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2])),
                                   orientation=Quaternion(x=float(quat[0]), y=float(quat[1]), z=float(quat[2]), w=float(quat[3]))))
        ps.header.frame_id = self.frame
        js = JointState(name=list(seed), position=[float(v) for v in seed.values()])
        code, sol = self.ros.ik(self.group, self.tcp, ps, js, avoid_collisions=collisions)
        return dict(zip(sol.name, sol.position)) if code == MoveItErrorCodes.SUCCESS else None


class ToyArm:
    """Adapter: a four-joint arm in plain Python (base yaw, shoulder, elbow, wrist roll; tool pointing down at zero).
    For tests without ROS. Nothing to collide with, and four joints cannot reach every pose: reach() checks what it gets."""

    joints = ["yaw", "shoulder", "elbow", "roll"]
    links = ["upper", "fore", "tool"]
    limits = {j: (-np.pi, np.pi) for j in joints}
    vel_limits = {j: 1.5 for j in joints}
    frame = "base"
    FLIP = geom.rpy(np.pi, 0, 0)

    def __init__(self, base=None):
        """`base`: where the arm stands in the frame its poses are given in (an arm of a cell); None: at the origin."""
        self.base = np.eye(4) if base is None else np.asarray(base, float)

    def fk(self, q: dict, links=None):
        y, s, e, r = (q[j] for j in self.joints)
        upper = self.base @ geom.make_T(geom.rpy(0, 0, y), [0, 0, 0.10]) @ geom.make_T(geom.rpy(0, s, 0))
        fore = upper @ geom.make_T(None, [0.15, 0, 0]) @ geom.make_T(geom.rpy(0, e, 0))
        F = {"upper": upper, "fore": fore, "tool": fore @ geom.make_T(None, [0.12, 0, 0]) @ geom.make_T(self.FLIP @ geom.rpy(0, 0, r))}
        return F["tool"] if links is None else {l: F[l] for l in links}

    def ik(self, pos, quat, seed: dict, collisions=True):
        from scipy.optimize import least_squares
        R = G.matrix_from_quat(quat)

        def err(x):
            T = self.fk(dict(zip(self.joints, x)))
            return np.concatenate([T[:3, 3] - pos, 0.1 * (T[:3, :3] - R).ravel()])  # 0.1 m: a turn weighs as that lever's travel

        lo, hi = np.array(list(self.limits.values())).T
        return dict(zip(self.joints, least_squares(err, np.clip([seed[j] for j in self.joints], lo, hi), bounds=(lo, hi)).x))
