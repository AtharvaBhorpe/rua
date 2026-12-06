"""The ROS side of the harness: joint states, each arm's trajectory and gripper controllers, the station bridge's report.
Planning is not here (planner.py, FLASK); a planned trajectory goes straight to the joint_trajectory_controllers.

Everything here talks ROS; nothing here decides what is safe. That is harness.py's job.
"""

import json
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class RosError(Exception):
    pass


class ArmLink:
    """What one arm has of its own on the ROS side: its two controllers, its gripper joint, how old its servo readings are.
    Made by RosClient.arm(). One arm alone uses the default names; in the cell each arm's carry its prefix."""

    def __init__(self, ros, name, controllers, gripper_joint, action_client):
        self.ros, self.name, self.gripper_joint = ros, name, gripper_joint
        self.arm_ac = action_client(ros.node, FollowJointTrajectory, f"/{controllers[0]}/follow_joint_trajectory", callback_group=ros._cb)
        self.gripper_ac = action_client(ros.node, FollowJointTrajectory, f"/{controllers[1]}/follow_joint_trajectory", callback_group=ros._cb)
        self.joints = []   # the arm's joints (the harness sets them): which part of a trajectory is this arm's
        self._halt = [ros.node.create_publisher(JointTrajectory, f"/{c}/joint_trajectory", 10) for c in controllers]
        self._fresh_at = None   # when the station bridge last reported this arm's servo readings fresh; None: no bridge

    def heard(self, fresh):
        if fresh:
            self._fresh_at = time.monotonic()
        elif self._fresh_at is None:
            self._fresh_at = -math.inf   # a bridge that has not been fresh yet

    def readings_age(self):
        """Seconds since the station bridge last reported this arm fresh. None without a bridge (mock hardware, the
        practice world, the serial driver)."""
        return None if self._fresh_at is None else time.monotonic() - self._fresh_at

    def move_gripper(self, position, duration=1.0, timeout=10.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self.gripper_joint]
        sec = int(duration)
        goal.trajectory.points = [JointTrajectoryPoint(positions=[float(position)], time_from_start=Duration(sec=sec, nanosec=int((duration - sec) * 1e9)))]
        if not self.gripper_ac.wait_for_server(timeout_sec=2):
            raise RosError(f"{self.name}: the gripper controller is not available")
        gh = self.ros._wait(self.gripper_ac.send_goal_async(goal), 5, "sending the gripper goal")
        if not gh.accepted:
            raise RosError(f"{self.name}: the gripper controller rejected the goal")
        self.ros._goal_handles.append(gh)
        try:
            res = self.ros._wait(gh.get_result_async(), timeout, "moving the gripper")
        finally:
            self.ros._goal_handles.remove(gh)
        return res.result.error_code

    def halt(self):
        for p in self._halt:
            p.publish(JointTrajectory())   # joint_trajectory_controller treats an empty trajectory as "hold where you are"


def slower(points, te, f):
    """The part of a timed path after `te` (s), `f` times as fast (f < 1: slower), timed from now; [] when none is left."""
    return [((t - te) / f, q, [x * f for x in v]) for t, q, v in points if t > te + 1e-3]


def _dur(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class RosClient:
    def __init__(self, node_name="rua_server"):
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(node_name)
        cb = self._cb = ReentrantCallbackGroup()
        self.arms = {}   # name -> ArmLink
        n = self.node
        self._js = None
        self._js_lock = threading.Lock()
        n.create_subscription(JointState, "/joint_states", self._on_js, 10, callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.urdf = self.srdf = None
        n.create_subscription(String, "/robot_description", lambda m: setattr(self, "urdf", m.data), latched, callback_group=cb)
        n.create_subscription(String, "/robot_description_semantic", lambda m: setattr(self, "srdf", m.data), latched, callback_group=cb)
        self._goal_handles = []
        n.create_subscription(String, "/station_bridge/status", self._on_bridge, 1, callback_group=cb)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(n)
        self._spin = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin.start()

    # ------------------------------------------------------------------ plumbing
    def _on_js(self, msg):
        with self._js_lock:
            self._js = msg

    def arm(self, name, controllers=("arm_controller", "gripper_controller"), gripper_joint="gripper", action_client=ActionClient):
        self.arms[name] = ArmLink(self, name, controllers, gripper_joint, action_client)
        return self.arms[name]

    def _on_bridge(self, msg):
        """The bridge's report, to each arm: its own entry, or every entry when the bridge does not name it (one arm alone:
        the single-arm stacks name the bridge's arm after the robot)."""
        report = json.loads(msg.data)["arms"]
        for a in self.arms.values():
            a.heard(report[a.name]["fresh"] if a.name in report else all(r["fresh"] for r in report.values()))

    def wait_ready(self, timeout=60):
        t0 = time.time()
        while (self._js is None or self.urdf is None) and time.time() - t0 < timeout:
            time.sleep(0.1)
        if self._js is None:
            raise RosError("no /joint_states yet. Are the controllers running?")
        if self.urdf is None:
            raise RosError("robot_description not published (robot_state_publisher)")

    @staticmethod
    def _wait(fut, timeout, what):
        ev = threading.Event()
        fut.add_done_callback(lambda _: ev.set())
        if not ev.wait(timeout):
            raise RosError(f"{what} timed out after {timeout} s")
        return fut.result()

    # ------------------------------------------------------------------ state
    def joint_positions(self):
        with self._js_lock:
            m = self._js
        return dict(zip(m.name, m.position)), m

    # ------------------------------------------------------------------ motion
    def execute(self, traj, timeout, scale=None):
        """Run a planned trajectory {"joint_names", "points": [(t, q, v)]}: each arm's part to its own controller, all at once.
        Returns 0 when every arm finished it (control_msgs' SUCCESSFUL), else the first error code. `scale`: the lidar's
        speed factor now (a callable). When it falls below the one the path was timed at (`traj["lidar_scale"]`), the rest
        of the path is sent again that much slower, from where the arms are on it: the controllers take the new goal in
        place of the running one. It never speeds up again within a motion; at factor 0 (CRITICAL) the arms stop."""
        names, pts, s0 = list(traj["joint_names"]), traj["points"], traj.get("lidar_scale", 1.0)
        handles, end = self._send(names, pts), time.monotonic() + timeout
        futs, sent = [gh.get_result_async() for gh in handles], time.monotonic()   # one result request per goal
        stopped = False
        try:
            while not all(f.done() for f in futs):
                if time.monotonic() > end:
                    raise RosError(f"executing the trajectory timed out after {timeout} s")
                time.sleep(0.05)
                s = scale() if scale is not None else s0
                if s <= 0 and not stopped:   # CRITICAL: the lidar monitor stops too, but a slower goal sent just then would run on
                    stopped = self.stop() or True
                rest = slower(pts, time.monotonic() - sent, s / s0) if 0 < s < s0 - 1e-3 else None
                if rest:   # ponytail: the old goals are preempted by the controller, not cancelled here
                    old, handles, pts, s0, sent = handles, self._send(names, rest), rest, s, time.monotonic()
                    futs, end = [gh.get_result_async() for gh in handles], sent + rest[-1][0] + 15
                    for gh in old:
                        self._goal_handles.remove(gh)
            res = [f.result() for f in futs]
        finally:
            for gh in handles:
                if gh in self._goal_handles:
                    self._goal_handles.remove(gh)
        # a cancelled goal (stop) ends with error code 0, SUCCESSFUL: only its status says it did not finish
        codes = [r.result.error_code or (0 if r.status == GoalStatus.STATUS_SUCCEEDED else "CANCELLED (stopped)") for r in res]
        return next((c for c in codes if c != 0), 0)

    def _send(self, names, points):
        """Each arm's part of a timed path to its own controller; the accepted goal handles."""
        handles = []
        for a in self.arms.values():
            idx = [names.index(j) for j in a.joints if j in names]
            if not idx:
                continue
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [names[i] for i in idx]
            goal.trajectory.points = [JointTrajectoryPoint(positions=[float(q[i]) for i in idx], velocities=[float(v[i]) for i in idx],
                                                           time_from_start=_dur(t)) for t, q, v in points]
            if not a.arm_ac.wait_for_server(timeout_sec=2):
                raise RosError(f"{a.name}: the arm controller is not available")
            gh = self._wait(a.arm_ac.send_goal_async(goal), 5, "sending the trajectory")
            if not gh.accepted:
                raise RosError(f"{a.name}: the arm controller rejected the trajectory")
            handles.append(gh)
            self._goal_handles.append(gh)
        return handles

    def stop(self):
        """Every arm, whichever was moving."""
        for a in self.arms.values():
            a.halt()
        n = 0
        for gh in list(self._goal_handles):
            gh.cancel_goal_async()
            n += 1
        return n

    def shutdown(self):
        self.executor.shutdown()
        self.node.destroy_node()
