"""Thin synchronous wrappers around the MoveIt 2 move_group services and actions.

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

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AllowedCollisionEntry, Constraints, JointConstraint, MotionPlanRequest, OrientationConstraint,
                             PlanningScene, PositionConstraint, PlanningSceneComponents, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetPlanningScene,
                             GetPositionIK, GetStateValidity)
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class RosError(Exception):
    pass


class ArmLink:
    """What one arm has of its own on the ROS side: its two controllers, its gripper joint, how old its servo readings are.
    Made by MoveItClient.arm(). One arm alone uses the default names; in the cell each arm's carry its prefix."""

    def __init__(self, ros, name, controllers, gripper_joint, action_client):
        self.ros, self.name, self.gripper_joint = ros, name, gripper_joint
        self.gripper_ac = action_client(ros.node, FollowJointTrajectory, f"/{controllers[1]}/follow_joint_trajectory", callback_group=ros._cb)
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


class MoveItClient:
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
        self.srv = {
            "plan": n.create_client(GetMotionPlan, "/plan_kinematic_path", callback_group=cb),
            "ik": n.create_client(GetPositionIK, "/compute_ik", callback_group=cb),
            "validity": n.create_client(GetStateValidity, "/check_state_validity", callback_group=cb),
            "apply_scene": n.create_client(ApplyPlanningScene, "/apply_planning_scene", callback_group=cb),
            "get_scene": n.create_client(GetPlanningScene, "/get_planning_scene", callback_group=cb),
        }
        self.execute_ac = ActionClient(n, ExecuteTrajectory, "/execute_trajectory", callback_group=cb)
        self._goal_handles = []
        n.create_subscription(String, "/station_bridge/status", self._on_bridge, 1, callback_group=cb)
        self._stop_event = n.create_publisher(String, "/trajectory_execution_event", 10)   # MoveIt's own "stop"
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
        for name, c in self.srv.items():
            if not c.wait_for_service(timeout_sec=max(1.0, timeout - (time.time() - t0))):
                raise RosError(f"MoveIt service for '{name}' is not up. Is move_group running?")
        if not self.execute_ac.wait_for_server(timeout_sec=10):
            raise RosError("/execute_trajectory action is not up")
        while (self._js is None or self.urdf is None or self.srdf is None) and time.time() - t0 < timeout:
            time.sleep(0.1)
        if self._js is None:
            raise RosError("no /joint_states yet. Are the controllers running?")
        if self.urdf is None or self.srdf is None:
            raise RosError("robot_description(_semantic) not published")

    def _call(self, name, req, timeout=15.0):
        fut = self.srv[name].call_async(req)
        return self._wait(fut, timeout, name)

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

    # ------------------------------------------------------------------ planning
    def ik(self, group, link, pose_stamped, seed: JointState, avoid_collisions=True, timeout=0.2):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.pose_stamped, r.avoid_collisions = group, link, pose_stamped, avoid_collisions
        r.robot_state = RobotState(joint_state=seed, is_diff=True)   # a diff: on top of the current state, so what the gripper holds is checked too
        r.timeout = Duration(sec=int(timeout), nanosec=int((timeout % 1) * 1e9))
        res = self._call("ik", req)
        return res.error_code.val, res.solution.joint_state

    def plan_joints(self, group, joint_goal: dict, speed, pipeline="ompl", planner="RRTConnectkConfigDefault", time_s=3.0):
        req = GetMotionPlan.Request()
        m: MotionPlanRequest = req.motion_plan_request
        m.group_name, m.pipeline_id, m.planner_id = group, pipeline, planner
        m.num_planning_attempts, m.allowed_planning_time = 3, time_s
        m.max_velocity_scaling_factor = m.max_acceleration_scaling_factor = float(speed)
        m.start_state.is_diff = True
        c = Constraints()
        for j, v in joint_goal.items():
            c.joint_constraints.append(JointConstraint(joint_name=j, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
        m.goal_constraints.append(c)
        res = self._call("plan", req, timeout=time_s + 10)
        r = res.motion_plan_response
        return r.error_code.val, r.trajectory

    def plan_line(self, group, link, pose_stamped, speed):
        """A straight tool line to a pose, by Pilz's LIN planner."""
        req = GetMotionPlan.Request()
        m: MotionPlanRequest = req.motion_plan_request
        m.group_name, m.pipeline_id, m.planner_id = group, "pilz_industrial_motion_planner", "LIN"
        m.num_planning_attempts, m.allowed_planning_time = 1, 3.0
        m.max_velocity_scaling_factor = m.max_acceleration_scaling_factor = float(speed)
        m.start_state.is_diff = True
        pc = PositionConstraint(header=pose_stamped.header, link_name=link, weight=1.0)
        pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]
        pc.constraint_region.primitive_poses = [pose_stamped.pose]
        oc = OrientationConstraint(header=pose_stamped.header, link_name=link, orientation=pose_stamped.pose.orientation,
                                   absolute_x_axis_tolerance=0.01, absolute_y_axis_tolerance=0.01, absolute_z_axis_tolerance=0.01, weight=1.0)
        m.goal_constraints.append(Constraints(position_constraints=[pc], orientation_constraints=[oc]))
        r = self._call("plan", req, timeout=13).motion_plan_response
        return r.error_code.val, r.trajectory

    def state_valid(self, group, js: JointState):
        req = GetStateValidity.Request()
        req.group_name = group
        req.robot_state = RobotState(joint_state=js, is_diff=True)   # not a diff, MoveIt drops the attached object before it checks
        res = self._call("validity", req)
        return res.valid, [(c.contact_body_1, c.contact_body_2) for c in res.contacts]

    # ------------------------------------------------------------------ scene
    def apply_scene(self, scene: PlanningScene):
        scene.is_diff = True
        res = self._call("apply_scene", ApplyPlanningScene.Request(scene=scene))
        if not res.success:
            raise RosError("MoveIt refused the planning scene update")

    def clear_scene(self):
        """Take everything out of MoveIt's scene: what is attached to any link, then every world object. For a server that
        starts: its scene model is empty, and MoveIt's copy must be too."""
        from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningSceneWorld
        ps = PlanningScene()
        ps.robot_state.is_diff = True
        ps.robot_state.attached_collision_objects = [AttachedCollisionObject(object=CollisionObject(operation=CollisionObject.REMOVE))]   # no id, no link: all
        self.apply_scene(ps)
        self.apply_scene(PlanningScene(world=PlanningSceneWorld(collision_objects=[CollisionObject(operation=CollisionObject.REMOVE)])))

    def get_scene(self, components):
        res = self._call("get_scene", GetPlanningScene.Request(components=PlanningSceneComponents(components=components)))
        return res.scene

    def set_allowed(self, name, links, allowed: bool, add=False):
        """Allow (or forbid again) contact between one world object and some robot links.

        The object you grasp is itself an obstacle to MoveIt; this is how you let the jaws touch it.
        `add`: `links` may also name things MoveIt's matrix does not have yet (another object, the table)."""
        scene = self.get_scene(PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
        acm = scene.allowed_collision_matrix
        names = list(acm.entry_names)
        for new in [name] + (list(links) if add else []):
            if new not in names:
                names.append(new)
                for e in acm.entry_values:
                    e.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(names)))
        i = names.index(name)
        for l in links:
            if l not in names:
                continue
            k = names.index(l)
            acm.entry_values[i].enabled[k] = allowed
            acm.entry_values[k].enabled[i] = allowed
        acm.entry_names = names
        self.apply_scene(PlanningScene(allowed_collision_matrix=acm))

    # ------------------------------------------------------------------ motion
    def execute(self, trajectory, timeout):
        if not self.execute_ac.wait_for_server(timeout_sec=2):
            raise RosError("/execute_trajectory is not available")
        goal = ExecuteTrajectory.Goal(trajectory=trajectory)
        gh = self._wait(self.execute_ac.send_goal_async(goal), 5, "sending the trajectory")
        if not gh.accepted:
            raise RosError("MoveIt rejected the trajectory")
        self._goal_handles.append(gh)
        try:
            res = self._wait(gh.get_result_async(), timeout, "executing the trajectory")
        finally:
            self._goal_handles.remove(gh)
        return res.result.error_code.val

    def stop(self):
        """Every arm, whichever was moving."""
        self._stop_event.publish(String(data="stop"))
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
