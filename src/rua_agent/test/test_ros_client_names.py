"""One ROS client, several arms: each arm has its own controllers, gripper joint and servo-reading age (ros_client.ArmLink)."""
import json
from types import SimpleNamespace

import pytest

from rua_agent.ros_client import ArmLink, MoveItClient


class FakeNode:
    def __init__(self):
        self.published = {}

    def create_publisher(self, kind, topic, depth):
        self.published[topic] = []
        return SimpleNamespace(publish=self.published[topic].append)


class FakeAction:
    made = []

    def __init__(self, node, kind, name, callback_group=None):
        self.name, self.goals = name, []
        FakeAction.made.append(self)

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal):
        self.goals.append(goal)
        return SimpleNamespace(accepted=True, get_result_async=lambda: SimpleNamespace(result=SimpleNamespace(error_code=0)))


def client():
    FakeAction.made.clear()
    return SimpleNamespace(node=FakeNode(), arms={}, _goal_handles=[], _cb=None, _wait=lambda fut, timeout, what: fut,
                           _stop_event=SimpleNamespace(publish=lambda m: None))


def link(c, *a):
    return MoveItClient.arm(c, *a, action_client=FakeAction)


def status(**fresh):
    return SimpleNamespace(data=json.dumps({"arms": {a: {"fresh": f, "age_s": 0.0} for a, f in fresh.items()}}))


def test_gripper_goal_names_the_arms_joint():
    c = client()
    so101 = link(c, "so101", ("so101_arm_controller", "so101_gripper_controller"), "so101_gripper")
    so101.move_gripper(0.7)
    (ac,) = FakeAction.made
    assert ac.name == "/so101_gripper_controller/follow_joint_trajectory"
    assert ac.goals[0].trajectory.joint_names == ["so101_gripper"]
    assert ac.goals[0].trajectory.points[0].positions[0] == pytest.approx(0.7)


def test_one_arm_keeps_todays_names():
    c = client()
    link(c, "elrobot").move_gripper(0.1)
    assert FakeAction.made[0].name == "/gripper_controller/follow_joint_trajectory"
    assert FakeAction.made[0].goals[0].trajectory.joint_names == ["gripper"]
    assert set(c.node.published) == {"/arm_controller/joint_trajectory", "/gripper_controller/joint_trajectory"}


def test_stop_halts_every_arm():
    c = client()
    for a in ("orange", "black", "so101"):
        link(c, a, (f"{a}_arm_controller", f"{a}_gripper_controller"), f"{a}_gripper")
    MoveItClient.stop(c)
    assert len(c.node.published) == 6
    assert all(len(msgs) == 1 and not msgs[0].points for msgs in c.node.published.values())   # an empty trajectory: hold where you are


def test_bridge_freshness_per_arm():
    c = client()
    orange, black = (link(c, a, (f"{a}_arm_controller", f"{a}_gripper_controller"), f"{a}_gripper") for a in ("orange", "black"))
    MoveItClient._on_bridge(c, status(orange=True, black=True))
    orange._fresh_at -= 5.0
    black._fresh_at -= 5.0                               # five seconds pass, and the orange's readings stop
    MoveItClient._on_bridge(c, status(orange=False, black=True))
    assert orange.readings_age() == pytest.approx(5.0, abs=0.1)
    assert black.readings_age() < 0.1


def test_a_single_arm_follows_the_whole_bridge():
    """The single-arm stacks name the bridge's arm after the robot, not after the harness's arm: every entry must be fresh."""
    c = client()
    arm = link(c, "arm")
    MoveItClient._on_bridge(c, status(elrobot=True))
    assert arm.readings_age() < 0.1
    arm._fresh_at -= 3.0
    MoveItClient._on_bridge(c, status(elrobot=False))
    assert arm.readings_age() == pytest.approx(3.0, abs=0.1)


def test_no_bridge_no_age_and_never_fresh_is_old():
    c = client()
    arm = link(c, "arm")
    assert arm.readings_age() is None                    # mock hardware, the practice world
    MoveItClient._on_bridge(c, status(elrobot=False))
    assert arm.readings_age() > 1.0


def test_two_things_may_be_allowed_to_touch():
    """A held object resting on the table: neither name need be in MoveIt's matrix yet."""
    from moveit_msgs.msg import AllowedCollisionEntry, AllowedCollisionMatrix, PlanningScene
    acm = AllowedCollisionMatrix(entry_names=["link_a"], entry_values=[AllowedCollisionEntry(enabled=[False])])
    applied = []
    c = SimpleNamespace(get_scene=lambda comp: PlanningScene(allowed_collision_matrix=acm), apply_scene=applied.append)
    MoveItClient.set_allowed(c, "bolt", ["table"], True, add=True)
    m = applied[0].allowed_collision_matrix
    i, k = m.entry_names.index("bolt"), m.entry_names.index("table")
    assert m.entry_values[i].enabled[k] and m.entry_values[k].enabled[i]
    assert not m.entry_values[i].enabled[m.entry_names.index("link_a")]
    assert all(len(e.enabled) == len(m.entry_names) for e in m.entry_values)
    MoveItClient.set_allowed(c, "bolt", ["nowhere"], True)   # without add, an unknown name is left out, as before
    assert "nowhere" not in applied[1].allowed_collision_matrix.entry_names


def test_validity_and_ik_keep_what_the_gripper_holds():
    """A robot state that is not a diff makes MoveIt drop the attached objects before it checks: the held object was then
    never checked against the scene (5 Dec: a held bolt was driven 15 mm into the table without a refusal)."""
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    sent = {}

    def call(name, req, timeout=15.0):
        sent[name] = req
        return SimpleNamespace(valid=True, contacts=[], error_code=SimpleNamespace(val=1), solution=SimpleNamespace(joint_state=JointState()))
    c = SimpleNamespace(_call=call)
    js = JointState(name=["j"], position=[0.1])
    MoveItClient.state_valid(c, "arm", js)
    MoveItClient.ik(c, "arm", "tool", PoseStamped(), js)
    assert sent["validity"].robot_state.is_diff and sent["ik"].ik_request.robot_state.is_diff


def test_a_new_server_empties_moveits_scene():
    """What an earlier server attached or added is not in the new server's model: left in MoveIt it is an obstacle nobody
    lists (5 Dec: an object attached before a restart blocked every grasp after it)."""
    from moveit_msgs.msg import CollisionObject
    applied = []
    MoveItClient.clear_scene(SimpleNamespace(apply_scene=applied.append))
    detach, wipe = applied                                   # first off the gripper (MoveIt puts it into the world), then the world
    (a,) = detach.robot_state.attached_collision_objects
    assert detach.robot_state.is_diff and a.object.operation == CollisionObject.REMOVE and a.object.id == "" and a.link_name == ""
    (w,) = wipe.world.collision_objects
    assert w.operation == CollisionObject.REMOVE and w.id == ""
