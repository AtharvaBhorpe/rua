"""The cell's three-arm model under MoveIt, on mock hardware. Needs the mock stack on its own ROS domain:

  ROS_DOMAIN_ID=31 pixi run cell-mock
  ROS_DOMAIN_ID=31 RUA_CELL_MOCK=1 python -m pytest src/rua_agent/test/test_cell_mock.py

Skipped unless RUA_CELL_MOCK=1: without it this file would talk to whatever MoveIt is on the domain, perhaps a real arm's."""
import os

import pytest

pytestmark = pytest.mark.skipif(os.environ.get("RUA_CELL_MOCK") != "1", reason="RUA_CELL_MOCK=1 and `pixi run cell-mock` on this ROS domain")

ARM_JOINTS = {"orange": 7, "black": 7, "so101": 5}
SUCCESS = 1


@pytest.fixture(scope="module")
def ros():
    from rua_agent.ros_client import MoveItClient
    c = MoveItClient("cell_mock_test")
    c.wait_ready(timeout=30)
    assert "<robot name=\"cell\"" in c.urdf, "this MoveIt is not the cell's: wrong ROS domain?"
    yield c
    c.shutdown()


def first_joint(arm):
    return f"{arm}_shoulder_pan" if arm == "so101" else f"{arm}_joint_1"


@pytest.mark.parametrize("arm", ARM_JOINTS)
def test_each_arm_group_plans(ros, arm):
    code, traj = ros.plan_joints(arm, {first_joint(arm): 0.4}, speed=0.5)
    assert code == SUCCESS
    names = traj.joint_trajectory.joint_names
    assert len(names) == ARM_JOINTS[arm] and all(n.startswith(arm + "_") for n in names)


def test_combined_group_plans_two_arms(ros):
    code, traj = ros.plan_joints("orange_so101", {"orange_joint_1": 0.4, "so101_shoulder_pan": -0.4}, speed=0.5)
    assert code == SUCCESS
    assert len(traj.joint_trajectory.joint_names) == 12
    last = dict(zip(traj.joint_trajectory.joint_names, traj.joint_trajectory.points[-1].positions))
    assert last["orange_joint_1"] == pytest.approx(0.4, abs=2e-3) and last["so101_shoulder_pan"] == pytest.approx(-0.4, abs=2e-3)


# With the orange at its mock rest pose, this puts the black's wrist camera into the orange's forearm (found by search, 5 Dec 2026).
BLACK_INTO_ORANGE = {"black_joint_1": 1.37, "black_joint_2": 1.39, "black_joint_3": -0.81, "black_joint_4": -0.74,
                     "black_joint_5": 0.0, "black_joint_6": 0.0, "black_joint_7": 0.0}   # all seven: a free wrist joint lets the planner turn the camera away


def test_mock_arm_is_an_obstacle(ros):
    """An arm on mock hardware is not driven, but it is in the scene: a state inside it is a collision between the two arms."""
    from sensor_msgs.msg import JointState
    q, _ = ros.joint_positions()
    q = {**q, **BLACK_INTO_ORANGE}
    ok, contacts = ros.state_valid("cell", JointState(name=list(q), position=[float(v) for v in q.values()]))
    assert not ok
    assert any({a.split("_")[0], b.split("_")[0]} == {"orange", "black"} for a, b in contacts), contacts


def test_goal_inside_another_arm_is_refused(ros):
    code, _ = ros.plan_joints("black", BLACK_INTO_ORANGE, speed=0.5, time_s=2.0)
    assert code != SUCCESS
    code, _ = ros.plan_joints("black", {**BLACK_INTO_ORANGE, "black_joint_1": -1.37}, speed=0.5)   # the same pose turned away from the orange
    assert code == SUCCESS


# ---------------------------------------------------------------- the harness as a cell: also `rua serve --cell --world none` on RUA_SERVER_PORT
@pytest.fixture(scope="module")
def cell():
    from rua_agent import rpc, sdk
    try:
        r = rpc.Remote(retries=1)
        return sdk.Cell(r, list(r.call("describe")))
    except Exception as e:
        pytest.skip(f"no cell server (rua serve --cell): {e}")


def turn(arm, deg, speed=0.5):
    """Plan the arm's first joint to `deg` and run it."""
    j = first_joint(arm.observe()["named_poses"] and arm._arm)
    return arm.execute(arm.plan_joints({j: deg}, speed)["id"])


def test_one_cell_object_drives_each_arm(cell):
    turn(cell.orange, 0)
    before = {a: getattr(cell, a).observe()["q"] for a in ARM_JOINTS}
    turn(cell.orange, 20)
    after = {a: getattr(cell, a).observe()["q"] for a in ARM_JOINTS}
    assert after["orange"]["orange_joint_1"] == pytest.approx(20, abs=0.5)
    assert after["black"] == before["black"] and after["so101"] == before["so101"]     # only the arm that was asked moved
    base = cell.describe()["so101"]["base"]["pos"]
    tcp = cell.so101.observe()["tcp"]["pos"]                                           # positions are in the cell frame:
    assert abs(tcp[0] - base[0]) < 0.45 and 0 < base[1] - tcp[1] < 0.45                # its tool is in front of its base, which faces -y
    turn(cell.orange, 0)


def test_a_plan_is_refused_once_another_arm_has_moved(cell):
    plan = cell.orange.plan_joints({"orange_joint_1": 15}, 0.5)
    turn(cell.so101, 10)      # (not the black: its mock rest pose is outside its own narrowed box, so it cannot move in the mock cell)
    with pytest.raises(Exception, match="so101.*moved"):
        cell.orange.execute(plan["id"])
    turn(cell.so101, 0)
    assert cell.orange.observe()["q"]["orange_joint_1"] == pytest.approx(0, abs=0.5)


def test_stop_stops_every_arm(cell):
    import threading
    import time
    from rua_agent import rpc
    plan = cell.orange.plan_joints({"orange_joint_1": -80}, 0.05)  # slow: about ten seconds
    assert plan["ok"] and plan["duration"] > 5
    result = {}

    def run():
        try:
            result["r"] = cell.orange.execute(plan["id"])
        except Exception as e:
            result["e"] = str(e)
    t = threading.Thread(target=run)
    t.start()
    time.sleep(1.5)
    rpc.Remote(retries=1).call("stop")                             # another connection, as the operator's `rua stop`
    t.join(15)
    assert "execution ended" in result.get("e", ""), result        # the motion was cut short, not refused before it began
    assert 1 < abs(cell.orange.observe()["q"]["orange_joint_1"]) < 60   # it had started, and it did not arrive
    turn(cell.orange, 0)
