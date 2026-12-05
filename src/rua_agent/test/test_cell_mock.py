"""The cell's three-arm model under MoveIt, on mock hardware. Needs the mock stack on its own ROS domain:

  ROS_DOMAIN_ID=31 pixi run cell-mock
  ROS_DOMAIN_ID=31 RUA_CELL_MOCK=1 python -m pytest src/rua_agent/test/test_cell_mock.py

Skipped unless RUA_CELL_MOCK=1: without it this file would talk to whatever MoveIt is on the domain, perhaps a real arm's."""
import os

import numpy as np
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


def turn(arm, deg, speed=0.3):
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
    plan = cell.orange.plan_joints({"orange_joint_1": 15}, 0.3)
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


def test_two_arms_move_at_once(cell):
    """One plan, two arms, both moving in the same seconds. (The orange and the SO-101: the black cannot move in the mock cell.)"""
    import threading
    import time
    goal = {"orange": {"pos": [-0.20, -0.15, 0.10]}, "so101": {"q": {"so101_shoulder_pan": 25}}}
    plan = cell.plan_together(goal, speed=0.3)
    assert plan["ok"] and plan["arms"] == ["orange", "so101"] and plan["duration"] > 1.0
    seen = []
    t = threading.Thread(target=lambda: seen.append(cell.execute(plan["id"])))
    q0 = (cell.orange.observe()["q"]["orange_joint_2"], cell.so101.observe()["q"]["so101_shoulder_pan"])
    t.start()
    time.sleep(plan["duration"] / 2)
    from rua_agent import rpc
    mid = rpc.Remote(retries=1)                                   # observe never waits for the motion
    qm = (mid.call("orange.observe")["q"], mid.call("so101.observe")["q"])
    t.join(30)
    assert seen and seen[0]["done"]
    assert np.linalg.norm(np.array(seen[0]["tcp"]["orange"]) - [-0.20, -0.15, 0.10]) < 0.005
    assert cell.so101.observe()["q"]["so101_shoulder_pan"] == pytest.approx(25, abs=0.5)
    assert abs(qm[1]["so101_shoulder_pan"] - q0[1]) > 2 and abs(qm[1]["so101_shoulder_pan"] - 25) > 2   # half way, the SO-101 was under way
    assert any(abs(qm[0][j] - cell.orange.observe()["q"][j]) > 2 for j in qm[0])                        # and so was the orange
    with pytest.raises(Exception, match="orange"):               # a goal for one arm is refused by name
        cell.plan_together({"orange": {"pos": [0.9, 0.0, 0.1]}, "so101": "home"})
    back = cell.plan_together({"orange": {"q": {j: 0 for j in cell.orange.observe()["q"]}}, "so101": {"q": {"so101_shoulder_pan": 0}}}, speed=0.3)
    cell.execute(back["id"])


# ---------------------------------------------------------------- varied tasks: from the side, and resting on the table
def test_side_grasps_approach_level(cell):
    o = cell.orange
    o.define_object(obb={"center": [-0.20, -0.12], "size": [0.03, 0.03, 0.08], "yaw_deg": 0}, label="bolt", id="bolt")
    try:
        side, above = o.grasps("bolt", side=True)["best"], o.grasps("bolt")["best"]
        assert side is not None and side["pitch"] <= 35 and above["pitch"] >= 45
        from rua_agent import geometry as G
        approach = G.matrix_from_quat(side["quat"])[:, 2]
        assert abs(approach[2]) < 0.6                              # nearer level than vertical: the top of the bolt stays free
        assert approach[:2] @ (np.array(side["pos"][:2]) - cell.describe()["orange"]["base"]["pos"][:2]) > 0   # and from this arm's own side
    finally:
        o.forget_object("bolt")


def test_a_held_object_may_rest_on_the_table_when_allowed(cell):
    o = cell.orange
    o.define_object(obb={"center": [-0.20, -0.12], "size": [0.03, 0.03, 0.08], "yaw_deg": 0}, label="bolt", id="bolt")
    g = o.grasps("bolt", side=True)["best"]
    o.execute(o.plan_pose(g["hover"], quat=g["quat"], speed=0.3))
    o.gripper(g["open"])
    o.allow_touch("bolt", True)
    o.execute(o.plan_line(g["pos"], quat=g["quat"], speed=0.3))
    o.attach("bolt")
    try:
        down = [g["pos"][0], g["pos"][1], g["pos"][2] - 0.015]     # 15 mm down: the bolt's foot goes into the table
        with pytest.raises(Exception, match="collides|in the way"):   # refused when planned (the reach check) or when run (the path check)
            o.execute(o.plan_line(down, quat=g["quat"], speed=0.3))
        o.allow_contact("bolt", "table")
        assert o.execute(o.plan_line(down, quat=g["quat"], speed=0.3))["done"]
        o.allow_contact("bolt", "table", False)
    finally:
        o.detach()
        o.forget_object("bolt")
        o.gripper("open")
        back = o.plan_joints({j: 0 for j in o.observe()["q"]}, 0.3)
        o.execute(back["id"])
