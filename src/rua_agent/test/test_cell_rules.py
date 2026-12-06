"""The cell's rules between arms and its calls that span arms (cell.py), and how calls reach an arm. No ROS."""
import math
import threading
from types import SimpleNamespace

import numpy as np
import pytest

from rua_agent import cell as C
from rua_agent import rpc, sdk
from rua_agent.arm import Arm, ToyArm
from rua_agent.harness import Harness
from rua_agent.rpc import HarnessError


def base(yaw_deg, xyz):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = xyz
    return T


def toy(name, T_wb, ros=None):
    """A harness stand-in around a four-joint toy arm standing at T_wb in the cell."""
    a = Arm(ToyArm(base=T_wb))
    joints = [f"{name}_{j}" for j in a.joints]
    a.joints, a.limits = joints, {f"{name}_{j}": v for j, v in a.limits.items()}
    a.kin.joints = joints
    h = SimpleNamespace(name=name, arm=a, T_wb=T_wb, T_bw=np.linalg.inv(T_wb), in_cell=True, ros=ros or SimpleNamespace(),
                        cfg={"workspace": {"x": [0.05, 0.30], "y": [-0.2, 0.2], "z": [0.0, 0.3]}, "table_z": 0.0},
                        q={j: v for j, v in zip(joints, (0.0, 0.6, -1.2, 0.0))})
    h.q_now = lambda: {k: v for p in h.peers for k, v in p.q.items()}
    h.planner = SimpleNamespace(moving=None)
    h.planner.reserve = lambda path=None: setattr(h.planner, "moving", path)
    for m in ("_tool_quat", "_motion", "reaches"):
        setattr(h, m, lambda *a, _m=m, **k: getattr(Harness, _m)(h, *a, **k))
    return h


def pair(gap=0.5):
    ros = SimpleNamespace()
    a, b = toy("left", base(0, (-gap / 2, 0, 0)), ros), toy("right", base(180, (gap / 2, 0, 0)), ros)
    a.peers = b.peers = [a, b]
    return a, b


# ---------------------------------------------------------------- rules between arms
def test_arms_move_at_once_and_reserve_their_paths():
    a, b = pair()
    path = [{"left_shoulder": 0.0}, {"left_shoulder": 0.5}]
    with a._motion(path):
        assert a.planner.moving == path                   # the others plan around all of it
        with b._motion():                                 # another arm moves meanwhile
            assert a.ros.moving == {"left", "right"}
        with pytest.raises(HarnessError, match="left is moving already"):
            with a._motion():                             # the same arm twice at once: refused
                pass
    assert a.planner.moving is None and not a.ros.moving  # it stands again: its path is free


def test_unlocked_gives_the_server_lock_back_only_when_held():
    with rpc.unlocked():                                  # not held (a test, a nested motion): nothing to give back
        pass
    with rpc.LOCK:
        with rpc.unlocked():
            got = []
            t = threading.Thread(target=lambda: got.append(rpc.LOCK.acquire(timeout=1) and rpc.LOCK.release() is None))
            t.start()
            t.join()
            assert got == [True]                          # another thread computes while this one waits on its motion


# ---------------------------------------------------------------- calls that span arms
def cell_of(a, b):
    cell = SimpleNamespace(arms={"left": a, "right": b}, _maps={})
    cell.reach_map = lambda arm, **k: C.Cell.reach_map(cell, arm, **k)
    cell._point = lambda ref: C.Cell._point(cell, ref)
    cell.who_reaches = lambda p: C.Cell.who_reaches(cell, p)
    return cell


def test_who_reaches_a_point():
    cell = cell_of(*pair())
    assert C.Cell.who_reaches(cell, [-0.058, 0.161, 0.0]) == ["left"]  # 25 cm from the left arm (all the toy arm reaches at table height), 35 cm from the right
    assert C.Cell.who_reaches(cell, [0.0, 0.0, 0.0]) == ["left", "right"]
    assert C.Cell.who_reaches(cell, [0.0, 0.6, 0.0]) == []


def test_handover_point_reachable_by_both():
    a, b = pair()
    cell = cell_of(a, b)
    spot = C.Cell.handover(cell, "left", "right")
    assert abs(spot["pos"][0]) < 0.03 and spot["pos"][2] == 0.0         # on the line where two toy arms 0.5 m apart overlap, on the table
    assert a.reaches(spot["pos"]) and b.reaches(spot["pos"])
    cell = cell_of(*pair(gap=0.9))
    with pytest.raises(HarnessError, match="do not overlap"):
        C.Cell.handover(cell, "left", "right")


# ---------------------------------------------------------------- how a call reaches an arm
def test_a_call_names_its_arm():
    orange = SimpleNamespace(observe=lambda: "orange's")
    cell = SimpleNamespace(arms={"orange": orange}, objects=lambda: "everyone's")
    assert rpc.resolve(cell, "orange.observe")[0]() == "orange's"
    assert rpc.resolve(cell, "objects")[0]() == "everyone's"
    for bad in ("purple.observe", "orange.no_such_call", "observe", "orange._perceive"):   # in the cell an arm call must name its arm
        with pytest.raises(HarnessError):
            rpc.resolve(cell, bad)
    one = SimpleNamespace(observe=lambda: "the arm's")         # one arm alone: as before
    assert rpc.resolve(one, "observe")[0]() == "the arm's"
    with pytest.raises(HarnessError):
        rpc.resolve(one, "orange.observe")


def test_the_kernels_cell_object_sends_each_call_to_its_arm():
    sent = []
    remote = SimpleNamespace(call=lambda name, *a, **k: sent.append((name, a, k)) or {"tcp": {"pos": [0, 0, 0]}})
    cell = sdk.Cell(remote, ["orange", "black"])
    cell.orange.observe()
    cell.black.plan_pose([0.1, 0.2, 0.3], speed=0.2)
    cell.who_reaches("obj1")
    assert sent == [("orange.observe", (), {}), ("black.plan_pose", ([0.1, 0.2, 0.3],), {"speed": 0.2}), ("who_reaches", ("obj1",), {})]
    assert cell.orange.tcp().tolist() == [0, 0, 0]              # the skills in plain Python work per arm
    with pytest.raises(AttributeError):
        cell.orange._perceive


# ---------------------------------------------------------------- several arms in one plan
def test_together_takes_two_or_more_arms_of_the_cell():
    cell = SimpleNamespace(arms=dict.fromkeys(("orange", "black", "so101")))
    for bad in ({"orange": "home"}, {"orange": "home", "purple": "home"}):
        with pytest.raises(HarnessError, match="two or more"):
            C.Cell.plan_together(cell, bad)


def test_a_goal_is_a_named_pose_joint_angles_or_a_tool_pose():
    a, _ = pair()
    a.cfg["named_poses"] = {"up": [0.0, 0.1, -0.2, 0.0]}
    a.solve_ik = lambda pos, pitch_deg=90.0, yaw_deg=None, quat=None: {j: 0.5 for j in a.arm.joints} if pos[0] < 0 else (_ for _ in ()).throw(HarnessError("no collision-free IK"))
    cell = SimpleNamespace(arms={"left": a})
    assert C.Cell._joint_goal(cell, "left", "up") == dict(zip(a.arm.joints, [0.0, 0.1, -0.2, 0.0]))
    q = C.Cell._joint_goal(cell, "left", {"q": {"left_yaw": 90}})
    assert q["left_yaw"] == pytest.approx(math.pi / 2) and q["left_shoulder"] == a.q["left_shoulder"]   # joints not named stay
    assert C.Cell._joint_goal(cell, "left", {"pos": [-0.1, 0, 0.05], "pitch_deg": 60}) == {j: 0.5 for j in a.arm.joints}


def test_together_refused_when_one_goal_unreachable():
    a, _ = pair()
    a.cfg["named_poses"] = {}
    a.solve_ik = lambda *args, **k: (_ for _ in ()).throw(HarnessError("no collision-free IK for pos=[0.9, 0, 0]"))
    cell = SimpleNamespace(arms={"left": a})
    for goal, word in (({"pos": [0.9, 0, 0]}, "no collision-free IK"), ("nowhere", "known poses"), ({"q": {"left_yaw": 400}}, "limits"), ({"q": {"right_yaw": 1}}, "left_yaw"), (42, "goal")):
        with pytest.raises(HarnessError, match="left") as e:
            C.Cell._joint_goal(cell, "left", goal)
        assert word in str(e.value)


# ---------------------------------------------------------------- reach maps: where each arm's tool gets to on the table
def test_reach_map_and_the_transfer_spot_deepest_in_both():
    a, b = pair(gap=0.5)
    cell = SimpleNamespace(arms={"left": a, "right": b}, _maps={})
    cell.reach_map = lambda arm, **k: C.Cell.reach_map(cell, arm, **k)
    m = np.array(cell.reach_map("left", step=0.02))
    assert len(m) > 20
    d = np.hypot(m[:, 0] + 0.25, m[:, 1])                       # from the left arm's base
    assert d.max() < 0.30 and d.min() > 0.03                    # a ring around it, as far as the toy arm reaches at that height
    assert cell.reach_map("left", step=0.02) is cell._maps["left", 0.02, 0.03]   # cached
    spot = C.Cell.handover(cell, "left", "right")
    assert a.reaches(spot["pos"]) and b.reaches(spot["pos"])
    assert abs(spot["pos"][0]) < 0.03                                   # in the overlap: a line midway between two toy arms 0.5 m apart
    assert spot["margin_m"] > 0.0
    far = pair(gap=0.9)
    cell = SimpleNamespace(arms={"left": far[0], "right": far[1]}, _maps={})
    cell.reach_map = lambda arm, **k: C.Cell.reach_map(cell, arm, **k)
    with pytest.raises(HarnessError, match="do not overlap"):
        C.Cell.handover(cell, "left", "right")
