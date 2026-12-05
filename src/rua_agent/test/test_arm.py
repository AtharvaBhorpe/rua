"""The arm model through its interface, on the toy arm (no ROS, no MoveIt): the joint offsets are in every pose it
gives and taken out of every reach, and what the harness builds on it (plan checks, grasp reach, calibration views)
therefore works in true poses."""

import itertools
from types import SimpleNamespace

import numpy as np

from rua_agent import geometry as G
from rua_agent.arm import Arm, ToyArm

OFF = np.radians([0.0, 1.5, -2.0, 1.0])
Q = dict(zip(ToyArm.joints, [0.3, -0.6, 0.9, 0.4]))
NEAR = {j: v + 0.2 for j, v in Q.items()}


def calibrated():
    arm = Arm(ToyArm())
    arm.offsets = OFF
    return arm


def quat(T):
    return G.quat_from_matrix(T[:3, :3])


def test_a_pose_includes_the_joint_offsets():
    arm, toy = calibrated(), ToyArm()
    T = arm.pose(Q)
    assert np.allclose(T, toy.fk({j: Q[j] + o for j, o in zip(toy.joints, OFF)}))
    assert np.linalg.norm(T[:3, 3] - toy.fk(Q)[:3, 3]) > 0.003                    # and they matter: millimetres at the tool
    assert np.allclose(arm.pose(Q, np.zeros(4)), toy.fk(Q))                       # calibration asks with the offsets it is trying
    assert np.allclose(arm.pose(list(Q.values())), T)                             # angles in arm order, as solve.py gives them
    assert np.allclose(arm.pose(Q, links=["fore", "tool"])["tool"], T)
    assert arm.true(Q)["elbow"] == Q["elbow"] + OFF[2]


def test_reaching_a_pose_gives_encoder_angles_that_truly_land_there():
    arm = calibrated()
    T = arm.pose(Q)
    q = arm.reach(T[:3, 3], quat(T), NEAR)
    assert np.allclose(arm.pose(q), T, atol=1e-6)
    blind = Arm(ToyArm()).reach(T[:3, 3], quat(T), NEAR)                           # the same request without the offsets...
    assert np.linalg.norm(arm.pose(blind)[:3, 3] - T[:3, 3]) > 0.003              # ...really lands millimetres away


def test_with_zero_offsets_the_arm_model_answers_as_its_adapter():
    arm, toy = Arm(ToyArm()), ToyArm()
    T = toy.fk(Q)
    assert np.array_equal(arm.pose(Q), T) and arm.true(Q) == Q
    assert arm.reach(T[:3, 3], quat(T), NEAR) == toy.ik(T[:3, 3], quat(T), NEAR)


def test_reach_refuses_what_it_cannot_do():
    arm = calibrated()
    T = arm.pose(Q)
    assert arm.reach([0.5, 0.0, 0.5], quat(T), NEAR) is None                       # further than the arm is long
    assert arm.reach(T[:3, 3], quat(T), NEAR, max_jump=0.05) is None               # a joint would jump: no good along a line
    arm.offsets = np.array([0.0, 0.0, 0.0, -0.1])
    at_stop = {**Q, "roll": 3.2}                                                   # true roll 3.1, inside the limit; the encoder would read 3.2, past it
    T = arm.pose(at_stop)
    assert arm.reach(T[:3, 3], quat(T), {**Q, "roll": 3.0}) is None


def test_a_plan_is_checked_and_reported_in_true_poses():
    from rua_agent.harness import Harness
    arm, toy = calibrated(), ToyArm()
    q2 = {j: v + 0.1 for j, v in Q.items()}
    raw, true = np.array([toy.fk(q)[:3, 3] for q in (Q, q2)]), np.array([arm.pose(q)[:3, 3] for q in (Q, q2)])

    def plan(pts):  # a workspace box drawn 1 mm around `pts`
        ws = {k: [pts[:, i].min() - 0.001, pts[:, i].max() + 0.001] for i, k in enumerate("xyz")}
        h = SimpleNamespace(arm=arm, cfg={"workspace": ws, "max_tcp_speed": 0.25}, plans={}, _ids=itertools.count(1), scene_version=0, q_now=lambda: Q, T_bw=np.eye(4), _others=lambda: {})
        return Harness._register(h, Harness._time_path(h, np.array([list(Q.values()), list(q2.values())]), 0.3), "test")

    p = plan(true)
    assert p["ok"] and np.allclose(p["start_tcp"], true[0], atol=6e-4) and np.allclose(p["end_tcp"], true[1], atol=6e-4)
    p = plan(raw)                                                                  # where the encoders alone would put the tool
    assert not p["ok"] and p["issues"][0]["kind"] == "workspace"


def test_a_grasp_pose_is_checked_for_reach_through_the_arm_model():
    from rua_agent.assist import AssistMixin
    arm = calibrated()
    h, T = SimpleNamespace(arm=arm, cfg={}), arm.pose(Q)
    q, why = AssistMixin._reach(h, T, NEAR)
    assert why == "" and np.allclose(arm.pose(q), T, atol=1e-6)
    far = T.copy()
    far[:3, 3] = [0.5, 0.0, 0.5]
    assert AssistMixin._reach(h, far, NEAR) == (None, "out of reach")


def test_calibration_views_are_chosen_by_where_the_tool_truly_is():
    from rua_agent.calibration import CalibMixin
    arm = calibrated()
    h = SimpleNamespace(arm=arm, cfg={"workspace": {"x": [-0.05, 0.40], "y": [-0.35, 0.35], "z": [0.0, 0.40]}, "table_z": 0.0})
    views = list(CalibMixin._candidates(h, np.random.default_rng(0), 2000))
    assert len(views) > 20 and all(0.08 < arm.pose(q)[2, 3] < 0.32 and 0.10 < np.hypot(*arm.pose(q)[:2, 3]) < 0.36 for q in views)
