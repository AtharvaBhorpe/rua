"""The cuRobo planner (planner.py) on the ElRobot model: IK, plans around obstacles, and what MoveIt's allowed-collision
matrix used to do (the base on the table, the jaws on the object they grasp, a held object and what it may rest on).
Needs a CUDA GPU and cuRobo; skipped without them. One planner for the module (about 30 s to build and warm up)."""
from pathlib import Path

import numpy as np
import pytest
import yaml

torch = pytest.importorskip("torch")
pytest.importorskip("curobo")
if not torch.cuda.is_available():
    pytest.skip("no CUDA GPU", allow_module_level=True)

from rua_agent import geometry as G
from rua_agent.perception import geom

CFG = yaml.safe_load((Path(__file__).parents[1] / "config" / "elrobot.yaml").read_text())
HOME = dict.fromkeys(["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7"], 0.0)
REACH = dict(HOME, joint_2=0.6, joint_3=-0.9, joint_4=0.5)   # leaning forward, tool low


@pytest.fixture(scope="module")
def P():
    from rua_agent.planner import Planner
    p = Planner("elrobot", CFG["tcp_link"], CFG["touch_links"], CFG["table_links"], CFG["table_z"])
    yield p
    p.clear()


@pytest.fixture(autouse=True)
def empty(P):
    P.clear()


def box_at(c, size=0.05):
    return geom.make_T(np.eye(3), c), [size] * 3


def test_the_base_stands_on_the_table(P):
    assert P.table_top <= CFG["table_z"] and P.valid(HOME)[0]


def test_ik_comes_back_through_fk(P):
    T = P.fk(REACH)
    q = P.ik(T[:3, 3], G.quat_from_matrix(T[:3, :3]), HOME)
    assert q is not None and np.linalg.norm(P.fk(q)[:3, 3] - T[:3, 3]) < 0.002


def test_a_plan_goes_around_a_box(P):
    qa, qb = dict(REACH, joint_1=-1.0), dict(REACH, joint_1=1.0)
    T, size = box_at(P.fk(dict(REACH))[:3, 3])
    P.set_objects(changed=[("box", "box", size, T)])
    swing = [{j: qa[j] + a * (qb[j] - qa[j]) for j in qa} for a in np.linspace(0, 1, 41)]
    assert P.valid(qa)[0] and P.valid(qb)[0] and not all(P.valid(q)[0] for q in swing)
    path, why = P.plan(qa, qb, P.joints)
    assert path is not None, why
    assert all(P.valid(dict(zip(P.joints, x)))[0] for x in path)
    assert np.allclose(path[0], [qa[j] for j in P.joints], atol=1e-3) and np.allclose(path[-1], [qb[j] for j in P.joints], atol=1e-2)


def test_the_jaws_may_touch_what_they_grasp(P):
    T, size = box_at(P.fk(REACH)[:3, 3], 0.03)   # a box right in the jaws
    P.set_objects(changed=[("cube", "box", size, T)])
    assert not P.valid(REACH)[0]
    P.enable("cube", False)                       # allow_touch
    assert P.valid(REACH)[0]
    P.enable("cube", True)
    assert not P.valid(REACH)[0]


def test_a_held_object_is_checked_and_may_rest_where_allowed(P):
    """5 Dec: a held bolt went 15 mm into the table without a refusal (MoveIt dropped the attached object before checking)."""
    tcp = P.fk(REACH)
    T, size = box_at(tcp[:3, 3], 0.04)
    P.set_objects(changed=[("bolt", "box", size, T)])
    P.attach("bolt", np.linalg.inv(tcp) @ T, REACH)
    assert P.valid(REACH)[0]                      # its own world copy is gone, the gripper may touch it
    low = REACH
    for d in np.linspace(0, 0.5, 26):             # lower the tool until the held box reaches the table
        low = dict(REACH, joint_2=0.6 + d)
        if P.fk(low)[2, 3] - 0.02 < P.table_top - 0.01:   # 1 cm into the table (the held spheres are 1 mm inside the box)
            break
    assert not P.valid(low)[0]
    P.allow_pair("bolt", "table")
    assert P.valid(low)[0] or P.fk(low)[2, 3] < P.table_top   # the box may rest on the table (the gripper itself may not go in)
    P.detach()
    assert "bolt" in P.objects and not P.held


def test_float64_fk_agrees_with_curobos(P):
    """Chain (CPU, float64: calibration differentiates it by 1e-8 steps) against cuRobo's own FK (GPU, float32)."""
    rng = np.random.default_rng(0)
    for _ in range(10):
        q = {j: rng.uniform(*P.limits[j]) for j in P.joints}
        s = P.kin.compute_kinematics(P._js(q, P.kin.joint_names))
        for link in (P.tcp, "Joint_04_v1_1", "Gripper_Jaw_01_v1_1"):
            p = s.tool_poses.get_link_pose(link)
            assert np.allclose(P.fk(q, [link])[link][:3, 3], p.position.reshape(-1)[:3].tolist(), atol=1e-5), link
