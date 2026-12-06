"""The FLASK planner (planner.py) on the ElRobot model: IK, plans around obstacles, and what MoveIt's allowed-collision
matrix used to do (the base on the table, the jaws on the object they grasp, a held object and what it may rest on).
Needs flask_re built with our robots (pixi run flask-build); skipped without it. No ROS, no GPU."""
from pathlib import Path

import numpy as np
import pytest
import yaml

from rua_agent import geometry as G
from rua_agent import planner as _planner  # noqa: F401  (puts third_party/flask_re on the path)

pytest.importorskip("flask_repro._core", reason="flask_re not built: pixi run flask-build")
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
    assert G.angle_between(P.fk(q)[:3, 2], T[:3, 2]) < 1.15


def test_ik_keeps_the_margin(P):
    T = P.fk(REACH)
    P.margin = 0.1
    try:
        q = P.ik(T[:3, 3], G.quat_from_matrix(T[:3, :3]), HOME)
        assert q is not None and all(P.limits[j][0] + 0.1 <= q[j] <= P.limits[j][1] - 0.1 for j in P.joints)
    finally:
        P.margin = 0.0


def test_a_plan_goes_around_a_box(P):
    qa, qb = dict(REACH, joint_1=-1.0), dict(REACH, joint_1=1.0)
    T, size = box_at(P.fk(dict(REACH))[:3, 3])
    P.set_objects(changed=[("box", "box", size, T)])
    swing = [{j: qa[j] + a * (qb[j] - qa[j]) for j in qa} for a in np.linspace(0, 1, 41)]
    assert P.valid(qa)[0] and P.valid(qb)[0] and not all(P.valid(q)[0] for q in swing)
    path, why = P.plan(qa, qb)
    assert path is not None, why
    assert all(P.valid(dict(zip(P.joints, x)))[0] for x in path)
    assert np.allclose(path[0], [qa[j] for j in P.joints], atol=1e-3) and np.allclose(path[-1], [qb[j] for j in P.joints], atol=1e-2)
    assert np.abs(np.diff(path, axis=0)).max() < 0.02   # dense and even: harness._time_path eases its first and last 20%


def test_the_live_urdf_sets_the_joint_ranges():
    import xml.etree.ElementTree as E
    from rua_agent.planner import ROOT, Planner
    k = yaml.safe_load((ROOT / "config" / "curobo" / "elrobot.yml").read_text())["kinematics"]
    x = E.parse(ROOT / k["urdf_path"]).getroot()
    next(j for j in x.findall("joint") if j.get("name") == "joint_7").find("limit").set("upper", "0.5")   # a calibrated range, narrower
    p = Planner("elrobot", CFG["tcp_link"], CFG["touch_links"], CFG["table_links"], CFG["table_z"], live_urdf=E.tostring(x, encoding="unicode"))
    assert p.limits["joint_7"][1] == 0.5 and p.limits["joint_6"] == Planner("elrobot", CFG["tcp_link"]).limits["joint_6"]


def test_a_path_may_start_past_a_limit_and_come_back(P):
    hi = P.limits["joint_7"][1]
    P.now = lambda: dict(HOME, joint_7=hi + 0.002)   # stalled just past its stop
    try:
        back = [dict(HOME, joint_7=hi + 0.002 - 0.01 * i) for i in range(5)]
        assert P.valid_path(back) and not P.valid_path([dict(HOME, joint_7=hi + 0.002), dict(HOME, joint_7=hi + 0.01)])
    finally:
        P.now = dict


def test_no_path_leaves_the_workspace_box(P):
    qa, qb = dict(REACH, joint_1=-1.0), dict(REACH, joint_1=1.0)
    try:
        P.box = (np.eye(4), {"x": [-1, 1], "y": [-1, 1], "z": [5, 6]})   # a box the tool is never in
        assert P.plan(qa, qb)[0] is None   # the straight line
        P.set_objects(changed=[("box", "box", *box_at(P.fk(dict(REACH))[:3, 3])[::-1])])
        assert P.plan(qa, qb)[0] is None   # FLASK's seeds
        P.box = None
        assert P.plan(qa, qb)[0] is not None
    finally:
        P.box = None


def test_the_jaws_may_touch_what_they_grasp(P):
    T, size = box_at(P.fk(REACH)[:3, 3], 0.03)   # a box right in the jaws
    P.set_objects(changed=[("cube", "box", size, T)])
    assert not P.valid(REACH)[0]
    P.enable("cube", False)                       # allow_touch
    assert P.valid(REACH)[0]
    P.enable("cube", True)
    assert not P.valid(REACH)[0]


def test_a_held_object_is_checked_and_may_rest_where_allowed(P):
    """5 Dec: a held bolt went 15 mm into the table without a refusal (MoveIt dropped the attached object before checking).
    A long bolt held at its top: its foot reaches the table long before the jaws do."""
    tcp = P.fk(REACH)
    T = geom.make_T(np.eye(3), tcp[:3, 3] - [0, 0, 0.04])   # upright, 10 cm long, hanging 9 cm below the tool
    P.set_objects(changed=[("bolt", "box", [0.03, 0.03, 0.10], T)])
    P.attach("bolt", np.linalg.inv(tcp) @ T, REACH)
    assert P.valid(REACH)[0]                      # its own world copy is gone, the gripper may touch it
    low = REACH
    for d in np.linspace(0, 0.5, 51):             # lower the tool until the bolt's foot is 1 cm into the table
        low = dict(REACH, joint_2=0.6 + d)
        if P.fk(low)[2, 3] - 0.09 < P.table_top - 0.01:
            break
    assert not P.valid(low)[0]
    P.allow_pair("bolt", "table")
    assert P.valid(low)[0]                        # the bolt may rest on the table
    jaws_in = dict(REACH, joint_2=0.6 + d + 0.6)  # ... the gripper itself still may not go in
    assert P.fk(jaws_in)[2, 3] < P.table_top and not P.valid(jaws_in)[0]
    P.detach()
    assert "bolt" in P.world.objects and not P.world.held


def test_the_compiled_spheres_are_the_yml_spheres(P):
    """build_flask.py's spherized URDF against Chain + the yml: a pinhead at each sphere's centre collides."""
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = {j: rng.uniform(*P.limits[j]) for j in P.joints}
        x = [q[j] for j in P.joints]
        for c in P.spheres_world(q)[::7]:
            e = P.core.Environment()
            e.add_sphere([float(v) for v in c[:3]], 0.0005)
            assert not P.m.validate(e, x)
