"""The cell's three arms, each planned by FLASK (planner.py) with the others as obstacles, on mock hardware. Needs the mock
stack on its own ROS domain:

  ROS_DOMAIN_ID=31 pixi run cell-mock
  ROS_DOMAIN_ID=31 RUA_CELL_MOCK=1 python -m pytest src/rua_agent/test/test_cell_mock.py

Skipped unless RUA_CELL_MOCK=1: without it this file would talk to whatever runs on the domain, perhaps a real arm."""
import os
from pathlib import Path

import numpy as np
import pytest
import yaml

pytestmark = pytest.mark.skipif(os.environ.get("RUA_CELL_MOCK") != "1", reason="RUA_CELL_MOCK=1 and `pixi run cell-mock` on this ROS domain")

ARM_JOINTS = {"orange": 7, "black": 7, "so101": 5}


@pytest.fixture(scope="module")
def ros():
    from rua_agent.ros_client import RosClient
    c = RosClient("cell_mock_test")
    c.wait_ready(timeout=30)
    assert "<robot name=\"cell\"" in c.urdf, "this robot model is not the cell's: wrong ROS domain?"
    yield c
    c.shutdown()


@pytest.fixture(scope="module")
def P(ros):
    """{arm: Planner}, made as the harness makes them in a cell (harness.py), sharing one World."""
    from rua_agent.harness import Harness
    from rua_agent.planner import Planner, World
    cfg = yaml.safe_load((Path(__file__).resolve().parents[3] / "config" / "cell" / "cell.yaml").read_text())
    w, out = World(), {}
    for name, a in cfg["arms"].items():
        f, pre = Path(Harness._resolve_cfg(a["config"])), a["prefix"]
        c = yaml.safe_load(f.read_text())
        out[name] = Planner(c.get("curobo", f.stem), pre + c["tcp_link"], (), [pre + l for l in c.get("table_links") or [c.get("base_link", "base_link")]],
                            c["table_z"], urdf=ros.urdf, root=f"{name}_root", prefix=pre, world=w)
        out[name].now = lambda: ros.joint_positions()[0]
    for n, p in out.items():
        p.peers = [o for m, o in out.items() if m != n]
    return out


def first_joint(arm):
    return f"{arm}_shoulder_pan" if arm == "so101" else f"{arm}_joint_1"


@pytest.mark.parametrize("arm", ARM_JOINTS)
def test_the_cell_model_is_the_arm_model_on_its_base(ros, P, arm):
    """The arm's compiled model (its own URDF) stands under `<arm>_root` of the cell's: FK through both agrees."""
    from rua_agent.planner import Chain
    p, rng = P[arm], np.random.default_rng(0)
    own = Chain(Path(__file__).resolve().parents[3] / "config" / "curobo" / f"{'so101_pgripper' if arm == 'so101' else 'elrobot'}.urdf")
    for _ in range(5):
        q = {j: rng.uniform(*p.limits[j]) for j in p.joints}
        T = p.T_wb @ own.fk({j[len(arm) + 1:]: v for j, v in q.items()})["gripper_frame_link"]
        assert np.allclose(p.fk(q), T, atol=1e-6)


@pytest.mark.parametrize("arm", ARM_JOINTS)
def test_each_arm_plans_and_the_others_stay(ros, P, arm):
    p = P[arm]
    assert len(p.joints) == ARM_JOINTS[arm] and all(n.startswith(arm + "_") for n in p.joints)
    now = ros.joint_positions()[0]
    start = {j: now[j] for j in p.joints}
    path, why = p.plan(start, {**start, first_joint(arm): 0.4})
    assert path is not None, why
    assert path.shape[1] == ARM_JOINTS[arm] and path[-1][0] == pytest.approx(0.4, abs=2e-3)


# With the orange at its mock rest pose, this puts the black's wrist camera into the orange's forearm (found by search, 5 Dec 2026).
BLACK_INTO_ORANGE = {"black_joint_1": 1.37, "black_joint_2": 1.39, "black_joint_3": -0.81, "black_joint_4": -0.74,
                     "black_joint_5": 0.0, "black_joint_6": 0.0, "black_joint_7": 0.0}


def test_mock_arm_is_an_obstacle(ros, P):
    """An arm on mock hardware is not driven, but it is in the model: a state inside it is a collision between the two arms,
    seen from either."""
    q = {**ros.joint_positions()[0], **BLACK_INTO_ORANGE}
    assert not P["black"].valid(q)[0] and not P["orange"].valid(q)[0]


def test_goal_inside_another_arm_is_refused(ros, P):
    p = P["black"]
    now = ros.joint_positions()[0]
    start = {j: now[j] for j in p.joints}
    assert p.plan(start, BLACK_INTO_ORANGE)[0] is None
    path, why = p.plan(start, {**BLACK_INTO_ORANGE, "black_joint_1": -1.37})   # the same pose turned away from the orange
    assert path is not None, why


def test_a_running_arm_reserves_its_path(ros, P):
    """While the orange runs a path, all of it is taken: the black may not plan into it, though the orange still stands
    clear at its start (found by search, 6 Dec 2026)."""
    o, b, now = P["orange"], P["black"], ros.joint_positions()[0]
    start, goal = {j: now[j] for j in b.joints}, {**BLACK_INTO_ORANGE, "black_joint_1": 1.12}
    end = {**{j: now[j] for j in o.joints}, "orange_joint_1": -1.25, "orange_joint_2": 0.4}
    assert b.valid(goal)[0] and not b.valid({**goal, **end})[0]   # free of the orange now, not of the orange at the end
    o.reserve([dict(zip(o.joints, x)) for x in np.linspace([now[j] for j in o.joints], [end[j] for j in o.joints], 50)])
    try:
        assert b.plan(start, goal)[0] is None and not b.valid(goal)[0]
    finally:
        o.reserve(None)
    assert b.plan(start, goal)[0] is not None                         # it stands again: the black may go


def test_held_parts_may_meet_when_allowed(ros, P):
    """Assembly: the black brings a peg it holds to a base the orange holds. They may touch once allowed; the black's
    own jaws still may not touch the base."""
    from rua_agent.perception import geom
    o, b, now = P["orange"], P["black"], ros.joint_positions()[0]
    q = {**BLACK_INTO_ORANGE, "black_joint_1": -1.37}                   # the black turned away from the orange: clear
    T = b.fk(q)
    peg, base = T @ geom.make_T(np.eye(3), [0, 0, 0.04]), T @ geom.make_T(np.eye(3), [0, 0, 0.075])
    o.set_objects(changed=[("peg", "box", [0.01, 0.01, 0.06], peg), ("base", "sphere", [0.02] * 3, base)])
    b.attach("peg", np.linalg.inv(T) @ peg, q)                         # 1..7 cm along the black's tool
    o.attach("base", np.linalg.inv(o.fk(now)) @ base, now)             # at the peg's end (held by the orange, at a reach)
    try:
        assert not b.valid(q)[0]                                       # peg into base: refused
        o.allow_pair("peg", "base")
        assert b.valid(q)[0]                                           # allowed: the parts meet
        o.detach()
        b.set_objects(changed=[("base", "sphere", [0.02] * 3, T @ geom.make_T(np.eye(3), [0, 0, -0.03]))])
        assert not b.valid(q)[0]                                       # the base in the black's gripper: still refused
    finally:
        b.detach()
        o.clear()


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


def test_a_plan_still_runs_after_another_arm_moved_clear_of_it(cell):
    plan = cell.orange.plan_joints({"orange_joint_1": 15}, 0.3)
    turn(cell.so101, 10)      # (not the black: its mock rest pose is outside its own narrowed box, so it cannot move in the mock cell)
    cell.orange.execute(plan["id"])                                    # checked again at every point against the so101 now: clear
    assert cell.orange.observe()["q"]["orange_joint_1"] == pytest.approx(15, abs=0.5)
    turn(cell.so101, 0)
    turn(cell.orange, 0)


def test_arms_work_at_once_on_their_own_plans(cell):
    """Each arm on its own thread, with its own plans: the SO-101 plans and runs while the orange is still moving."""
    import threading
    import time
    slow = cell.orange.plan_joints({"orange_joint_1": -40}, 0.1)     # a few seconds
    t0, done = time.time(), {}

    def run():
        done["orange"] = (cell.orange.execute(slow["id"]), time.time() - t0)
    t = threading.Thread(target=run)
    t.start()
    time.sleep(0.5)
    turn(cell.so101, 25)                                               # planned and run while the orange moves
    done["so101"] = time.time() - t0
    moving = abs(cell.orange.observe()["q"]["orange_joint_1"] + 40) > 2
    t.join(30)
    assert done["orange"][0]["done"] and moving, done                  # the orange was still under way when the SO-101 arrived
    assert done["so101"] < done["orange"][1] and slow["duration"] > done["so101"] - 0.5
    assert cell.so101.observe()["q"]["so101_shoulder_pan"] == pytest.approx(25, abs=0.5)
    turn(cell.so101, 0)
    turn(cell.orange, 0)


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
    # 8 cm up: at 10 cm straight down needs joint_6 at 100.9 deg, inside the 5 deg margin from its 101 deg end (MoveIt's IK
    # passed it with the approach tilted by up to 5 deg; cuRobo's holds the orientation exactly)
    goal = {"orange": {"pos": [-0.20, -0.15, 0.08]}, "so101": {"q": {"so101_shoulder_pan": 25}}}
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
    assert np.linalg.norm(np.array(seen[0]["tcp"]["orange"]) - [-0.20, -0.15, 0.08]) < 0.005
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
        down = [g["pos"][0], g["pos"][1], g["pos"][2] - 0.010]     # 10 mm down: the bolt's foot goes into the table (at 15 mm
        # the gripper's base would too, 1.2 mm in, and the gripper itself may not touch the table: planner._envs)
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
