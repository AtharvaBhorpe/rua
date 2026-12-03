"""End-to-end checks against a running stack with the practice world:

  ros2 launch elrobot_moveit_config bringup.launch.py rviz:=false     # terminal 1
  ros2 run rua_agent rua serve --robot elrobot --world sim --truth    # terminal 2
  python -m pytest src/rua_agent/test/test_sim_integration.py -v

Skipped when no harness server is running. Never run this against the real arm."""

import numpy as np
import pytest

from rua_agent import sdk as rh

try:
    ep = rh.connect(retries=1)
    ep.sim_truth()
    UP = True
except Exception:
    UP = False

pytestmark = pytest.mark.skipif(not UP, reason="no rua harness server with --world sim --truth running")

BOXES = [{"id": "red", "color": "red", "size": [0.03, 0.03, 0.03], "xy": [0.20, 0.07], "yaw_deg": 20},
         {"id": "green", "color": "green", "size": [0.06, 0.03, 0.025], "xy": [0.20, -0.07], "yaw_deg": -40},
         {"id": "grey", "color": "grey", "size": [0.035, 0.035, 0.035], "xy": [0.14, -0.13], "yaw_deg": 0}]


@pytest.fixture(autouse=True)
def fresh_scene():
    if ep.observe()["held"]:
        ep.gripper("open")
        ep.detach()
    ep.home()
    ep.sim_setup(BOXES)
    ep.reperceive()
    yield


def refused(f, *words):
    with pytest.raises(Exception) as e:
        f()
    msg = str(e.value)
    assert "HarnessError" in msg, msg
    for w in words:
        assert w in msg, msg
    return msg


def seen(name):
    """The model's object that stands where the practice world's box `name` really is."""
    b = next(b for b in ep.sim_truth() if b["id"] == name)
    o = min(ep.objects(), key=lambda o: np.hypot(*(np.array(o["obb"]["center"][:2]) - b["xy"])))
    return o, b


def test_a_look_finds_every_box_where_it_is():
    assert len(ep.objects()) == 3
    for name in ("red", "green", "grey"):
        o, b = seen(name)
        assert np.hypot(*(np.array(o["obb"]["center"][:2]) - b["xy"])) < 0.01
        assert abs(o["obb"]["size"][2] - b["size"][2]) < 0.008
        assert o["state"] == "visible" and o["source"] == "perception"


def test_pick_and_place_keeps_the_object_and_its_id():
    o, _ = seen("green")
    r = ep.pick_verified(o["id"])
    assert r["ok"], r
    assert ep.obj(o["id"])["state"] == "held"
    r = ep.place_verified([0.22, -0.02])
    assert r["ok"], r
    b = next(b for b in ep.sim_truth() if b["id"] == "green")
    assert np.hypot(*(np.array(b["xy"]) - [0.22, -0.02])) < 0.01 and not b["held"]   # it really is there
    assert len(ep.objects()) == 3 and ep.obj(o["id"])["state"] == "visible"


def test_a_grasp_on_nothing_is_noticed():
    d = ep.define_object(obb={"center": [0.18, 0.0], "size": [0.03, 0.03, 0.03]}, label="not really there")
    r = ep.pick(d["id"])
    assert r["holding"] is False and "not between" in r["why"]
    assert ep.observe()["held"] is None


def test_agent_objects_and_forgetting():
    o, _ = seen("grey")
    ep.forget_object(o["id"])
    assert len(ep.reperceive()) == 2                      # perception does not bring a forgotten thing back
    d = ep.define_object(obb={"center": [0.14, -0.13], "size": [0.035, 0.035, 0.035], "yaw_deg": 0}, label="grey cube", id="cube")
    assert d["id"] == "cube" and d["source"] == "agent"
    assert [x["id"] for x in ep.reperceive() if x["source"] == "agent"] == ["cube"]
    u, v = np.array(ep.camera("scene")["size"]) // 2
    refused(lambda: ep.segment("wrist", u, v), "no camera")
    refused(lambda: ep.forget_object("table"), "unknown object")


def test_policy_refusals():
    refused(lambda: ep.plan_pose([0.6, 0, 0.05]), "workspace")
    refused(lambda: ep.plan_pose([0.2, 0, -0.02]), "workspace")
    refused(lambda: ep.plan_named("home", speed=0.9), "speed")
    refused(lambda: ep.plan_joints([0, 0, 400, 0, 0, 0, 0]), "limits")
    refused(lambda: ep.gripper(140), "0..100")
    refused(lambda: ep._r.call("ros"), "not part of the API")
    with pytest.raises(rh.HarnessError, match="nudge"):
        ep.nudge(dz=0.2)


def test_stale_plans_are_refused():
    p = ep.plan_pose([0.2, 0.0, 0.06])
    ep.define_object(obb={"center": [0.30, 0.2], "size": [0.02, 0.1, 0.1]}, label="wall")
    refused(lambda: ep.execute(p), "scene changed")
    p = ep.plan_pose([0.2, 0.0, 0.06])
    ep.execute(ep.plan_named("home"))
    refused(lambda: ep.execute(p), "moved")
    p = ep.plan_named("ready")
    ep.execute(p)
    refused(lambda: ep.execute(p), "no plan")


def test_nudge_moves_the_tool_in_a_straight_line():
    ep.move_to([0.2, 0.0, 0.06])
    a = ep.tcp()
    ep.nudge(dx=0.01, dz=-0.01)
    assert np.abs(ep.tcp() - a - [0.01, 0, -0.01]).max() < 0.004


def test_swivel_turns_a_joint_and_holds_the_tool():
    # a fixed start: move_to's IK can land where joint_3 or joint_6 runs out of range mid-swivel
    ep.execute(ep.plan_joints({"joint_1": 0, "joint_2": -17, "joint_3": 29, "joint_4": -63, "joint_5": 0, "joint_6": 96, "joint_7": -179}))
    a, j4 = ep.tcp(), ep.observe()["q"]["joint_4"]
    ep.execute(ep.plan_swivel("joint_4", 15))  # at this pose the elbow swing is mostly joint_4; joint_1 barely takes part
    assert abs(ep.observe()["q"]["joint_4"] - j4 - 15) < 2
    assert np.abs(ep.tcp() - a).max() < 0.005


def test_calibration_finds_the_camera_the_joints_and_the_board():
    ep.sim_setup([], targets=True)
    before = np.array(ep.camera()["T_world_cam"])
    r = ep.calibrate_scene(n_poses=12)
    after = np.array(ep.camera()["T_world_cam"])
    assert r["rms_px"] < 2.0 and r["views_used"] >= 6 and r["board_views"] > 0, r
    assert np.linalg.norm(after[:3, 3] - before[:3, 3]) < 0.01, r
    assert abs(r["table"]["table_z"]) < 0.003 and max(abs(d) for d in r["joint_offsets_deg"].values()) < 1.0, r
    assert ep.check_calibration()["ok"] is not False
    assert ep.relocalize_camera()["moved_mm"] < 5.0
    refused(lambda: ep.calibrate_wrist(), "wrist")


def test_a_joint_goal_for_one_joint_leaves_the_others_where_they_are():
    q0 = ep.observe()["q"]
    ep.execute(ep.plan_joints({"joint_1": q0["joint_1"] + 15.0}))
    q1 = ep.observe()["q"]
    assert abs(q1["joint_1"] - q0["joint_1"] - 15.0) < 2.0
    assert all(abs(q1[j] - q0[j]) < 2.0 for j in q0 if j != "joint_1"), (q0, q1)


def test_the_viewer_gets_the_arm_the_picture_and_the_newest_plan_in_one_call():
    from rua_agent.rpc import Remote
    p = ep.plan_named("ready")
    v = Remote().view_state(urdf=True)
    assert v["urdf"].lstrip().startswith("<") and set(ep.observe()["q"]) <= set(v["q"])
    assert v["cams"]["scene"]["jpeg"][:2] == b"\xff\xd8" and v["cams"]["scene"]["depth"] is not None and v["cams"]["scene"]["T_world_cam"]
    assert v["plan"]["id"] == p["id"] and len(v["objects"]) == 3


def test_look_before_you_move_draws_the_grasp_and_the_plan_on_the_picture():
    import cv2
    o, _ = seen("red")
    r = ep.grasps(o["id"])
    g = r["best"]
    assert g and g["ok"] and g["pitch"] == 90, r["message"] or r["candidates"]
    assert np.hypot(*(np.array(g["pos"][:2]) - o["obb"]["center"][:2])) < 0.002 and g["hover"][2] > g["pos"][2] + 0.02
    assert 30 < g["open"] <= 100 and abs(g["width"] - 0.03) < 0.006
    plain, drawn = cv2.imread(ep.annotate("scene", objects=False)), cv2.imread(ep.annotate("scene", grasp=g, plan=ep.plan_pose(g["hover"], quat=g["quat"])))
    assert drawn.shape == plain.shape and (cv2.absdiff(plain, drawn).max(axis=2) > 60).sum() > 400   # the boxes, the path and two pairs of jaws
    assert cv2.imread(ep.annotate("scene", grasp=g, zoom=True)).shape[0] > 500
    refused(lambda: ep.annotate("wrist"), "no camera")
    assert ep.pick(o["id"], grasp=g)["holding"]
