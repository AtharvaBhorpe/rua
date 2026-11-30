"""End-to-end checks against a running stack (mock or fake-servo hardware):

  ros2 launch so101_moveit_config bringup.launch.py      # terminal 1
  ros2 run rua_agent rua serve                           # terminal 2
  python -m pytest src/rua_agent/test/test_sim_integration.py -v

Skipped when no harness server is running. Never run this against the real arm unattended."""

import time

import numpy as np
import pytest

from rua_agent import sdk as rh

try:
    rh.connect(retries=1)
    UP = True
except Exception:
    UP = False

pytestmark = pytest.mark.skipif(not UP, reason="no rua harness server running")


@pytest.fixture(autouse=True)
def clean_scene():
    st = rh.observe()
    if st["held"]:
        rh.gripper("open")
        rh.detach()
    for o in rh.objects():
        rh.remove_object(o["id"])
    rh.home()
    yield


def refused(f, *words):
    with pytest.raises(Exception) as e:
        f()
    msg = str(e.value)
    assert "HarnessError" in msg, msg
    for w in words:
        assert w in msg, msg
    return msg


def test_pick_and_place_over_an_obstacle():
    rh.add_object("cube", shape="box", size=[0.025, 0.025, 0.025], center=[0.22, 0.08])
    rh.add_object("block", shape="box", size=[0.04, 0.10, 0.06], center=[0.2, -0.02])
    assert rh.pick("cube")["id"] == "cube"
    placed = rh.place([0.2, -0.12])
    assert np.linalg.norm(np.array(placed["center"][:2]) - [0.2, -0.12]) < 0.01
    assert abs(placed["center"][2] - 0.0125) < 0.006


def test_policy_refusals():
    refused(lambda: rh.plan_pose([0.6, 0, 0.05]), "workspace")
    refused(lambda: rh.plan_pose([0.2, 0, -0.02]), "workspace")
    refused(lambda: rh.plan_named("home", speed=0.9), "speed")
    refused(lambda: rh.plan_joints([0, 0, 2.5, 0, 0]), "limits")
    refused(lambda: rh.remove_object("table"), "protected")
    refused(lambda: rh._remote().call("ros"), "not part of the API")


def test_target_inside_an_object_is_unreachable():
    rh.add_object("block", shape="box", size=[0.04, 0.10, 0.06], center=[0.2, -0.02])
    refused(lambda: rh.plan_pose([0.2, -0.02, 0.03]), "IK")


def test_stale_plans_are_refused():
    p = rh.plan_pose([0.25, 0.1, 0.05])
    rh.add_object("wall", shape="box", size=[0.02, 0.2, 0.15], center=[0.32, 0.2])
    refused(lambda: rh.execute(p), "scene changed")
    p = rh.plan_pose([0.25, 0.05, 0.05])
    rh.execute(rh.plan_named("home"))
    refused(lambda: rh.execute(p), "moved")
    p = rh.plan_named("ready")
    rh.execute(p)
    refused(lambda: rh.execute(p), "no plan")


def test_preview_renders():
    p = rh.plan_named("home")
    path = rh.preview(p)
    assert path.endswith(".png")
