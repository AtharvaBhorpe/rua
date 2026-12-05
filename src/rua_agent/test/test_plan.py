"""The plan's rules (plan.py) without ROS: what makes a plan refused when it is made, and what stops it running later."""

import numpy as np

from rua_agent.perception import geom
from rua_agent.plan import Plan

WS = {"x": [0.0, 0.4], "y": [-0.3, 0.3], "z": [0.01, 0.4]}
NAMES = ["a", "b"]


def path(points, seconds=2.0):
    """A straight tool path through `points` (m), timed evenly over `seconds`; encoder angles follow the index."""
    pts = np.asarray(points, float)
    return dict(names=NAMES, qs=[[i * 0.1, -i * 0.1] for i in range(len(pts))], ts=np.linspace(0, seconds, len(pts)),
                poses=[geom.make_T(None, p) for p in pts])


def plan(points, seconds=2.0, scene=0, now=100.0, speed_cap=0.25):
    return Plan("p1", "test", **path(points, seconds), workspace=WS, max_tcp_speed=speed_cap, scene=scene, now=now)


def at_start(p):
    return dict(zip(NAMES, p.qs[0]))


def test_a_plan_inside_the_box_at_a_safe_speed_is_ok_and_reported():
    p = plan([[0.2, 0, 0.2], [0.2, 0, 0.1], [0.2, 0, 0.05]])
    j = p.json()
    assert j["ok"] and not j["issues"] and j["duration"] == 2.0 and j["n_points"] == 3
    assert j["start_tcp"] == [0.2, 0.0, 0.2] and j["end_tcp"] == [0.2, 0.0, 0.05] and j["min_z"] == 0.05
    assert p.refusal(at_start(p), 0, 101.0, ttl=120, tolerance=0.03) is None


def test_leaving_the_workspace_or_moving_too_fast_is_refused_when_made():
    out = plan([[0.2, 0, 0.2], [0.2, 0, 0.0]])                       # 1 cm under the box's floor
    assert not out.ok and out.issues[0]["kind"] == "workspace" and "1 of 2 points" in out.issues[0]["message"]
    fast = plan([[0.0, 0, 0.2], [0.4, 0, 0.2]], seconds=1.0)         # 0.4 m/s against a 0.25 cap
    assert not fast.ok and [i["kind"] for i in fast.issues] == ["speed"] and fast.json()["peak_tcp_speed"] == 0.4
    assert "has errors" in fast.refusal(at_start(fast), 0, 101.0, 120, 0.03)


def test_a_plan_is_refused_when_it_is_old_the_scene_changed_or_the_arm_moved():
    p = plan([[0.2, 0, 0.2], [0.2, 0, 0.1]], scene=3, now=100.0)
    assert "older than 120 s" in p.refusal(at_start(p), 3, 221.0, 120, 0.03)
    assert "scene changed" in p.refusal(at_start(p), 4, 101.0, 120, 0.03)
    moved = {**at_start(p), "b": at_start(p)["b"] + 0.05}
    assert "moved 0.050 rad" in p.refusal(moved, 3, 101.0, 120, 0.03)
    assert p.refusal({**at_start(p), "b": at_start(p)["b"] + 0.02}, 3, 101.0, 120, 0.03) is None   # within the tolerance


def test_a_plan_that_does_nothing_always_may_run():
    p = plan([[0.2, 0, 0.0]])                                        # outside the box, but it does not move
    assert p.noop and p.ok and p.json()["kind"] == "test (already there)" and p.json()["duration"] == 0.0
    assert p.refusal({}, 9, 1e9, 120, 0.03) is None


def test_waypoints_and_poses_are_spread_along_the_path_and_include_both_ends():
    p = plan([[0.2, 0, 0.3 - 0.01 * i] for i in range(30)], seconds=3.0)
    w = p.waypoints(15)
    assert len(w) == 15 and w[0][0] == 0.0 and w[-1][0] == 3.0 and np.allclose(w[-1][1], p.qs[-1])
    assert len(p.poses(40)) == 30 and np.allclose(p.poses(5)[-1][:3, 3], [0.2, 0, 0.01])
