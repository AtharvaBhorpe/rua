"""Skills and primitives for varied tasks: passing an object between arms, twisting (screwing), letting a held object rest
on something, finding an object from words. The skills are plain Python over the harness's calls; here they run on fakes."""
from types import SimpleNamespace

import numpy as np
import pytest

from rua_agent import sdk
from rua_agent.rpc import HarnessError
from rua_agent.scene import SceneMixin


# ---------------------------------------------------------------- twist: the screwing loop on the last joint
class Wrist(sdk.Episode):
    """An arm of which only the last joint and the jaws are modelled: what the jaws hold turns with the wrist while they are closed."""

    def __init__(self, limits=(-150.0, 150.0), holds=True):
        super().__init__()
        self.q, self.limits, self.closed, self.holds, self.part, self.log, self.held = 0.0, limits, True, holds, 0.0, [], None

    def observe(self):
        return {"q": {"j1": 10.0, "roll": self.q}, "joint_limits": {"j1": [-90, 90], "roll": list(self.limits)}, "held": self.held}

    def plan_joints(self, q, speed=None):
        (j, v), = q.items()
        assert j == "roll" and self.limits[0] <= v <= self.limits[1]
        return {"id": v}

    def execute(self, plan):
        if self.closed and self.holds:
            self.part += plan["id"] - self.q
        self.q = plan["id"]
        self.log.append("turn")

    def gripper(self, position, duration=1.0):
        self.closed = position == "close"
        self.log.append(position if isinstance(position, str) else "open")
        return {"stalled": self.closed and self.holds}

    def detach(self):
        self.held = None
        self.log.append("detach")


def test_twist_adds_up_to_the_turns_asked():
    w = Wrist()
    r = w.twist(2.0)                                        # two turns: more than the wrist's 300 degrees of travel
    assert w.part == pytest.approx(720.0) and r["turned_deg"] == pytest.approx(720.0)
    assert r["regrasps"] >= 2 and not r["lost"]
    w = Wrist()
    assert w.twist(-0.5)["turned_deg"] == pytest.approx(-180.0) and w.part == pytest.approx(-180.0)


def test_twist_lets_go_of_the_model_before_the_jaws_open():
    w = Wrist()
    w.held = {"id": "nut"}
    w.twist(1.5)
    assert w.log.index("detach") < w.log.index("open")      # the part stays on its thread: it is no longer carried


def test_twist_stops_when_the_jaws_close_on_nothing():
    w = Wrist(holds=False)
    r = w.twist(2.0)
    assert r["lost"] and abs(r["turned_deg"]) < 720


# ---------------------------------------------------------------- pass_object: put down where both reach, the other picks it up
def test_pass_object_puts_down_between_and_the_other_picks_up():
    log = []

    def arm(name):
        return SimpleNamespace(pick_verified=lambda ref, **k: log.append((name, "pick", ref)) or {"ok": True, "id": ref, "tries": []},   # what pick_verified returns
                               place=lambda pos, **k: log.append((name, "place", [round(float(v), 3) for v in pos])) or {"id": "cube"},
                               home=lambda **k: log.append((name, "home")), grasps=lambda ref: {"best": None}, reperceive=lambda: log.append((name, "look")) or [])
    cell = SimpleNamespace(orange=arm("orange"), so101=arm("so101"), who_reaches=lambda ref: ["orange"],
                           handover=lambda a, b: {"pos": [-0.11, 0.01, 0.0], "yaw_deg": 74.0})
    out = sdk.Cell.pass_object(cell, "cube", "so101")
    assert log == [("orange", "pick", "cube"), ("orange", "place", [-0.11, 0.01, 0.0]), ("orange", "home"),
                   ("so101", "look"), ("so101", "pick", "cube")]
    assert out == {"holding": True, "by": "so101", "from": "orange", "at": [-0.11, 0.01, 0.0]}
    # with a grasp known and a path for both, the giver leaves and the taker comes in one motion
    log.clear()
    cell.so101.grasps = lambda ref: {"best": {"hover": [0, 0, 0.1], "pitch": 90, "yaw_deg": 0.0}}
    cell.plan_together = lambda goals: log.append(("together", sorted(goals))) or {"id": "t1"}
    cell.execute = lambda pid: log.append(("run", pid))
    sdk.Cell.pass_object(cell, "cube", "so101")
    assert log[2:5] == [("together", ["orange", "so101"]), ("run", "t1"), ("so101", "look")] and ("orange", "home") not in log


def test_pass_object_says_when_nobody_reaches_it():
    cell = SimpleNamespace(who_reaches=lambda ref: [])
    with pytest.raises(HarnessError, match="no arm reaches"):
        sdk.Cell.pass_object(cell, "cube", "so101")
    cell = SimpleNamespace(who_reaches=lambda ref: ["so101"])
    assert sdk.Cell.pass_object(cell, "cube", "so101", pick=False) == {"holding": False, "by": "so101", "from": "so101", "at": None}   # already in its reach


# ---------------------------------------------------------------- finding from words: the objects inside SAM 3's outlines
def test_objects_inside_an_outline_are_the_ones_found():
    model = SimpleNamespace(size=(100, 100), project=lambda T, pts: (np.array([[p[0] * 100, p[1] * 100] for p in pts]), np.ones(len(pts))))
    mask = np.zeros((100, 100), bool)
    mask[40:60, 10:30] = True                               # rows are v, columns are u
    inside = SimpleNamespace(center=np.array([0.2, 0.5, 0.0]), top_z=0.03)
    outside = SimpleNamespace(center=np.array([0.7, 0.5, 0.0]), top_z=0.03)
    off_picture = SimpleNamespace(center=np.array([1.5, 0.5, 0.0]), top_z=0.03)
    cam = SimpleNamespace(model=model, T=np.eye(4))
    assert SceneMixin._in_outline(cam, inside, [mask])
    assert not SceneMixin._in_outline(cam, outside, [mask]) and not SceneMixin._in_outline(cam, off_picture, [mask])


# ---------------------------------------------------------------- the visible area: where a camera's picture meets the table
def test_visible_border_from_camera_pose():
    import math
    from rua_agent.perception import geom
    from rua_agent.perception.camera import CameraModel
    f = 320 / math.tan(math.radians(30))                    # 60 degrees across 640 pixels
    model = CameraModel(np.array([[f, 0, 320], [0, f, 240], [0, 0, 1.0]]), np.zeros(5), (640, 480))
    down = SimpleNamespace(model=model, T=geom.make_T(geom.rpy(math.pi, 0, 0), [0.1, 0.0, 0.7]))   # 0.7 m up, looking straight down
    area = np.array(SceneMixin._visible_area(down, 0.0))
    assert area[0] == pytest.approx(area[-1])               # a closed border
    assert area[:, 2] == pytest.approx(0.0)
    assert (area[:, 0].min() + area[:, 0].max()) / 2 == pytest.approx(0.1, abs=0.005) and (area[:, 1].min() + area[:, 1].max()) / 2 == pytest.approx(0.0, abs=0.005)
    assert np.ptp(area[:, 0]) == pytest.approx(2 * 0.7 * math.tan(math.radians(30)), abs=0.01)     # 0.81 m across
    assert np.ptp(area[:, 1]) == pytest.approx(0.7 * 480 / f, abs=0.01)
    level = SimpleNamespace(model=model, T=geom.make_T(geom.rpy(-math.pi / 2, 0, 0), [0.0, 0.0, 0.3]))   # looking level: the top half sees no table
    far = np.array(SceneMixin._visible_area(level, 0.0))
    assert len(far) == 0 or np.all(np.hypot(far[:, 0], far[:, 1]) <= 1.5 + 1e-6)                    # nothing drawn out to the horizon
