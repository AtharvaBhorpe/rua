"""The world seam (world.py) without ROS: what the real world and the practice world each decide."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from rua_agent.calibration import CalibMixin
from rua_agent.perception import geom
from rua_agent.rpc import HarnessError
from rua_agent.scene import SceneMixin
from rua_agent.scene_model import SceneModel
from rua_agent.simworld import SimWorld
from rua_agent.world import RealWorld

DOWN = np.diag([1.0, -1.0, -1.0])  # the tool pointing down, its jaws closing along x


def test_the_real_world_passes_the_opening_through_and_leaves_the_arm_alone():
    w = RealWorld()
    assert w.jaws(37.5) == 37.5 and w.settle_s == 0.5
    w.follow(lambda off: pytest.fail("the real arm is not read for a world to follow"))


def test_practice_jaws_stop_on_a_box_hold_it_and_let_it_go():
    w = SimWorld()
    w.add_box("red", "red", (0.03, 0.03, 0.03), (0.2, 0.0))
    tool = [geom.make_T(DOWN, [0.2, 0.0, 0.015])]

    def outline(off):
        assert off is w.joint_offsets  # the practice arm moves by its own hidden offsets, not calibration's
        return tool[0], []

    w.follow(outline)
    assert np.isclose(w.jaws(0), 60.0)                         # stopped at the box's 3 cm of 5: the gripper call reports a stall
    assert np.isclose(w.jaws(10), 60.0) and w.truth()[0]["held"]  # closing harder does not crush it
    tool[0] = geom.make_T(DOWN, [0.2, 0.0, 0.115])
    w.follow(outline)
    assert np.isclose(w.truth()[0]["z"], 0.1)                  # the held box rides with the jaws
    assert w.jaws(100) == 100.0 and w.truth()[0] == {"id": "red", "xy": [0.2, 0.0], "z": 0.0, "size": [0.03, 0.03, 0.03], "yaw_deg": 0.0, "held": False}
    assert w.jaws(0) == 0.0 and w.settle_s == 0.0              # nothing between them now


class Cal(CalibMixin):
    def __init__(self, world, tmp, calibration=None):
        self.world, self.workdir, self.cfg_name, self.cams = world, tmp, "toy", {}
        self.cfg = {"calibration": calibration} if calibration else {}
        self.arm = SimpleNamespace(offsets=np.zeros(4))


def test_calibration_is_saved_and_loaded_only_in_the_real_world(tmp_path):
    real = Cal(RealWorld(), tmp_path)
    real._init_calib()
    f = real.calib.save("robot", {"joint_offsets_rad": np.array([0, 0.01, 0, 0]), "T_tcp_marker": np.eye(4)})
    assert json.loads(open(f).read())["joint_offsets_rad"] == [0, 0.01, 0, 0]
    real._init_calib()
    assert real.arm.offsets[1] == 0.01                          # read back at start
    sim = Cal(SimWorld(), tmp_path)
    sim._init_calib()
    assert sim.arm.offsets[1] == 0 and sim.calib.save("table", {"table_z": 0.0}) is None
    assert RealWorld.table_z is None and SimWorld().table_z == 0.0  # the practice world's table stays where its config says
    assert sorted(p.name for p in (tmp_path / "calib" / "toy").iterdir()) == ["robot.json"]


def test_calibration_targets_come_from_the_config_or_from_the_practice_world(tmp_path):
    cfg = {"gripper_marker": {"id": 7, "size": 0.02}, "offset_joints": ["joint_2"]}
    assert Cal(RealWorld(), tmp_path, cfg)._cal() == cfg
    with pytest.raises(HarnessError, match="no `calibration`"):
        Cal(RealWorld(), tmp_path)._cal()
    w = SimWorld()
    with pytest.raises(HarnessError, match=r"no calibration targets: sim_setup\(targets=True\)"):
        Cal(w, tmp_path, cfg)._cal()
    w.targets = True
    c = Cal(w, tmp_path, cfg)._cal()
    assert c["gripper_marker"]["id"] == 40 and c["offset_joints"] == ["joint_2"] and c["board"] == w.calibration["board"]


class Scene(SceneMixin):
    def __init__(self, world, allow_truth):
        self.world, self.allow_truth, self.scene = world, allow_truth, SceneModel()


def test_practice_only_calls_refuse_in_the_real_world_as_before():
    with pytest.raises(HarnessError, match="^there is no practice world: the server was not started with --world sim$"):
        Scene(RealWorld(), True).sim_setup([])
    for world, allow in ((RealWorld(), True), (RealWorld(), False), (SimWorld(), False)):
        with pytest.raises(HarnessError, match="^ground truth is not available to the agent$"):
            Scene(world, allow).sim_truth()
    s = Scene(SimWorld(), True)
    assert s.sim_setup([{"id": "b", "color": "blue", "size": [0.03, 0.03, 0.03], "xy": [0.2, 0.0]}], clear=False, targets=True)
    assert s.world.targets and [b["id"] for b in s.sim_truth()] == ["b"]
