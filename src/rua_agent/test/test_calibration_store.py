"""The calibration store (calibration_store.py) without ROS: the real world's files keep their names and bytes, and
the harness reads a calibration saved in the real arm's format back into its cameras, arm and table."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from rua_agent import calibration_store
from rua_agent.calibration import CalibMixin
from rua_agent.world import RealWorld

# robot.json as the real arm's calibration of 2 Dec saved it, byte for byte
ROBOT = ('{\n "joint_offsets_rad": [\n  0.0,\n  0.010859856827013398,\n  0.06484688859763033,\n  -0.0055906768925762995,\n  -0.06247240804206423,\n'
         '  -0.0012781220289200374,\n  0.0\n ],\n "T_tcp_marker": [\n  [\n   -0.9997678541904417,\n   -0.01504594698594686,\n   0.0154226199698946,\n'
         '   0.0009498180449634808\n  ],\n  [\n   -0.0201764427873305,\n   0.9049101068798012,\n   -0.42512422845944225,\n   -0.07316459287970133\n  ],\n'
         '  [\n   -0.007559688081481552,\n   -0.425336711260717,\n   -0.9050036094790054,\n   -0.08387841497855693\n  ],\n  [\n   0.0,\n   0.0,\n   0.0,\n'
         '   1.0\n  ]\n ],\n "saved_at": "2026-12-02 23:05:01"\n}')
T_CAM = [[-0.958, 0.264, -0.112, 0.310], [0.283, 0.808, -0.517, 0.180], [-0.046, -0.527, -0.848, 0.248], [0.0, 0.0, 0.0, 1.0]]
T_BOARD = [[-0.999, -0.041, 0.012, 0.414], [-0.041, 0.999, -0.022, -0.078], [-0.011, -0.022, -1.0, 0.0015], [0.0, 0.0, 0.0, 1.0]]


class Cal(CalibMixin):
    def __init__(self, tmp):
        self.world, self.workdir, self.cfg_name, self.cfg = RealWorld(), tmp, "elrobot", {"table_z": 0.0}
        self.cams = {c: SimpleNamespace(T=None) for c in ("scene", "overhead")}
        self.arm = SimpleNamespace(offsets=np.zeros(7))
        self.T_wb, self.in_cell = np.eye(4), False   # one arm alone


def test_a_result_saved_again_is_the_same_file_byte_for_byte(tmp_path, monkeypatch):
    monkeypatch.setattr(calibration_store.time, "strftime", lambda fmt: "2026-12-02 23:05:01")
    old = json.loads(ROBOT)
    store = calibration_store.Files(tmp_path / "calib" / "elrobot")
    f = store.save("robot", {"joint_offsets_rad": np.array(old["joint_offsets_rad"]), "T_tcp_marker": np.array(old["T_tcp_marker"])})
    assert f == str(tmp_path / "calib" / "elrobot" / "robot.json") and open(f).read() == ROBOT
    assert store.load() == {"robot": old}
    store.drop("robot")
    store.drop("robot")  # dropping what is not there is fine
    assert store.load() == {}


def test_a_calibration_in_the_real_arms_format_is_loaded_into_cameras_arm_and_table(tmp_path, capsys):
    d = tmp_path / "calib" / "elrobot"
    d.mkdir(parents=True)
    (d / "robot.json").write_text(ROBOT)
    for name, data in (("scene_camera", {"T_base_cam": T_CAM, "relocalized": True}), ("overhead_camera", {"T_base_cam": T_CAM, "rms_px": 4.9, "views": 24}),
                       ("table", {"T_base_board": T_BOARD, "table_z": -0.0015, "tilt_deg": 1.43, "normal": [0.012, -0.022, -1.0],
                                  "board": {"charuco": [9, 6], "size": 0.0289, "marker": 0.021, "thickness": 0.003}})):
        (d / f"{name}.json").write_text(json.dumps({**data, "saved_at": "2026-12-02 23:05:01"}, indent=1))
    h = Cal(tmp_path)
    h._init_calib()
    assert np.allclose(h.cams["scene"].T, T_CAM) and np.allclose(h.cams["overhead"].T, T_CAM)
    assert np.allclose(h.arm.offsets, json.loads(ROBOT)["joint_offsets_rad"]) and h.T_tcp_marker[1, 1] == 0.9049101068798012
    assert np.allclose(h.T_base_board, T_BOARD) and h.cfg["table_z"] == -0.0015
    assert f"calibration from {d}: ['overhead_camera', 'robot', 'scene_camera', 'table']" in capsys.readouterr().out


def test_the_practice_worlds_store_keeps_results_in_memory():
    m = calibration_store.Memory()
    assert m.load() == {} and m.save("table", {"table_z": 0.0}) is None and m.load() == {"table": {"table_z": 0.0}}
    m.drop("table")
    assert m.load() == {}


def test_the_workspace_floor_moves_with_the_measured_table(tmp_path):
    # 5 Dec, the real SO-101: the table was measured 13.6 mm below the base frame, the floor stayed at +8 mm,
    # and a grasp at the middle of a 30 mm cube was "outside the workspace"
    d = tmp_path / "calib" / "elrobot"
    d.mkdir(parents=True)
    (d / "table.json").write_text(json.dumps({"T_base_board": T_BOARD, "table_z": -0.0136}))
    h = Cal(tmp_path)
    h.cfg["workspace"] = {"x": [-0.05, 0.42], "y": [-0.3, 0.3], "z": [0.008, 0.35]}
    h._init_calib()
    assert h.cfg["table_z"] == -0.0136 and h.cfg["workspace"]["z"] == pytest.approx([-0.0056, 0.3364])
    h._table_at(0.002)                                    # measured again: from where it is now, not added twice
    assert h.cfg["workspace"]["z"] == pytest.approx([0.010, 0.352])
