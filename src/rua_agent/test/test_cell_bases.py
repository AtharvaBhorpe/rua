"""Where each arm stands in the cell frame, from its own calibration (scripts/cell_bases.py)."""
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).parents[3]
spec = importlib.util.spec_from_file_location("cell_bases", ROOT / "scripts/cell_bases.py")
cb = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cb)
BOARD = {"charuco": [9, 6], "size": 0.0289}


def rz(deg, xyz=(0, 0, 0)):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = xyz
    return T


def board_pose(T_base_cell):
    """What a calibration stores for a board whose centre frame (z up) is at T_base_cell."""
    return T_base_cell @ np.linalg.inv(cb.board_to_cell(BOARD))


def test_cell_frame_is_the_boards_centre_with_z_up():
    T = cb.board_to_cell(BOARD)
    assert T[:3, 3] == pytest.approx([4.5 * 0.0289, 3 * 0.0289, 0])
    assert T[:3, 2] == pytest.approx([0, 0, -1])   # the board's z points into the table


def test_base_pose_is_inverse_of_board_pose():
    assert cb.base_pose(board_pose(rz(0, (0.3, 0, 0))), BOARD) == pytest.approx(rz(0, (-0.3, 0, 0)), abs=1e-9)
    # the cell frame 0.3 m ahead and turned +90 deg: the base is 0.3 m along the cell's +y, turned -90 deg
    assert cb.base_pose(board_pose(rz(90, (0.3, 0, 0))), BOARD) == pytest.approx(rz(-90, (0, 0.3, 0)), abs=1e-9)


def write_calib(dir, arm, T):
    (dir / arm).mkdir(parents=True)
    (dir / arm / "table.json").write_text(json.dumps({"T_base_board": T.tolist(), "board": BOARD}))


def test_bases_gives_xyz_and_rpy_per_arm(tmp_path):
    write_calib(tmp_path, "a", board_pose(rz(90, (0.3, 0, 0))))
    out = cb.bases({"arms": {"left": {"calib": "a"}}}, tmp_path)
    assert out["left"]["xyz"] == pytest.approx([0, 0.3, 0], abs=1e-6)
    assert out["left"]["rpy"] == pytest.approx([0, 0, -math.pi / 2], abs=1e-4)   # written to 5 decimals


def test_missing_calibration_names_the_arm(tmp_path):
    write_calib(tmp_path, "a", board_pose(rz(0, (0.3, 0, 0))))
    out = tmp_path / "bases.yaml"
    with pytest.raises(SystemExit, match="right"):
        cb.main(["--cell", str(tmp_path / "cell.yaml"), "--calib", str(tmp_path), "--out", str(out)],
                cell={"arms": {"left": {"calib": "a"}, "right": {"calib": "b"}}})
    assert not out.exists()


def test_bases_from_todays_calibrations_do_not_overlap():
    calib = Path.home() / ".rua/calib"
    cell = yaml.safe_load((ROOT / "config/cell/cell.yaml").read_text())
    if not all((calib / a["calib"] / "table.json").is_file() for a in cell["arms"].values()):
        pytest.skip("no calibration files on this machine")
    xyz = {n: np.array(b["xyz"]) for n, b in cb.bases(cell, calib).items()}
    for a in xyz:
        assert np.linalg.norm(xyz[a]) < 1.0 and abs(xyz[a][2]) < 0.03   # near the board, on the table
        for b in xyz:
            assert a == b or np.linalg.norm(xyz[a] - xyz[b]) > 0.25


def launch_module():
    s = importlib.util.spec_from_file_location("cell_launch", ROOT / "src/rua_cell/launch/cell.launch.py")
    m = importlib.util.module_from_spec(s)
    s.loader.exec_module(m)
    return m


def test_launch_refuses_without_a_base_pose(tmp_path):
    """An arm without a base pose would sit at the origin, inside the board and the other arms."""
    check = launch_module().check_bases
    with pytest.raises(RuntimeError, match="cell_bases.py"):
        check(str(tmp_path / "none.yaml"), ["orange", "black"])
    f = tmp_path / "bases.yaml"
    f.write_text("orange: {xyz: [0, 0, 0], rpy: [0, 0, 0]}\nblack: {xyz: [0, 0, 0]}\n")
    with pytest.raises(RuntimeError, match="black"):
        check(str(f), ["orange", "black"])
    check(str(f), ["orange"])
