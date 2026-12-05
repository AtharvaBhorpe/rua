#!/usr/bin/env python3
"""Where each arm stands in the cell, from its own calibration: writes config/cell/bases.yaml for the cell's robot model.

    python scripts/cell_bases.py            # then restart the cell's MoveIt stack: base poses are part of the model

Every arm's calibrate_scene found the same board taped to the table (table.json: T_base_board). The cell frame is that
board's centre with z up, so an arm's base in the cell is the inverse of where it saw the board.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]


def board_to_cell(board):
    """The cell frame in the board's own frame. A ChArUco board's frame has its origin at a corner and z into the table."""
    nx, ny = board["charuco"]
    T = np.diag([1.0, -1.0, -1.0, 1.0])   # half a turn about x: z up
    T[:3, 3] = [nx * board["size"] / 2, ny * board["size"] / 2, 0.0]
    return T


def base_pose(T_base_board, board):
    """The arm's frame in the cell frame (4x4)."""
    return np.linalg.inv(np.asarray(T_base_board) @ board_to_cell(board))


def bases(cell, calib_dir):
    out, missing = {}, []
    for arm, a in cell["arms"].items():
        f = Path(calib_dir) / a["calib"] / "table.json"
        if not f.is_file():
            missing.append(f"{arm} ({f})")
            continue
        t = json.loads(f.read_text())
        T = base_pose(t["T_base_board"], t["board"])
        out[arm] = {"xyz": [round(float(v), 4) for v in T[:3, 3]],
                    "rpy": [round(float(v), 5) for v in Rotation.from_matrix(T[:3, :3]).as_euler("xyz")]}
    if missing:
        raise SystemExit("no board calibration for: " + ", ".join(missing) + ". Run calibrate_scene on that arm; nothing was written.")
    return out


def main(argv=None, cell=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cell", default=str(ROOT / "config/cell/cell.yaml"))
    ap.add_argument("--calib", default=str(Path.home() / ".rua/calib"))
    ap.add_argument("--out", default=str(ROOT / "config/cell/bases.yaml"))
    a = ap.parse_args(argv)
    b = bases(cell or yaml.safe_load(Path(a.cell).read_text()), a.calib)
    Path(a.out).write_text("# Written by scripts/cell_bases.py from each arm's calibration. Each arm's own frame in the cell frame: metres, radians.\n"
                           + yaml.safe_dump(b, sort_keys=False, default_flow_style=None))
    for arm, p in b.items():
        print(f"{arm}: xyz {p['xyz']}  yaw {np.degrees(p['rpy'][2]):.1f} deg")


if __name__ == "__main__":
    main(sys.argv[1:])
