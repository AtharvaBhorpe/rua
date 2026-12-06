"""Record the lidar's background: what it sees with nobody near (lidar.py treats those returns as "not a person").
Run with the area clear, the arms parked, and the harness stopped or not yet reading the lidar (one reader per port):

    python scripts/lidar_background.py [--port /dev/ttyUSB0] [--seconds 8]

Writes src/rua_agent/config/lidar/background.npz in the format lidar.load_background reads (baseline per angle bin,
the background points in the lidar's own frame). The old file is kept as background.npz.bak-<time>.
"""
import argparse
import shutil
import time
from pathlib import Path

import numpy as np

from rua_agent import lidar as L

OUT = Path(__file__).resolve().parents[1] / "src" / "rua_agent" / "config" / "lidar" / "background.npz"


def background(scans):
    """`scans` (k, bins) ranges in m, NaN = no return: (baseline per bin, cloud (n, 2)). The baseline is the nearest steady
    return (10th percentile, so a flickering edge counts as background); the cloud holds every scan's points."""
    scans = np.asarray(scans, float)
    seen = np.isfinite(scans).sum(0) >= max(2, len(scans) // 4)   # a bin seen in a quarter of the scans
    base = np.where(seen, np.nanpercentile(np.where(np.isfinite(scans), scans, np.nan), 10, axis=0), np.nan)
    ang = np.deg2rad(np.arange(scans.shape[1]) * 360.0 / scans.shape[1])
    k, b = np.nonzero(np.isfinite(scans))
    cloud = np.unique(np.round(np.c_[scans[k, b] * np.cos(ang[b]), scans[k, b] * np.sin(ang[b])], 2), axis=0)   # 1 cm grid
    return base, cloud


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--port", default="/dev/ttyUSB0")
    a.add_argument("--seconds", type=float, default=8.0)
    a = a.parse_args()
    src = L.RplidarSource(port=a.port, max_range=1e9)
    time.sleep(2.0)
    scans = []
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        time.sleep(0.2)   # a C1 turn is 0.1 s
        with src._lock:
            if src._error:
                raise SystemExit(f"lidar: {src._error}")
            rr, tt = src._ranges.copy(), src._timestamps.copy()
        rr[time.monotonic() - tt > 0.5] = np.nan
        scans.append(rr)
    src.close()
    base, cloud = background(scans)
    near = cloud[np.hypot(*cloud.T) <= 0.6]
    print(f"{len(scans)} scans, {int(np.isfinite(base).sum())} of {len(base)} bins with a steady return, nearest {np.nanmin(base):.3f} m, "
          f"{len(cloud)} background points ({len(near)} within 0.6 m)")
    if OUT.exists():
        shutil.copy(OUT, OUT.with_name(OUT.name + time.strftime(".bak-%Y%m%d-%H%M%S")))
    np.savez(OUT, baseline=base, cloud=cloud, bins=len(base), version=1, port=a.port)
    print(f"wrote {OUT}")
    # the check: the same scene against its own background reads clear
    left = [L.detect_intrusion(s, np.deg2rad(np.arange(len(s)) * 360.0 / len(s)), base, cloud) for s in scans]
    print("the recorded scans against it:", sum(d is not None for d in left), "of", len(left), "still read something near")
