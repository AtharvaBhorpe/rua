"""A window with the lidar's scan and the three zones, as the harness judges it (same config, background and front half).
Only one program can read the lidar: stop a harness that has `lidar.backend: rplidar` first.

    python scripts/lidar_view.py [--config src/rua_agent/config/elrobot.yaml] [--save picture.jpg]
"""
import argparse
import os
import time
from pathlib import Path

import matplotlib

matplotlib.use(os.environ.get("MPLBACKEND", "TkAgg"))   # the Qt backend crashes in this environment (segmentation fault, 6 Dec)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np
import yaml
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Wedge

from rua_agent import lidar as L

COLOURS = {"FAR": "#f2c200", "NEAR": "#f28c00", "CRITICAL": "#e02020", None: "#20a040"}


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--config", default=str(Path(__file__).resolve().parents[1] / "src/rua_agent/config/elrobot.yaml"))
    a.add_argument("--save", help="write one picture after 5 s and leave")
    a = a.parse_args()
    cfg = yaml.safe_load(Path(a.config).read_text())
    mon = L.build_lidar_monitor(cfg, cfg_dir=Path(a.config).parent)
    src, zones = mon.source, sorted(mon.zones, key=lambda z: -z[1])   # (name, radius m, speed scale), widest first
    front = src.front
    t0 = np.degrees(np.arctan2(front[1], front[0])) + 90 if front is not None else 0   # the front half starts 90 deg past its normal
    fig, ax = plt.subplots(figsize=(8, 8))
    for name, r, scale in zones:
        ax.add_patch(Wedge((0, 0), r, t0, t0 + (180 if front is not None else 360), color=COLOURS[name], alpha=0.25, label=f"{name} to {r:.2f} m: speed x{scale}"))
    if src.background_cloud is not None:
        ax.plot(*src.background_cloud.T, ".", color="#9aa6c0", ms=2, label="background (recorded)")
    pts, = ax.plot([], [], ".", color="black", ms=4, label="scan now")
    hit, = ax.plot([], [], "o", color="red", ms=12, mfc="none", mew=2, label="nearest new return")
    ax.plot(0, 0, "k^", ms=10)
    ax.set_aspect("equal"); ax.set_xlim(-1, 1); ax.set_ylim(-1, 1); ax.grid(alpha=0.3); ax.legend(loc="upper right", fontsize=8)
    ax.set_xlabel("lidar x (m)"); ax.set_ylabel("lidar y (m)")

    def draw(_):
        with src._lock:
            rr = src._ranges.copy()
        s = mon.status()
        x, y = rr * np.cos(src._angles), rr * np.sin(src._angles)
        pts.set_data(x, y)
        d = s["distance_m"]
        i = np.nanargmin(np.abs(rr - d)) if d is not None and np.isfinite(rr).any() else None
        hit.set_data([x[i]], [y[i]]) if i is not None else hit.set_data([], [])
        ax.set_title(s["error"] or (f"{s['band']}: {d:.2f} m, speed x{s['speed_scale']}" if d is not None else "clear, speed x1.0") + ("  (muted, M)" if mon.muted else ""),
                     color=COLOURS.get(s["band"], "black") if not s["error"] else "red", fontsize=16, fontweight="bold")

    fig.canvas.mpl_connect('key_press_event', lambda e: e.key == 'm' and setattr(mon, 'muted', not mon.muted))   # M: sound off / on
    try:
        if a.save:
            time.sleep(5); draw(0); fig.savefig(a.save, dpi=110)
        else:
            _anim = FuncAnimation(fig, draw, interval=150, cache_frame_data=False)
            plt.show()
    finally:
        mon.close()


if __name__ == "__main__":
    main()
