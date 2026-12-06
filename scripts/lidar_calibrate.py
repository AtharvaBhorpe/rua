"""Calibrate the lidar by hand, as lidar-proximity-alert-system does (lidar_three_zone_alarm.py, its G key):

    G      start: no target on the table yet
    Space  freeze the scan once the target stands on its spot (hands away)
    click  the target's return in the frozen scan (the repo: its visible surface, near the middle of the cluster)
    S      save          M  alarm sound on / off          Esc / close  quit

Spot 1 and spot 2 are the repo's: the centre of a narrow upright target 15 cm and 60 cm from the table's left edge,
20 cm from its front edge (the 73 cm side). The fit is the repo's (`fit`, its checks, its 7 cm limit), saved as the
repo's calibration_center_2point.json (the lidar in the table's frame; `lidar.front_only` reads it).

Not in the repo: the scan comes from the running harness, which holds the lidar's port. At each click the cameras look
too and give the target's centre in the cell; the two spots then put the table, and so the lidar, in the cell:
calibration_cell.json (`lidar.pose`, the web twin). The harness gets the new pose at once; the front half changes at
its next start. Background learning (the repo's C) is scripts/lidar_background.py.

    python scripts/lidar_calibrate.py
"""
import json
import os
import time
from pathlib import Path

import matplotlib

matplotlib.use(os.environ.get("MPLBACKEND", "TkAgg"))   # the Qt backend crashes in this environment (6 Dec)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

from rua_agent import rpc, sdk  # noqa: E402

W, H = .73, 1.28                               # the repo's table (m)
TARGETS = np.array([[.15, .20], [.60, .20]])   # the repo's spots
DIR = Path(__file__).resolve().parents[1] / "src/rua_agent/config/lidar"
Z = 0.035                                      # the C1's scan plane above the table (m)


def fit(src, dst):
    """The repo's, as it is: two labelled points fix the X axis; Y is chosen so the sensor lies on the rear side of the
    reference line. Returns (rot, shift, residual): table = lidar @ rot + shift."""
    v = src[1] - src[0]; length = np.linalg.norm(v)
    if abs(length - .45) > .05: raise ValueError(f'Target separation {length*100:.1f} cm; expected 45 cm')
    ex = v / length; ey = np.array([-ex[1], ex[0]])
    mid = src.mean(0)
    if abs(mid @ ey) < .03: raise ValueError('Sensor too close to target line; side ambiguous')
    if (-mid) @ ey < 0: ey = -ey
    rot = np.column_stack((ex, ey)); shift = dst.mean(0) - mid @ rot
    if not (0 <= shift[0] <= W and .20 < shift[1] <= H):
        raise ValueError('Computed sensor outside expected table area; check targets')
    residual = np.sqrt(np.mean(np.sum((src @ rot + shift - dst) ** 2, axis=1)))
    return rot, shift, residual


def table_in_cell(table, cell):
    """cell = Rtc @ table + t from the same spots in both frames (both z up: a plain rotation), and the rms."""
    a, b = table - table.mean(0), cell - cell.mean(0)
    th = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    Rtc = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    t = cell.mean(0) - Rtc @ table.mean(0)
    return Rtc, t, float(np.sqrt(np.mean(np.sum((table @ Rtc.T + t - cell) ** 2, axis=1))))


class Calibration:
    def __init__(self):
        self.r = rpc.Remote(retries=1)
        self.cell = sdk.Cell(self.r, list(self.r.call("describe")))
        self.muted = self.r.call("lidar").get("muted")
        self.picking, self.frozen, self.picked, self.cells, self.seen0 = False, None, [], [], {}
        self.rot = self.shift = self.rms = self.pose = None
        self.message = "G: start | Space: freeze | click: target | S: save | M: sound"
        self.fig, (self.ax, guide) = plt.subplots(1, 2, figsize=(12, 7), gridspec_kw={"width_ratios": [3, 1.3]})
        self.ax.set(xlim=(-1.5, 1.5), ylim=(-1.5, 1.5), xlabel="X (m)", ylabel="Y (m)"); self.ax.set_aspect("equal"); self.ax.grid(alpha=.25)
        self.table = Rectangle((0, 0), W, H, facecolor="gray", alpha=.2, visible=False); self.ax.add_patch(self.table)
        self.raw = self.ax.scatter([], [], s=8, c="gray"); self.marks = self.ax.scatter([], [], s=70, facecolors="none", edgecolors="purple")
        self.sensor = self.ax.scatter([0], [0], s=75, c="blue")
        guide.set(xlim=(-.12, .85), ylim=(-.15, 1.45)); guide.set_aspect("equal"); guide.add_patch(Rectangle((0, 0), W, H, fill=False))
        guide.scatter(TARGETS[:, 0], TARGETS[:, 1], c="purple", s=55)
        for i, (x, y) in enumerate(TARGETS): guide.text(x + .04, y, str(i + 1), fontsize=12)
        guide.text(0, -.08, "Front edge", fontsize=9); guide.set_title("Two targets, 45 cm apart"); guide.set_xlabel("Width (m)"); guide.set_ylabel("Length (m)")
        self.text = self.fig.text(.02, .03, "", fontsize=10)
        self.fig.canvas.mpl_connect("key_press_event", self.key); self.fig.canvas.mpl_connect("button_press_event", self.click)
        self.anim = FuncAnimation(self.fig, self.update, interval=200, cache_frame_data=False)

    def points(self):
        s = self.r.call("lidar", scan=True)
        rr = np.array([np.nan if x is None else x for x in s["ranges"]]); aa = np.array(s["angles"])
        ok = np.isfinite(rr) & (rr < 2.5)
        return np.c_[rr[ok] * np.cos(aa[ok]), rr[ok] * np.sin(aa[ok])], s

    def seen(self):
        """What the cameras see now: id -> centre in the cell."""
        self.cell.orange.reperceive()
        return {o["id"]: np.array(o["obb"]["center"][:2]) for o in self.cell.objects() if o["state"] == "visible"}

    def key(self, e):
        k = (e.key or "").lower()
        if k == "g":
            self.message = "Cameras look at the table without the target..."; self.fig.canvas.draw_idle(); plt.pause(.01)
            self.seen0 = self.seen()
            self.picking, self.frozen, self.picked, self.cells, self.rot, self.pose = True, None, [], [], None, None
            self.message = "Place target 1, press Space, then click its return."
        elif k == " " and self.picking:
            self.frozen = self.points()[0]
            self.message = f"Click visible target {len(self.picked) + 1} in left plot (frozen)."
        elif k == "s" and self.rot is not None:
            obj = {"R": self.rot.tolist(), "translation": self.shift.tolist(), "rms_m": self.rms, "port": "/dev/ttyUSB0"}
            (DIR / "calibration_center_2point.json").write_text(json.dumps(obj, indent=2) + "\n")
            saved = "calibration_center_2point.json"
            if self.pose is not None:
                (DIR / "calibration_cell.json").write_text(json.dumps(self.pose, indent=2) + "\n")
                self.r.call("lidar", pose=self.pose)
                saved += " and calibration_cell.json (sent to the twin)"
            self.message = f"Saved {saved}. Restart the harness for the new front half."
        elif k == "m":
            self.muted = not self.muted
            self.r.call("lidar", sound=not self.muted)

    def click(self, e):
        if not self.picking or self.frozen is None or e.inaxes != self.ax or e.xdata is None:
            return
        q = np.array([e.xdata, e.ydata]); dist = np.linalg.norm(self.frozen - q, axis=1); i = np.argmin(dist)
        if dist[i] > .12:
            self.message = "Click closer to an actual return."; return
        self.picked.append(self.frozen[i].copy()); self.frozen = None
        self.message = "Cameras look for the target..."; self.fig.canvas.draw_idle(); plt.pause(.01)
        new = {k: c for k, c in self.seen().items() if all(np.hypot(*(c - c0)) > .03 for c0 in self.seen0.values())}
        self.cells.append(next(iter(new.values())) if len(new) == 1 else None)
        cam = "cameras: " + (f"target at {np.round(self.cells[-1], 3).tolist()} in the cell" if len(new) == 1 else f"{len(new)} new objects, no cell position")
        if len(self.picked) < 2:
            self.message = f"{cam}. Move target to position {len(self.picked) + 1}; Space, then click."; return
        self.picking = False
        try:
            rot, shift, rms = fit(np.array(self.picked), TARGETS)
        except ValueError as exc:
            self.message = str(exc) + " | G: retry"; return
        if rms > .07:
            self.message = f"Fit rejected: error {rms*100:.1f} cm. Press G to retry."; return
        self.rot, self.shift, self.rms = rot, shift, float(rms)
        self.message = f"Fit error {rms*100:.1f} cm, lidar at {np.round(shift * 100, 1).tolist()} cm on the table. {cam}."
        e2 = table_in_cell(TARGETS, np.array(self.cells))[2] if all(c is not None for c in self.cells) else None
        if e2 is not None and e2 > .03:   # the two camera spots are not 45 cm apart: the cameras took another object
            self.message += f" The cameras' spots disagree by {e2*100:.0f} cm (wrong object?): S saves the table fit only."
        elif e2 is not None:
            Rtc, ttc, e2 = table_in_cell(TARGETS, np.array(self.cells))
            R = Rtc @ rot.T   # cell = Rtc @ (rot.T @ lidar + shift) + ttc
            t = Rtc @ shift + ttc
            self.pose = {"R": R.round(6).tolist(), "translation": t.round(4).tolist(), "z": Z, "rms_m": round(float(rms), 4),
                         "table_in_cell_rms_m": round(e2, 4), "date": time.strftime("%Y-%m-%d %H:%M")}
            self.message += f" In the cell: lidar at {t.round(3).tolist()}. S saves."
        else:
            self.message += " The cameras missed the target: S saves the table fit only."

    def update(self, _):
        try:
            pts, s = self.points()
        except Exception as exc:   # noqa: BLE001 - shown, the window stays
            self.text.set_text(f"harness: {exc}"); return
        show = self.frozen if self.frozen is not None else pts
        if self.rot is not None and self.frozen is None:   # calibrated: the table frame, as the repo draws it
            show, sensor = pts @ self.rot + self.shift, self.shift
            self.ax.set(xlim=(-.5, 1.3), ylim=(-.3, 1.6))
        else:
            sensor = np.zeros(2)
        self.raw.set_offsets(show if len(show) else np.empty((0, 2))); self.sensor.set_offsets(sensor.reshape(1, 2))
        self.table.set_visible(self.rot is not None)
        self.marks.set_offsets(np.array(self.picked) if self.picked and self.rot is None else np.empty((0, 2)))
        band = s.get("band") or "clear"
        self.ax.set_title("Geometry calibration / raw sensor frame" if self.picking else f"{band} | sound {'off' if self.muted else 'on'}")
        self.text.set_text(self.message)


if __name__ == "__main__":
    c = Calibration()
    plt.show()
