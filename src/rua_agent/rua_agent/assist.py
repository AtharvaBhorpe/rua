"""Look before you move, as in so101-amp (amp101/assist.py and episode.annotate, Apache-2.0, Copyright
2026 Atharva Bhorpe): grasp proposals for an object, and the camera picture with the model, a plan
and the jaws at "hover" and "grasp" drawn on it. Nothing here moves the arm.

Grasps are top-down where the arm can point straight down and lean out from (or back towards) the
base further out, closing across a side the jaws can span. Each is checked with MoveIt: the tool
must reach the grasp and the hover pose without touching anything but the object itself.
"""

import math
import textwrap
import time
from pathlib import Path

import cv2
import numpy as np

from sensor_msgs.msg import JointState

from . import geometry as G
from . import render as R
from .perception import geom
from .scene import HarnessError

APPROACH = 0.06  # the hover pose: this far back along the approach, m (shorter where that is out of reach)
OPEN_SPARE = 0.016  # the jaws open this much wider than the side they close across (not all the way: neighbours)
PITCHES = (90, 75, -75, 60, -60, 45)  # 90 = straight down; negative leans back towards the base (helps close to it)
JAW_TOL_DEG = 12.0  # a grasp whose jaws end up turned further than this from the object's side is no grasp


def tool_pose(pos, pitch, jaw) -> np.ndarray:
    """Tool pose at `pos`: approach `pitch` below level in the vertical plane through the base, jaws closing along `jaw` as nearly as that allows."""
    pos = np.asarray(pos, float)
    h, p = math.atan2(pos[1], pos[0]), math.radians(abs(pitch))
    a = math.copysign(math.cos(p), pitch) * np.array([math.cos(h), math.sin(h), 0.0]) + [0, 0, -math.sin(p)]
    j = np.asarray(jaw, float) - (np.asarray(jaw, float) @ a) * a
    j = geom.unit(j if np.linalg.norm(j) > 1e-6 else np.cross([0, 0, 1.0], a))
    return geom.make_T(np.column_stack([j, np.cross(a, j), a]), pos)


class AssistMixin:
    # ------------------------------------------------------------------ grasp proposals
    def _reach(self, T, seed):
        """(q or None, why not) for a tool pose: collision-free IK, and if there is none, whether the arm reaches it at all."""
        quat, tol = G.quat_from_matrix(T[:3, :3]), (self.cfg.get("ik_tol_m", 0.003), self.cfg.get("ik_tol_deg", 3.0))
        q = self.arm.reach(T[:3, 3], quat, seed, tries=3, tol_m=tol[0], tol_deg=tol[1])
        if q is not None:
            return q, ""
        q = self.arm.reach(T[:3, 3], quat, seed, tries=2, tol_m=tol[0], tol_deg=tol[1], collisions=False)
        if q is None:
            return None, "out of reach"
        qt = self.arm.true(q)  # contacts where the joints really are, as the collision-free reach above was checked
        _, contacts = self.ros.state_valid(self.group, JointState(name=list(qt), position=[float(v) for v in qt.values()]))
        return None, "hits " + ", ".join(sorted({f"{a}->{b}" for a, b in contacts})[:3])

    def grasps(self, ref, limit=8):
        """Grasp proposals for an object, best first: {"best", "feasible", "candidates", "message"}. Each has the tool
        pose at the grasp (`pos`, `quat`), the `hover` point before it, `open` (percent) for the jaws, `pitch`, `yaw_deg`,
        `width` of the side the jaws close across, `ok` and `notes`. Draw one before using it: annotate(grasp=g, zoom=True)."""
        o = self._obj(ref)
        jaw_max = self.cfg["gripper"]["jaw_max_m"]
        l, w, h = (float(v) for v in o.size)
        yaw, tz = math.radians(o.yaw_deg), self.cfg["table_z"]
        spans = [(w, np.array([-math.sin(yaw), math.cos(yaw), 0.0]), "across the short side"), (l, np.array([math.cos(yaw), math.sin(yaw), 0.0]), "across the long side")]
        z = max(o.bottom_z + float(np.clip(h * 0.5, 0.012, h - 0.008 if h > 0.025 else h * 0.6)), tz + 0.014, self.cfg["workspace"]["z"][0])
        seed = {j: v for j, v in self.q_now().items() if j in self.arm.joints}
        touching = o.id in self._touch
        if not touching:  # the jaws go around the object: let them, for the checks only
            self.ros.set_allowed(o.id, self.cfg["touch_links"], True)
        cands = []
        try:
            for width, jaw, how in spans:
                fits = width <= jaw_max - 0.005
                for pitch in PITCHES:
                    notes, q, T, off = [how, f"pitch {pitch}"], None, None, 0.0
                    for sgn in (1, -1):  # parallel jaws: a direction and its opposite are the same grasp, but not the same wrist turn
                        T = tool_pose([o.center[0], o.center[1], z], pitch, sgn * jaw)
                        q, why = self._reach(T, seed)
                        if q is not None:
                            off = G.angle_between(self.arm.pose(q)[:3, 0], T[:3, 0])
                            if off <= JAW_TOL_DEG:
                                break
                            q, why = None, f"the wrist cannot turn the jaws that way ({off:.0f} deg off)"
                    back, hq = APPROACH, None
                    if q is not None:
                        for back in (APPROACH, 0.04, 0.025):
                            hover = T[:3, 3] - T[:3, 2] * back
                            hq, hwhy = self._reach(geom.make_T(T[:3, :3], hover), q)
                            if hq is not None:
                                break
                        if hq is None:
                            notes.append("hover " + hwhy)
                    else:
                        notes.append(why)
                    if not fits:
                        notes.append(f"{width * 1000:.0f} mm is wider than the jaws open ({(jaw_max - 0.005) * 1000:.0f} mm)")
                    if q is not None and off > 3:
                        notes.append(f"jaws {off:.0f} deg off the asked turn")
                    ok = bool(fits and q is not None and hq is not None)
                    cands.append({"object": o.id, "pos": T[:3, 3].round(4).tolist(), "quat": G.quat_from_matrix(T[:3, :3]).round(5).tolist(),
                                  "hover": (T[:3, 3] - T[:3, 2] * back).round(4).tolist(), "approach_m": back, "width": round(width, 4),
                                  "open": round(100 * float(np.clip((width + OPEN_SPARE) / jaw_max, 0.3, 1.0)), 1), "pitch": pitch,
                                  "yaw_deg": round(math.degrees(math.atan2(T[1, 0], T[0, 0])), 1), "ok": ok, "reachable": q is not None and hq is not None,
                                  "score": round(pitch / 90.0 + min(0.02, jaw_max - width) * 20 - off * 0.05, 3), "notes": "; ".join(notes)})
                    if ok:
                        break  # the most upright reachable pitch for this side is enough
        finally:
            if not touching:
                self.ros.set_allowed(o.id, self.cfg["touch_links"], False)
        cands.sort(key=lambda c: (not c["ok"], -c["score"]))
        feasible = [c for c in cands if c["ok"]]
        self._grasp = feasible[0] if feasible else None  # the viewer draws it
        return {"candidates": cands[:limit], "feasible": feasible[:limit], "best": self._grasp,
                "message": "" if feasible else "no feasible grasp: " + " | ".join(c["notes"] for c in cands[:4])}

    # ------------------------------------------------------------------ the picture, with everything drawn on it
    def _cam_pose(self, cam):
        """(picture source, T_world_cam) of a posed camera. The wrist camera rides on the tool: by its calibrated mount, or the URDF's until that exists."""
        src = self._cam(cam, posed=cam != "wrist")
        if cam == "wrist":
            return src, self.arm.pose(self.q_now()) @ (self.T_tcp_wrist if self.T_tcp_wrist is not None else self._wrist_nominal())
        return src, self.T_base_cam if cam == "scene" else self.T_base_overhead

    def _plan_poses(self, p, n=40):
        """Tool poses along a plan."""
        qs, q = p.get("_qs", []), self.q_now()
        return [self.arm.pose({**q, **dict(zip(p["_names"], qs[i]))}) for i in np.unique(np.linspace(0, len(qs) - 1, min(n, len(qs))).astype(int))] if len(qs) else []

    def annotate(self, cam="scene", plan=None, grasp=None, grasps=(), points=(), objects=True, zoom=None, path=None):
        """Look before you move: a fresh picture from `cam` ('scene', 'overhead', 'wrist') with the model drawn on it.
        Returns a PNG path (show() it). Always drawn: the object boxes with id and label (green: seen, yellow: yours,
        orange: held), the workspace, the base axes (10 cm), and the jaws where the model thinks they are "now": if those
        are not on the real jaws, the calibration is off by that much. `plan`: its path, blue (red if refused), and the
        jaws at its end. `grasp`: the jaws at "hover" and at "grasp". `grasps`: candidates g0, g1, ... (green ok, red
        not). `points`: [x, y, z] or {"xyz", "label"}. `zoom`: True (the grasp, or the plan's end), an object id or
        [x, y, z]: a 3x close-up around it."""
        src, T = self._cam_pose(cam)
        self._sync_world()
        d = R.Drawer(src.rgb(), src.model, T)
        ws, tz, q = self.cfg["workspace"], self.cfg["table_z"], self.q_now()
        (x0, x1), (y0, y1) = ws["x"], ws["y"]
        d.path([[x0, y0, tz], [x1, y0, tz], [x1, y1, tz], [x0, y1, tz], [x0, y0, tz]], R.GREY, 1)
        for axis, col, name in (([0.1, 0, 0], R.RED, "x 10cm"), ([0, 0.1, 0], R.GREEN, "y")):
            d.path([[0, 0, tz], np.array(axis) + [0, 0, tz]], col, 2)
            d.point(np.array(axis) + [0, 0, tz], col, name, 2)
        held = self.held and self.held["id"]
        for o in (self.tracker.all() if objects is True else [self._obj(x) for x in objects or ()]):
            col = R.ORANGE if o.id == held else R.YELLOW if o.source == "agent" else R.GREEN
            d.box(o.corners(), col, f"{o.id} {o.label.split(' ·')[0]} {o.size[2] * 1000:.0f}mm" + ("" if o.state == "visible" else f" ({o.state})"))
        for p in points:
            d.point(p["xyz"], R.CYAN, p.get("label")) if isinstance(p, dict) else d.point(p)
        jaw_max, head, focus = self.cfg["gripper"]["jaw_max_m"], [], None
        if plan is not None:
            p = self._plan(plan)
            Ts = self._plan_poses(p)
            col = R.BLUE if p["ok"] else R.RED
            head.append(f"plan {p['id']} ({p['kind']}): " + (f"ok, {p['duration']} s, lowest z {p['min_z'] * 1000:.0f} mm" if p["ok"] else "REFUSED: " + "; ".join(i["message"] for i in p["issues"])))
            if Ts:
                d.path([t[:3, 3] for t in Ts], col, 2)
                d.point(Ts[0][:3, 3], col, "start")
                d.gripper(Ts[-1], self._pct(q.get("gripper", 0.0)) / 100 * jaw_max, col, f"end z={Ts[-1][2, 3] * 1000:.0f}mm")
                focus = Ts[-1][:3, 3]
        for i, g in enumerate(grasps):
            d.gripper(geom.make_T(G.matrix_from_quat(g["quat"]), g["pos"]), g["width"] + 0.01, R.GREEN if g["ok"] else R.RED, f"g{i}")
        if grasp is not None:
            Tg = geom.make_T(G.matrix_from_quat(grasp["quat"]), grasp["pos"])
            opening = grasp["open"] / 100 * jaw_max
            d.path([grasp["hover"], grasp["pos"]], R.YELLOW, 1)
            d.gripper(geom.make_T(Tg[:3, :3], grasp["hover"]), opening, R.YELLOW, f"hover z={grasp['hover'][2] * 1000:.0f}mm")
            d.gripper(Tg, opening, R.ORANGE, f"grasp z={grasp['pos'][2] * 1000:.0f}mm")
            head.append(f"grasp {grasp['object']}: {grasp['notes']}, jaws {opening * 1000:.0f} mm open around {grasp['width'] * 1000:.0f} mm" + ("" if grasp["ok"] else "  NOT OK"))
            focus = np.array(grasp["pos"])
        Tn = self.arm.pose(q)
        d.gripper(Tn, self._pct(q.get("gripper", 0.0)) / 100 * jaw_max, R.WHITE, "now")
        img = d.img
        if zoom is not None and zoom is not False:
            at = focus if zoom is True else self._obj(zoom).center if isinstance(zoom, (str, dict)) else np.asarray(zoom, float)
            if at is None:
                raise HarnessError("zoom=True needs a plan or a grasp to zoom on; or give an object id or [x, y, z]")
            img = R.closeup(img, d.px([at])[0][0])
        d.img, d.k = img, max(1.0, img.shape[1] / 960)
        lines = [ln for s in head for ln in textwrap.wrap(s, int(img.shape[1] / (8.5 * d.k)))]
        for i, ln in enumerate(lines):  # what is drawn, in words, on the picture itself
            d.text(ln, (8, 18 * d.k * (i + 1)), R.WHITE, 0.5)
        out = Path(path) if path else self.workdir / "images" / f"annotate_{cam}_{int(time.time() * 10)}.png"
        cv2.imwrite(str(out), d.img)
        return str(out)
