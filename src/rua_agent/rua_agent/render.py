"""Draw a plan from above and from the side so the agent (and you) can look before moving."""

import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def _footprint(o):
    sx, sy = o["size"][0] / 2, o["size"][1] / 2
    c, s = math.cos(math.radians(o.get("yaw_deg", 0))), math.sin(math.radians(o.get("yaw_deg", 0)))
    pts = np.array([[-sx, -sy], [sx, -sy], [sx, sy], [-sx, sy], [-sx, -sy]])
    return pts @ np.array([[c, s], [-s, c]]) + np.asarray(o["center"][:2])


def render_plan(path, tcp, arms, objects, ws, title="", issues=()):
    fig, (top, side) = plt.subplots(1, 2, figsize=(11, 5))
    shades = ["#9aa5b1", "#5b6b7b", "#1f2d3a"]
    labels = ["start", "middle", "end"]
    # top view (x forward, y left): draw with y to the left like looking down from above behind the robot
    for ax, (i, j), name in ((top, (1, 0), "top (looking down)"), (side, (0, 2), "side (x forward, z up)")):
        ax.set_title(name, fontsize=10)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        for o in objects:
            if o["id"] == "table":
                if name.startswith("side"):
                    ax.axhspan(o["center"][2] - o["size"][2] / 2, o["center"][2] + o["size"][2] / 2, color="#d8c9a7", alpha=0.6)
                continue
            if name.startswith("top"):
                fp = _footprint(o)
                ax.fill(-fp[:, 1], fp[:, 0], alpha=0.35, color="#e07b39")
                ax.text(-o["center"][1], o["center"][0], o["id"], fontsize=8, ha="center", va="center")
            else:
                c, s = o["center"], o["size"]
                ax.add_patch(plt.Rectangle((c[0] - s[0] / 2, c[2] - s[2] / 2), s[0], s[2], alpha=0.35, color="#e07b39"))
                ax.text(c[0], c[2] + s[2] / 2 + 0.01, o["id"], fontsize=8, ha="center")
        wx, wy, wz = ws["x"], ws["y"], ws["z"]
        if name.startswith("top"):
            ax.plot([-wy[0], -wy[1], -wy[1], -wy[0], -wy[0]], [wx[0], wx[0], wx[1], wx[1], wx[0]], "g--", lw=1, label="workspace")
            ax.plot(-tcp[:, 1], tcp[:, 0], "-", color="#2b7bb9", lw=2, label="tool path")
            for a, c, l in zip(arms, shades, labels):
                ax.plot(-a[:, 1], a[:, 0], "o-", color=c, lw=2, ms=3, label=f"arm {l}")
            ax.set_xlabel("-y (m)  (left of the robot is left)")
            ax.set_ylabel("x (m)")
        else:
            ax.plot([wx[0], wx[1], wx[1], wx[0], wx[0]], [wz[0], wz[0], wz[1], wz[1], wz[0]], "g--", lw=1)
            ax.plot(tcp[:, 0], tcp[:, 2], "-", color="#2b7bb9", lw=2)
            for a, c in zip(arms, shades):
                ax.plot(a[:, 0], a[:, 2], "o-", color=c, lw=2, ms=3)
            ax.set_xlabel("x (m)")
            ax.set_ylabel("z (m)")
        ax.plot(*((-tcp[0, 1], tcp[0, 0]) if name.startswith("top") else (tcp[0, 0], tcp[0, 2])), "o", color="#2b7bb9")
        ax.plot(*((-tcp[-1, 1], tcp[-1, 0]) if name.startswith("top") else (tcp[-1, 0], tcp[-1, 2])), "*", color="#c0392b", ms=12)
    top.legend(fontsize=7, loc="lower left")
    msg = "; ".join(i["message"] for i in issues) if issues else "no issues"
    fig.suptitle(f"{title}\n{msg}", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)
    return str(path)


# --------------------------------------------------------------------------- drawing on camera pictures
# Ported from so101-amp (amp101/render.py, github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).

import cv2  # noqa: E402

from .perception import geom  # noqa: E402

# BGR
GREEN, RED, BLUE, CYAN, ORANGE, WHITE, YELLOW, GREY = (60, 220, 60), (60, 60, 230), (230, 140, 40), (230, 200, 0), (40, 140, 255), (255, 255, 255), (0, 220, 255), (170, 170, 170)
EDGES = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]


class Drawer:
    """Draws base-frame geometry onto a picture taken by a camera at T_base_cam. Sizes follow the picture's width."""

    def __init__(self, img, model, T_base_cam):
        self.img = img.copy()
        self.model, self.T_cb = model, geom.inv(T_base_cam)
        self.k = max(1.0, img.shape[1] / 960)  # line and text scale: a 1920-wide picture gets twice the weight
        self._labels = []  # rectangles of the labels drawn so far: a new one moves down until it covers none of them

    def px(self, pts):
        return self.model.project(self.T_cb, pts)

    def text(self, s, org, color=WHITE, scale=0.45):
        sc = scale * self.k
        (w, h), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, sc, int(3 * self.k))
        x, y = int(org[0]), int(org[1])
        while any(x < r[2] and r[0] < x + w and y - h < r[3] and r[1] < y + 3 for r in self._labels):
            y += h + 4
        self._labels.append((x, y - h, x + w, y + 3))
        org = (x, y)
        cv2.putText(self.img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), int(3 * self.k), cv2.LINE_AA)
        cv2.putText(self.img, s, org, cv2.FONT_HERSHEY_SIMPLEX, sc, color, int(round(self.k)), cv2.LINE_AA)

    def box(self, corners8, color, label=None):
        uv, z = self.px(corners8)
        if np.any(z < 0.02):
            return
        p = [tuple(np.round(u).astype(int)) for u in uv]
        for a, b in EDGES:
            cv2.line(self.img, p[a], p[b], color, int(round(self.k)), cv2.LINE_AA)
        if label:
            self.text(label, (uv[4:, 0].max() + 4, uv[4:, 1].min() + 8), color)

    def point(self, xyz, color=CYAN, label=None, r=4):
        uv, z = self.px([xyz])
        if z[0] < 0.02:
            return
        c, r = tuple(np.round(uv[0]).astype(int)), int(r * self.k)
        cv2.circle(self.img, c, r + 1, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(self.img, c, r, color, -1, cv2.LINE_AA)
        if label:
            self.text(label, (c[0] + r + 3, c[1] - r - 3), color)

    def path(self, pts, color=CYAN, thickness=2):
        uv, z = self.px(pts)
        for i in range(len(uv) - 1):
            if z[i] > 0.02 and z[i + 1] > 0.02:
                cv2.line(self.img, tuple(np.round(uv[i]).astype(int)), tuple(np.round(uv[i + 1]).astype(int)), color, int(round(thickness * self.k)), cv2.LINE_AA)

    def gripper(self, T_tcp, opening_m: float, color=ORANGE, label=None):
        """The two finger pads at a tool pose, opened `opening_m` apart, and the approach line into the tool point."""
        T_tcp = np.asarray(T_tcp, float)
        j, a, tip = T_tcp[:3, 0], T_tcp[:3, 2], T_tcp[:3, 3]
        side = np.cross(a, j)
        for s in (1, -1):
            c = tip + s * j * (opening_m / 2 + 0.005)
            quad = [c + dj * j * 0.005 + ds * side * 0.011 for dj, ds in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
            self.box(np.array(quad + [p - a * 0.035 for p in quad]), color)
        self.path([tip - a * 0.05, tip], color, 1)
        if label:
            self.point(tip, color, label, 3)


def closeup(img, uv, half=130, times=3):
    """A `times` close-up of the picture around pixel uv."""
    h, w = img.shape[:2]
    half = int(half * max(1.0, w / 960))
    u0, v0 = int(np.clip(uv[0] - half, 0, max(0, w - 2 * half))), int(np.clip(uv[1] - half, 0, max(0, h - 2 * half)))
    return cv2.resize(img[v0:v0 + 2 * half, u0:u0 + 2 * half], None, fx=times, fy=times, interpolation=cv2.INTER_CUBIC)
