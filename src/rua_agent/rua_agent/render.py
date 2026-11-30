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
