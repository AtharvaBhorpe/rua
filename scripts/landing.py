"""Does the tool land where it was asked to? In the practice world with hidden joint errors: calibrate, send the tool to
twelve poses and down a 3 cm line from each, and compare where the practice world's arm really is with what was asked.

  pixi run sim-elrobot                                    (the mock arm; no `rua serve`: the harness is built here)
  python scripts/landing.py [--joint-deg 1.5] [--picture docs/images/x.jpg]
"""
import argparse
import tempfile
from pathlib import Path

import cv2
import numpy as np
import yaml

from rua_agent.harness import Harness

# tool position and pitch: within the arm's reach with room to spare, straight down and tilted
TARGETS = [([0.18, 0.00, 0.09], 90), ([0.18, -0.12, 0.09], 90), ([0.18, 0.06, 0.09], 90), ([0.21, -0.06, 0.09], 90), ([0.21, 0.06, 0.09], 90), ([0.24, 0.00, 0.09], 90),
           ([0.15, -0.06, 0.09], 90), ([0.21, 0.12, 0.09], 60), ([0.24, -0.12, 0.09], 60), ([0.18, 0.12, 0.09], 60), ([0.24, 0.06, 0.09], 60), ([0.15, 0.00, 0.09], 60)]

ap = argparse.ArgumentParser()
ap.add_argument("--joint-deg", type=float, default=1.5)
ap.add_argument("--picture")
a = ap.parse_args()

d = Path(tempfile.mkdtemp(prefix="rua_landing_"))
cfg = yaml.safe_load((Path(__file__).parents[1] / "src/rua_agent/config/elrobot.yaml").read_text())
cfg["sim"]["joint_deg"] = a.joint_deg
(d / "elrobot.yaml").write_text(yaml.safe_dump(cfg))
h = Harness(cfg_path=str(d / "elrobot.yaml"), workdir=d, world="sim")
h.sim_setup([], targets=True)
r = h.calibrate_scene()
print("hidden joint errors (deg):", np.degrees(h.world.joint_offsets).round(2).tolist())
print("solved joint offsets (deg):", list(r["joint_offsets_deg"].values()), f"rms {r['rms_px']} px, {r['views_used']} views")
h.sim_setup([])  # the board off the table: it would be seen as an object in the way
h.reperceive()


def miss(asked):
    """mm between the true tool and what was asked, and between the true tool and what observe() reports."""
    h._sync_world()
    true = h.world.T_tcp[:3, 3]
    return 1000 * np.linalg.norm(true - asked), 1000 * np.linalg.norm(true - h.observe()["tcp"]["pos"])


pose, line, told = [], [], []
for i, (p, pitch) in enumerate(TARGETS):
    try:
        h.execute(h.plan_pose(p, pitch))
        e, t = miss(p)
        pose.append(e)
        told.append(t)
        if i == 0 and a.picture:
            img = cv2.imread(h.annotate("scene", points=[{"xyz": p, "label": "asked"}], objects=False, zoom=p))
            cv2.imwrite(a.picture, img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        below = [p[0], p[1], p[2] - 0.03]
        plan = h.plan_line(below, pitch)
        h.execute(plan)
        line.append(miss(below)[0])
        print(f"{p} pitch {pitch}: pose {e:.1f} mm, line {line[-1]:.1f} mm ({plan['kind'].split(' to ')[0]})")
    except Exception as x:
        print(f"{p} pitch {pitch}: {x}")
for name, v in (("pose goal", pose), ("3 cm line down", line), ("observe()'s tcp against the truth", told)):
    print(f"{name}: median {np.median(v):.1f} mm, worst {np.max(v):.1f} mm, n={len(v)}")
h.ros.shutdown()
