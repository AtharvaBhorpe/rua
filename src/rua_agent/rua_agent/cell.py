"""The cell: several arms in one robot model (src/rua_cell), one harness per arm, and what spans the arms.

Each arm's Harness does for its arm what it does alone (harness.py). They share the ROS client, the scene model and the
table; each keeps its own cameras, calibration, plans and held object. Positions are in the cell frame: origin at the
centre of the board on the table, z up. The rules between arms are in harness.py (`_others_moved`, `_motion`): a plan is
refused once another arm has moved, and one arm moves at a time.
"""

from pathlib import Path

import numpy as np
import yaml

from .harness import Harness
from .rpc import HarnessError


class Cell:
    def __init__(self, cell_file, workdir=None, world=None, confirm=False):
        cfg = yaml.safe_load(Path(cell_file).read_text())
        self.arms = {}
        for name, a in cfg["arms"].items():   # each arm's base pose is read from the running robot model (Harness)
            first = next(iter(self.arms.values()), None)   # the first arm's harness makes what the others share
            self.arms[name] = Harness(a["config"], workdir=workdir, world=world, confirm=confirm, arm_name=name, prefix=a["prefix"], shared=first)
        for h in self.arms.values():
            h.peers = list(self.arms.values())
        first = next(iter(self.arms.values()))
        self.ros, self.workdir = first.ros, first.workdir

    def describe(self):
        """Each arm: where its base stands in the cell frame, its workspace box (in its own frame: x forward from that base), what it holds."""
        out = {}
        for n, h in self.arms.items():
            T = h.T_wb
            out[n] = {"base": {"pos": T[:3, 3].round(3).tolist(), "yaw_deg": round(float(np.degrees(np.arctan2(T[1, 0], T[0, 0]))), 1)},
                      "workspace": h.cfg["workspace"], "held": h.scene.held and h.scene.held["id"]}
        return out

    def objects(self):
        """The scene model, one for all arms."""
        return next(iter(self.arms.values())).objects()

    def _point(self, ref):
        if isinstance(ref, (list, tuple, np.ndarray)):
            p = np.asarray(ref, float)
            return np.array([p[0], p[1], p[2] if len(p) > 2 else 0.0])
        o = next(iter(self.arms.values())).scene.obj(ref)
        return np.array([o.center[0], o.center[1], o.bottom_z + o.size[2] / 2])

    def who_reaches(self, ref):
        """The arms that can bring their tool to an object (id or dict) or a point [x, y] or [x, y, z], obstacles aside."""
        p = self._point(ref)
        return [n for n, h in self.arms.items() if h.reaches(p)]

    def handover(self, a, b):
        """A point on the table both arms reach, for one to put an object down and the other to pick it up: the nearest
        such point to the middle between their bases. {"pos": [x, y, z], "yaw_deg": the direction from a's base to b's}."""
        for n in (a, b):
            if n not in self.arms:
                raise HarnessError(f"no arm '{n}'. Arms: {sorted(self.arms)}")
        pa, pb = self.arms[a].T_wb[:3, 3], self.arms[b].T_wb[:3, 3]
        mid = (pa[:2] + pb[:2]) / 2
        steps = np.arange(-0.20, 0.2001, 0.02)
        for dx, dy in sorted(((x, y) for x in steps for y in steps), key=lambda d: np.hypot(*d)):
            p = [float(mid[0] + dx), float(mid[1] + dy), 0.0]
            if {a, b} <= set(self.who_reaches(p)):
                return {"pos": [round(p[0], 3), round(p[1], 3), 0.0], "yaw_deg": round(float(np.degrees(np.arctan2(pb[1] - pa[1], pb[0] - pa[0]))), 1)}
        raise HarnessError(f"no point on the table within 20 cm of the middle between {a} and {b} is in reach of both: pass through a third arm (who_reaches says who reaches where)")

    def stop(self):
        """Every arm, whichever is moving."""
        n = self.ros.stop()
        for h in self.arms.values():
            h._record("stop", n)
        return {"cancelled": n}
