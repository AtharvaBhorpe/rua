"""A plan: one checked motion, and the rules that decide whether it may still run.

The harness's promise is that the arm only moves along a path that was checked, and only while that
check still holds. Those rules live here, as plain Python over joint angles and tool poses, so they
can be tested without ROS:

  Plan(...)                 the path (encoder angles at times, and the true tool pose at each), checked on
                            the spot against the workspace box and the tool speed cap
  plan.json()               what the agent is told: id, kind, duration, start and end, lowest point, issues, ok
  plan.refusal(q, scene, now, ttl, tolerance)
                            why it may not run now (has errors, too old, the scene changed, the arm moved), or None
  plan.sample(n)            indices of n points spread along the path
  plan.poses(n)             the tool poses at those points, for drawing
  plan.waypoints(n)         n (time, encoder angles) along the path, for re-checking collisions just before it runs

The harness keeps the ROS side: it builds the trajectory, re-checks the waypoints against the planner's
current scene, asks the operator, and executes `plan.traj`.
"""

import time

import numpy as np

from . import geometry as G


class Plan:
    def __init__(self, pid, kind, names, qs, ts, poses, workspace, max_tcp_speed, scene, traj=None, now=None, to_box=None):
        """`qs` (n, joints) encoder angles at times `ts` (n,), `poses` (n, 4, 4) the true tool pose at each, `scene`
        the scene version it was planned against. A path of fewer than two points is a plan that does nothing.
        `to_box`: the frame the workspace box is in, seen from the poses' frame (the arm's base in the cell); None: the same frame."""
        self.id, self.kind, self.names, self.traj, self.scene = pid, kind, list(names), traj, scene
        self.made = time.time() if now is None else now
        self.qs, self.ts, self._poses = np.asarray(qs, float), np.asarray(ts, float), np.asarray(poses, float)
        self.noop = len(self.qs) < 2
        tcp = self._poses[:, :3, 3]
        self.issues = []
        boxed = tcp if to_box is None else tcp @ np.asarray(to_box)[:3, :3].T + np.asarray(to_box)[:3, 3]
        out = [i for i, p in enumerate(boxed) if not G.in_box(p, workspace)]
        if out and not self.noop:
            self.issues.append({"kind": "workspace", "severity": "error",
                                "message": f"the tool leaves the workspace box at {len(out)} of {len(tcp)} points "
                                           f"(first at t={self.ts[out[0]]:.2f}s, {tcp[out[0]].round(3).tolist()})"})
        v = np.linalg.norm(np.diff(tcp, axis=0), axis=1) / np.maximum(np.diff(self.ts), 1e-6) if not self.noop else np.zeros(0)
        self.peak = float(v.max()) if len(v) else 0.0
        if self.peak > max_tcp_speed:
            self.issues.append({"kind": "speed", "severity": "error",
                                "message": f"tool speed peaks at {self.peak:.2f} m/s (limit {max_tcp_speed}); plan again with a lower speed"})
        self.ok = not any(i["severity"] == "error" for i in self.issues)

    @property
    def duration(self):
        return 0.0 if self.noop else round(float(self.ts[-1]), 2)

    @property
    def end_tcp(self):
        return self._poses[-1, :3, 3].round(3).tolist()

    def json(self) -> dict:
        tcp = self._poses[:, :3, 3]
        return {"id": self.id, "kind": self.kind + (" (already there)" if self.noop else ""), "duration": self.duration,
                "n_points": 0 if self.noop else len(self.ts), "start_tcp": tcp[0].round(3).tolist(), "end_tcp": self.end_tcp,
                "min_z": round(float(tcp[:, 2].min()), 3), "peak_tcp_speed": round(self.peak, 3), "issues": self.issues, "ok": self.ok}

    def refusal(self, q: dict, scene, now, ttl, tolerance):
        """Why this plan may not run now, or None. `q`: the encoder angles now; `scene`: the scene version now."""
        if self.noop:
            return None
        if not self.ok:
            return f"plan {self.id} has errors and will not run: {[i['message'] for i in self.issues]}"
        if now - self.made > ttl:
            return f"plan {self.id} is older than {ttl} s; plan again"
        if scene != self.scene:
            return f"the scene changed after plan {self.id} was made (objects defined, forgotten, attached); plan again"
        dev = max(abs(q[n] - v) for n, v in zip(self.names, self.qs[0]))
        if dev > tolerance:
            return f"the arm has moved {dev:.3f} rad since plan {self.id} was made; plan again"
        return None

    def sample(self, n):
        """Indices of n points spread along the path."""
        return np.unique(np.linspace(0, len(self.qs) - 1, min(n, len(self.qs))).astype(int)) if len(self.qs) else []

    def poses(self, n=40):
        return [self._poses[i] for i in self.sample(n)]

    def waypoints(self, n=15):
        return [(float(self.ts[i]), self.qs[i]) for i in self.sample(n)]
