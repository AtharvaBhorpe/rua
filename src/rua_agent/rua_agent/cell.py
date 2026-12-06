"""The cell: several arms in one robot model (src/rua_cell), one harness per arm, and what spans the arms.

Each arm's Harness does for its arm what it does alone (harness.py). They share the ROS client, the scene model and the
table; each keeps its own cameras, calibration, plans, held object and planner (which sees the other arms where they are). Positions are in the cell frame: origin at the
centre of the board on the table, z up. The arms work at once: while one runs a path, the others plan around all of
it and execute refuses a plan that now crosses it (harness._motion, planner.reserve); the server serves the others
while one waits on its motion (rpc.unlocked).
"""

import contextlib
import itertools
import math
import time
from pathlib import Path

import numpy as np
import yaml
from .harness import Harness, _err
from .plan import Plan
from .ros_client import RosError
from .rpc import HarnessError, unlocked


class Cell:
    def __init__(self, cell_file, workdir=None, world=None, confirm=False):
        cfg = yaml.safe_load(Path(cell_file).read_text())
        self.arms = {}
        for name, a in cfg["arms"].items():   # each arm's base pose is read from the running robot model (Harness)
            first = next(iter(self.arms.values()), None)   # the first arm's harness makes what the others share
            self.arms[name] = Harness(a["config"], workdir=workdir, world=world, confirm=confirm, arm_name=name, prefix=a["prefix"], shared=first,
                                      overrides={**(a.get("overrides") or {}), "cell_area": cfg.get("area")})
        for h in self.arms.values():
            h.peers = list(self.arms.values())
            h.planner.peers = [o.planner for o in self.arms.values() if o is not h]   # each plans with the others as obstacles
        for h in self.arms.values():   # the first looks, once every arm is there to be masked out: before, the SO-101 folded
            h._perceive()              # at rest was seen by the D435 as two objects on its own base, kept "hidden" for good (6 Dec)
        first = next(iter(self.arms.values()))
        self.ros, self.workdir = first.ros, first.workdir
        self.plans, self._ids = {}, itertools.count(1)   # plans that move several arms
        self._maps = {}   # reach maps: (arm, step, z) -> reached points; (..., 'miss') -> missed ones
        self.reach = {n: cfg.get("reach", {}).get(n, [0.10, 0.36]) for n in self.arms}   # [nearest, farthest] on the table: handover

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

    def lidar(self, sound=None, pose=None, scan=False):
        """Shared LiDAR proximity reading for the cell; `sound` True / False: its alarm sounds on / off; `pose`, `scan`: see the arm's."""
        return next(iter(self.arms.values())).lidar(sound, pose, scan)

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

    def reach_map(self, arm, step=0.02, z=0.03):
        """Where `arm`'s tool reaches on the table: [[x, y], ...] on a grid of `step` metres, at height `z` above the table, from
        straight down to 30 degrees, inside its workspace and joint margin, obstacles aside. Worked out once and kept."""
        key = (arm, step, z)
        if key not in self._maps:
            from .scene import SceneMixin
            h = self.arms[arm]
            (x0, x1), (y0, y1) = SceneMixin._region(h)
            hit, miss = [], []
            grid = lambda lo, hi: np.arange(np.ceil(lo / step) * step, hi + 1e-9, step)   # one grid in the cell frame for every arm: their points meet  # noqa: E731
            for x in grid(x0, x1):
                for y in grid(y0, y1):
                    (hit if h.reaches([x, y, 0.0], lift=z) else miss).append([round(float(x), 3), round(float(y), 3)])
            self._maps[key], self._maps[key + ("miss",)] = hit, miss
        return self._maps[key]

    def handover(self, a, b):
        """Where `a` puts an object down for `b` to pick up: on the line between their bases, midway through the overlap of their
        reach rings (cell.yaml `reach`: nearest and farthest tool distance on the table), so neither works at its limit. Checked
        with one reach test per arm. {"pos", "yaw_deg" (from a's base to b's), "margin_m" (how far it is from the nearer ring edge)}."""
        for n in (a, b):
            if n not in self.arms:
                raise HarnessError(f"no arm '{n}'. Arms: {sorted(self.arms)}")
        (ia, oa), (ib, ob) = self.reach[a], self.reach[b]
        pa, pb = self.arms[a].T_wb[:2, 3], self.arms[b].T_wb[:2, 3]
        d = float(np.hypot(*(pb - pa)))
        lo, hi = max(ia, d - ob), min(oa, d - ib)   # distances from a, along the line, inside both rings
        if lo > hi:
            raise HarnessError(f"the reach of {a} and {b} do not overlap on the table: pass through a third arm, or move one closer "
                               "(cell.yaml `reach` gives each arm's ring)")
        # ponytail: one spot on the base line, not the deepest point of the whole lens; off the line only if this one is taken
        p = pa + (pb - pa) / d * (lo + hi) / 2
        for n in (a, b):
            if not self.arms[n].reaches([p[0], p[1], 0.0]):
                raise HarnessError(f"{n} does not reach the handover spot {np.round(p, 3).tolist()}: its ring in cell.yaml `reach` is too wide")
        return {"pos": [round(float(p[0]), 3), round(float(p[1]), 3), 0.0], "yaw_deg": round(float(np.degrees(np.arctan2(*(pb - pa)[::-1]))), 1),
                "margin_m": round((hi - lo) / 2, 3)}

    def stop(self):
        """Every arm, whichever is moving."""
        n = self.ros.stop()
        for h in self.arms.values():
            h._record("stop", n)
        return {"cancelled": n}

    # ------------------------------------------------------------------ several arms in one plan

    def _joint_goal(self, name, goal):
        """One arm's goal as joint angles (rad, every joint of the arm). A goal is a named pose, {"q": {joint: deg}} (joints not
        named stay) or a tool pose {"pos": [x, y, z], "pitch_deg", "yaw_deg", "quat"} as plan_pose takes it."""
        h = self.arms[name]
        try:
            if isinstance(goal, str):
                named = h.cfg["named_poses"]
                if goal not in named:
                    raise HarnessError(f"known poses: {sorted(named)}")
                return dict(zip(h.arm.joints, named[goal]))
            if isinstance(goal, dict) and "q" in goal:
                now = h.q_now()
                q = {j: now[j] for j in h.arm.joints}
                for j, deg in goal["q"].items():
                    if j not in h.arm.limits:
                        raise HarnessError(f"unknown joint '{j}'. Its joints: {h.arm.joints}")
                    lo, hi = h.arm.limits[j]
                    if not lo <= math.radians(deg) <= hi:
                        raise HarnessError(f"{j}={deg} deg is outside its limits [{math.degrees(lo):.1f}, {math.degrees(hi):.1f}]")
                    q[j] = math.radians(deg)
                return q
            if isinstance(goal, dict) and "pos" in goal:
                return h.solve_ik(goal["pos"], goal.get("pitch_deg", 90.0), goal.get("yaw_deg"), goal.get("quat"))
            raise HarnessError("a goal is a named pose, {'q': {joint: deg}} or {'pos': [x, y, z], 'pitch_deg': .., 'yaw_deg': ..}")
        except HarnessError as e:
            raise HarnessError(f"{name}: {e}") from None

    def plan_together(self, goals, speed=None):
        """One plan that moves several arms at once: `goals` {arm: goal}, a goal being a named pose, {"q": {joint: deg}} or a tool
        pose {"pos", "pitch_deg", "yaw_deg"}. Each arm's path is planned with the others standing at their start, the paths are
        run on one timeline, and every waypoint is checked with the arms where they are then. Planned in joint space (no
        straight tool lines); it is not reactive: if one arm falls behind, all stop. Run it with cell.execute.
        # ponytail: per-arm paths, checked together. Ceiling: refuses crossings where one arm must wait for another to
        # pass (a joint planner over all the arms would solve them); upgrade: one compiled model of the moving arms."""
        if len(goals) < 2 or not set(goals) <= set(self.arms):
            raise HarnessError(f"plan_together takes goals for two or more different arms of {sorted(self.arms)}; for one arm use its own plan calls")
        hs = [self.arms[n] for n in goals]
        q = {}
        for n, g in goals.items():
            q.update(self._joint_goal(n, g))
        now, joints = hs[0].q_now(), [j for h in hs for j in h.arm.joints]
        if max(abs(q[j] - now[j]) for j in q) < 1e-3:
            raise HarnessError("the arms are already there: nothing to plan")
        paths = []
        for h in hs:
            p, why = h.planner.plan(now, {**now, **q})
            if p is None:
                raise HarnessError(f"could not plan {' and '.join(goals)} together: {h.name}: {why}. One goal may put an arm in another's way: "
                                   "check each goal alone with that arm's plan call, or move them one after the other.")
            paths.append(p)
        n = max(len(p) for p in paths)   # on one timeline: each path resampled to n points, the columns side by side
        path = np.hstack([np.array([np.interp(np.linspace(0, 1, n), np.linspace(0, 1, len(p)), c) for c in p.T]).T for p in paths])
        for x in path:
            qx = {**now, **dict(zip(joints, x))}
            bad = [h.name for h in hs if not h.planner.valid(qx)[0]]
            if bad:
                raise HarnessError(f"could not plan {' and '.join(goals)} together: {', '.join(bad)} would hit another arm on the way. "
                                   "Move them one after the other.")
        traj = hs[0]._time_path(path, min(h._speed(speed) for h in hs), joints=joints)
        names, qs, ts = joints, np.array([x[1] for x in traj["points"]]), np.array([x[0] for x in traj["points"]])
        pid, kind = f"t{next(self._ids)}", "together: " + ", ".join(goals)
        parts = [Plan(pid, kind, names, qs, ts, [h.arm.pose(dict(zip(names, x))) for x in qs], h.cfg["workspace"], h.cfg["max_tcp_speed"],
                      h.scene_version, traj, to_box=h.T_bw) for h in hs]   # each arm's tool against its own box and speed cap
        p = parts[0]
        p.issues = [{**i, "message": f"{h.name}: {i['message']}"} for h, part in zip(hs, parts) for i in part.issues]
        p.ok, p.arms = all(part.ok for part in parts), list(goals)
        self.plans[pid] = p
        return {**p.json(), "arms": p.arms, "end_tcp": {h.name: part.end_tcp for h, part in zip(hs, parts)}}

    def execute(self, plan_id, look=True):
        """Run a plan made by plan_together. (An arm's own plan runs with that arm's execute.) `look=False`: no look after."""
        pid = plan_id["id"] if isinstance(plan_id, dict) else plan_id
        if pid not in self.plans:
            raise HarnessError(f"no plan '{pid}' for several arms (known: {sorted(self.plans)}); an arm's own plan runs with cell.<arm>.execute")
        p = self.plans[pid]
        hs = [self.arms[n] for n in p.arms]
        for h in hs:
            h._fresh()
        if hs[0]._lidar is not None:
            hs[0]._lidar.speed_scale()   # refuses while the lidar reads CRITICAL, as an arm's own execute does
        q = hs[0].q_now()
        why = p.refusal(q, hs[0].scene_version, time.time(), min(h.cfg["plan_ttl_s"] for h in hs), min(h.cfg["start_tolerance_rad"] for h in hs))
        if why:
            raise HarnessError(why)
        for t, x in p.waypoints():   # against the scene as it is now, every moving arm with the others where they stand or run
            qx = {**q, **dict(zip(p.names, map(float, x)))}
            ok, contacts = next(((False, c) for h in hs for o, c in [h.planner.valid(qx)] if not o), (True, []))
            if not ok:
                raise HarnessError(f"plan {p.id} now collides at t={t:.2f}s: {contacts[:3]}. Plan again.")
        hs[0]._ask(f"execute {p.id}: {p.kind}, {p.duration} s")
        del self.plans[p.id]
        try:
            with contextlib.ExitStack() as st:   # every arm's path reserved before the lock is given back
                for h in hs:
                    st.enter_context(h._motion([{j: float(x[p.names.index(j)]) for j in h.arm.joints} for x in p.qs]))
                st.enter_context(unlocked())
                code = self.ros.execute(p.traj, timeout=p.duration + 15, scale=hs[0]._lidar_scale)
        except RosError as e:
            raise HarnessError(str(e))
        for h in hs:
            h._record("execute", p.id, p.kind)
            if look:
                h._perceive()
        if code != 0:
            raise HarnessError(f"execution ended with {_err(code)} (stopped, or a controller fell behind: then every arm in the plan stops). Call observe() on each.")
        return {"done": True, "tcp": {h.name: h.arm.pose(h.q_now())[:3, 3].round(4).tolist() for h in hs}}

    # ------------------------------------------------------------------ the viewer
    def view_state(self, perceive=False, urdf=False):
        """What `rua view` draws, for the whole cell: every arm's joints, each camera once (a camera two arms share is shown
        through the first arm's calibration), the shared objects, the newest plan and grasp proposal of any arm, and per arm
        its workspace box in the cell frame, its jaws and what its scene camera sees of the table."""
        hs = list(self.arms.values())
        self._turn = (getattr(self, "_turn", -1) + 1) % len(hs)   # one arm looks per poll, in turn: three SAM 3 runs at once would stall the server
        topics, views = set(), {}
        for i, h in enumerate(hs):
            topic = lambda c: getattr(c.source, "topics", {}).get("rgb", id(c))  # noqa: E731
            mine = [n for n, c in h.cams.items() if topic(c) not in topics]
            topics |= {topic(c) for c in h.cams.values()}
            views[h.name] = h.view_state(perceive=perceive and i == self._turn, urdf=urdf and i == 0, only_cams=mine)
        v = views[hs[0].name]
        v["robot"], v["arms"] = "cell", []
        for h in hs[1:]:   # the other arms' own cameras, named after their arm
            for n, c in views[h.name]["cams"].items():
                v["cams"][f"{h.name}_{n}"] = c
            v["areas"].update(views[h.name]["areas"])
        plans = [x["plan"] for x in views.values() if x["plan"]]
        v["plan"] = max(plans, key=lambda p: p["made"]) if plans else None
        lead = self.arms[v["plan"]["arm"]] if v["plan"] else next((h for h in hs if h._grasp), hs[0])   # the arm that is being planned for
        v["grasp"], v["jaw_max"] = lead._grasp, lead.cfg["gripper"]["jaw_max_m"]
        v["tcp"], v["gripper"] = views[lead.name]["tcp"], views[lead.name]["gripper"]
        v["notes"] = [f"{a}: {n}" for a, x in views.items() for n in x["notes"]]
        v["last"] = max((x["last"] for x in views.values() if x["last"]), key=lambda l: float(l[0]), default=[])
        q = hs[0].q_now()
        for h in hs:
            v["q"].update({j: float(a) for j, a in h.arm.true(q).items() if j in h.arm.joints or j == h.gripper_joint})
            ws = h.cfg["workspace"]
            box = np.array([[x, y, 0.0, 1.0] for x, y in ((ws["x"][0], ws["y"][0]), (ws["x"][1], ws["y"][0]), (ws["x"][1], ws["y"][1]), (ws["x"][0], ws["y"][1]), (ws["x"][0], ws["y"][0]))]) @ h.T_wb.T
            v["arms"].append({"name": h.name, "base": h.T_wb[:2, 3].tolist(), "box": [[float(x), float(y), 0.001] for x, y, *_ in box], "tcp": h.arm.pose(q).tolist(),
                              "gripper": h._pct(q.get(h.gripper_joint, float("nan"))) / 100, "jaw_max": h.cfg["gripper"]["jaw_max_m"],
                              "held": h.scene.held and h.scene.held["id"]})
        v["reach"] = {k[0]: m for k, m in self._maps.items() if len(k) == 3}
        v["lidar"] = hs[0]._lidar.view() if hs[0]._lidar is not None else None   # the reach maps worked out so far (cell.reach_map)
        return v
