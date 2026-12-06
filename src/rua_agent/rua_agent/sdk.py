"""What the agent's kernel sees: `ep`, the robot and its scene, and `rh`, this module of helpers.

`ep`'s primitives run on the harness server (harness.py and scene.py say what each checks). Its
skills (move_to, nudge, pick, place, pick_verified, place_verified) are plain Python built from
those primitives, so the agent can read them, copy them and write better ones; they gain no extra
powers by living here. Names follow so101-amp. Metres, degrees, gripper in percent open.
"""

import numpy as np

from .rpc import CALLS, CELL_CALLS, HarnessError, Remote

PRIMITIVES = [n for n, how in CALLS.items() if how.split()[0] == "agent"]
NUDGE_MAX = 0.03


class Episode:
    def __init__(self, arm=None, remote=None):
        """`arm`: in a cell, the arm these calls are for (cell.orange is Episode("orange")); None: the server's one arm."""
        self._r, self._arm = remote, arm

    def connect(self, retries=60):
        self._r = Remote(retries=retries)
        return self

    def __getattr__(self, name):
        if name not in PRIMITIVES:
            raise AttributeError(f"ep has no '{name}'. Primitives: {PRIMITIVES}; skills: see rua_agent/sdk.py")
        if self._r is None:
            self.connect(retries=1)
        call = f"{self._arm}.{name}" if self._arm else name
        return lambda *a, **k: self._r.call(call, *a, **k)

    # ---------------------------------------------------------------- skills (plain Python)
    def tcp(self):
        return np.array(self.observe()["tcp"]["pos"])

    def obj(self, ref):
        """One object of the scene model, by id (or a dict that has an id)."""
        oid = ref["id"] if isinstance(ref, dict) else ref
        for o in self.objects():
            if o["id"] == oid:
                return o
        raise HarnessError(f"no object '{oid}'. Known: {[o['id'] for o in self.objects()]}")

    def find(self, label=None, color=None, state=None):
        """Objects whose label contains `label` / whose colour name is `color` / in that state."""
        return [o for o in self.objects() if (label is None or label in o["label"]) and (color is None or color_name(o["color"]) == color)
                and (state is None or o["state"] == state)]

    def move_to(self, pos, pitch_deg=90.0, yaw_deg=None, speed=None, line=False):
        """Plan and execute in one go. Prefer plan + preview + execute when you are unsure."""
        return self.execute((self.plan_line if line else self.plan_pose)(pos, pitch_deg=pitch_deg, yaw_deg=yaw_deg, speed=speed))

    def home(self, speed=None):
        return self.execute(self.plan_named("ready", speed=speed))

    def nudge(self, dx=0.0, dy=0.0, dz=0.0, speed=0.1):
        """Move the tool a few millimetres in a straight line, keeping its orientation (world frame, at most 3 cm)."""
        d = np.array([dx, dy, dz], float)
        if np.linalg.norm(d) > NUDGE_MAX:
            raise HarnessError(f"a nudge is at most {NUDGE_MAX * 100:.0f} cm; plan a move for more")
        t = self.observe()["tcp"]
        return self.execute(self.plan_line((np.array(t["pos"]) + d).tolist(), quat=t["quat"], speed=speed))

    def pick(self, ref, grasp=None, speed=None):
        """Pick with a planned grasp (default: grasps(ref)["best"]): to the hover pose, open, straight in, close, attach,
        straight back out. Look first: show(ep.annotate("scene", grasp=g, zoom=True)).
        Returns {"holding": bool, ...}: holding is False when the jaws closed on nothing."""
        o = self.obj(ref)
        g = grasp
        if g is None:
            r = self.grasps(o["id"])
            g = r["best"]
            if g is None:
                raise HarnessError(f"'{o['id']}': {r['message']}")
        self.execute(self.plan_pose(g["hover"], quat=g["quat"], speed=speed))
        self.gripper(g["open"])
        self.allow_touch(o["id"], True)
        self.execute(self.plan_line(g["pos"], quat=g["quat"], speed=speed))  # straight in along the approach
        r = self.gripper("close")
        if not r["stalled"]:  # the jaws met: nothing between them
            self.gripper("open")
            self.execute(self.plan_line(g["hover"], quat=g["quat"], speed=speed))
            return {"holding": False, "id": o["id"], "gripper": r, "grasp": g, "why": "the jaws closed fully: the object was not between them"}
        self.attach(o["id"])
        self.execute(self.plan_line(g["hover"], quat=g["quat"], speed=speed))
        return {"holding": True, "id": o["id"], "gripper": r, "grasp": g, "held": self.observe()["held"]}

    def place(self, pos, hover=0.05, speed=None, yaw_deg=None, pitch_deg=90.0):
        """Top-down place of the held object so its bottom rests at height pos[2] (default: the table)."""
        held = self.observe()["held"]
        if not held:
            raise HarnessError("not holding anything")
        pos = list(pos) + [0.0] * (3 - len(pos))
        # attach() stored the object's pose in the tool frame; for a top-down grasp its centre sits
        # T_rel[2,3] metres further along the approach axis (straight down) than the tool point.
        tool_z = pos[2] + held["size"][2] / 2 + float(np.array(held["T_rel"])[2, 3])
        above, at = [pos[0], pos[1], tool_z + hover], [pos[0], pos[1], tool_z + 0.003]
        self.execute(self.plan_pose(above, pitch_deg=pitch_deg, yaw_deg=yaw_deg, speed=speed))
        self.execute(self.plan_line(at, pitch_deg=pitch_deg, speed=speed))
        self.gripper("open")
        placed = self.detach()
        self.execute(self.plan_line(above, pitch_deg=pitch_deg, speed=speed))
        return placed

    def twist(self, turns, speed=None, open_pct=60):
        """Turn what the jaws hold about the tool's axis by `turns` (+ and - are the two ways round): screwing a nut or a cap.
        The last joint turns as far as its limits allow, the jaws open, it turns back, the jaws close again, until the turns
        are done. The part must stay where it is when the jaws let go (on its thread): it is detached from the model first.
        Nothing here feels torque: "tight" is your call (a number of turns, or look). Returns {"turned_deg", "regrasps",
        "lost": the jaws closed on nothing after a stroke}."""
        o = self.observe()
        j = list(o["q"])[-1]
        lo, hi = o["joint_limits"][j][0] + 5, o["joint_limits"][j][1] - 5
        left, sign, regrasps, lost = turns * 360.0, (1 if turns > 0 else -1), 0, False
        if o.get("held"):
            self.detach()
        while abs(left) > 0.5:
            now = self.observe()["q"][j]
            room = hi - now if sign > 0 else now - lo
            if room < 5:   # out of travel: let go, wind back, take hold again
                self.gripper(open_pct)
                self.execute(self.plan_joints({j: lo if sign > 0 else hi}, speed))
                if not self.gripper("close")["stalled"]:
                    lost = True
                    break
                regrasps += 1
                continue
            step = sign * min(abs(left), room)
            self.execute(self.plan_joints({j: now + step}, speed))
            left -= step
        return {"turned_deg": turns * 360.0 - left, "regrasps": regrasps, "lost": lost, "joint": j}

    def pick_verified(self, ref, max_tries=2, **kw):
        """pick(), then check: the jaws stopped on something, and after the lift the object is no longer seen
        where it stood. On a miss, look again and retry with the re-measured pose."""
        oid = ref["id"] if isinstance(ref, dict) else ref
        tries = []
        for _ in range(max_tries):
            before = np.array(self.obj(oid)["obb"]["center"][:2])
            r = self.pick(oid, **kw)
            if r["holding"]:
                self.reperceive()
                left = [o["id"] for o in self.objects() if o["id"] != oid and o["source"] == "perception" and o["state"] == "visible"
                        and np.hypot(*(np.array(o["obb"]["center"][:2]) - before)) < 0.02]
                still = self.gripper("close")["stalled"]  # squeezing again: something must still be between the jaws
                if still and not left:
                    return {"ok": True, "id": oid, "tries": tries + [r]}
                self.gripper("open")
                self.detach()
                r = {**r, "holding": False, "why": "it slipped out during the lift" if not still else f"something is still seen where it stood ({left})"}
            tries.append(r)
            self.reperceive()
        return {"ok": False, "id": oid, "tries": tries}

    def place_verified(self, pos, tol_m=0.015, **kw):
        """place(), then look: the object must be seen within tol_m of where it was meant to go."""
        placed = self.place(pos, **kw)
        self.home()
        self.reperceive()
        o = self.obj(placed["id"])
        err = float(np.hypot(*(np.array(o["obb"]["center"][:2]) - np.array(pos[:2]))))
        return {"ok": err <= tol_m and o["state"] == "visible", "id": o["id"], "error_m": round(err, 4), "state": o["state"], "object": o}


# ---------------------------------------------------------------- helpers
class Cell:
    """The cell: `cell.orange`, `cell.black`, `cell.so101` are each an arm with every `ep` call and skill; what spans the
    arms is here (`describe`, `objects`, `who_reaches`, `handover`, `stop`, and `plan_together` with `execute` to move
    several arms in one plan). All positions are in the cell frame: origin at the centre
    of the board on the table, z up."""

    def __init__(self, remote, arms):
        self._r, self.arm_names = remote, list(arms)
        for a in arms:
            setattr(self, a, Episode(a, remote))

    def __getattr__(self, name):
        if name not in CELL_CALLS:
            raise AttributeError(f"cell has no '{name}'. Its calls: {list(CELL_CALLS)}; arms: {self.arm_names} (each has the calls of ep)")
        return lambda *a, **k: self._r.call(name, *a, **k)

    # ---------------------------------------------------------------- skills across arms (plain Python: read, copy, improve)
    def pass_object(self, ref, to, pick=True, **kw):
        """Bring an object to the arm `to`: if it is out of that arm's reach, an arm that reaches it puts it down at
        cell.handover(...) and goes home, then `to` looks and picks it up (`pick=False`: leaves it standing there).
        One arm moves at a time; the object is put down and picked up, not handed over in the air.
        Returns {"holding", "by", "from", "at"}."""
        who = self.who_reaches(ref)
        if not who:
            raise HarnessError(f"no arm reaches {ref}: it is outside every arm's workspace (cell.describe() shows them)")
        if to in who:
            return {"holding": bool(pick and getattr(self, to).pick_verified(ref, **kw)["ok"]), "by": to, "from": to, "at": None}
        src = who[0]
        a, b = getattr(self, src), getattr(self, to)
        spot = self.handover(src, to)
        r = a.pick_verified(ref, **kw)
        if not r["ok"]:   # pick_verified's answer ("holding" is pick's): it raised KeyError here on the real cell (6 Dec)
            raise HarnessError(f"{src} could not pick {ref}: {r['tries'][-1].get('why', r) if r.get('tries') else r}")
        a.place(spot["pos"])
        try:   # one motion: the giver leaves while the taker comes over the object (a move's time saved; motion is the slow part)
            g = b.grasps(ref)["best"]
            over = {"pos": g["hover"], "pitch_deg": g["pitch"], "yaw_deg": g["yaw_deg"]}   # TypeError: no grasp
            p = self.plan_together({src: "ready", to: over})
            self.execute(p["id"])
        except (HarnessError, TypeError):   # no grasp yet, or no path for both at once: one after the other
            a.home()      # out of the other arm's way
        b.reperceive()    # the other arm finds it where it stands now, through its own camera
        return {"holding": bool(pick and b.pick_verified(ref, **kw)["ok"]), "by": to, "from": src, "at": spot["pos"]}

    def find(self, words):
        """Objects that fit a description in words, looked for through every arm's camera: {arm: [objects]} for the arms that found any."""
        found = {a: getattr(self, a).look_for(words) for a in self.arm_names}
        return {a: objs for a, objs in found.items() if objs}


def connect(retries=60) -> Episode:
    return Episode().connect(retries)


def color_name(rgb) -> str:
    from .perception.boxes import colour_name
    return colour_name(np.array(rgb[::-1], float))


def top_down_yaw(o) -> float:
    """Jaw yaw (deg) that closes across an object's narrow side."""
    return o["obb"]["yaw_deg"] + 90.0
