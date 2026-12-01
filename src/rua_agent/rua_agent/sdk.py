"""What the agent's kernel sees: `ep`, the robot and its scene, and `rh`, this module of helpers.

`ep`'s primitives run on the harness server (harness.py and scene.py say what each checks). Its
skills (move_to, nudge, pick, place, pick_verified, place_verified) are plain Python built from
those primitives, so the agent can read them, copy them and write better ones; they gain no extra
powers by living here. Names follow so101-amp. Metres, degrees, gripper in percent open.
"""

import math

import numpy as np

from .rpc import Remote

PRIMITIVES = ["observe", "objects", "reperceive", "segment", "define_object", "forget_object", "rgb", "depth", "height_map", "camera", "view",
              "allow_touch", "attach", "detach", "ik", "plan_pose", "plan_joints", "plan_named", "plan_line", "preview", "execute", "gripper",
              "stop", "sim_setup", "sim_truth"]
NUDGE_MAX = 0.03


class HarnessError(Exception):
    pass


class Episode:
    def __init__(self):
        self._r = None

    def connect(self, retries=60):
        self._r = Remote(retries=retries)
        return self

    def __getattr__(self, name):
        if name not in PRIMITIVES:
            raise AttributeError(f"ep has no '{name}'. Primitives: {PRIMITIVES}; skills: see rua_agent/sdk.py")
        if self._r is None:
            self.connect(retries=1)
        return getattr(self._r, name)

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

    def _line(self, pos, pitch_deg, speed):
        """A straight line that tolerates the scene model being re-measured between plan and execute."""
        return self.execute(self.plan_line(pos, pitch_deg=pitch_deg, speed=speed))

    def pick(self, ref, hover=0.05, grasp_height=None, speed=None, pitch_deg=90.0):
        """Top-down pick: hover above, open, descend in a straight line, close, attach, lift.
        grasp_height: tool height above the object's bottom (default: 60% of its height, at most 2.5 cm).
        Returns {"holding": bool, ...}: holding is False when the jaws closed on nothing."""
        o = self.obj(ref)
        c, (l, w, h), yaw = np.array(o["obb"]["center"]), o["obb"]["size"], o["obb"]["yaw_deg"]
        if w > self.observe()["jaw_max_m"] - 0.004:
            raise HarnessError(f"'{o['id']}' is {w * 100:.1f} cm across its narrow side: too wide for the jaws")
        bottom = c[2] - h / 2
        gh = grasp_height if grasp_height is not None else min(0.6 * h, 0.025)
        at, err = [c[0], c[1], bottom + gh], None
        for hv in (hover, 0.035, 0.025):  # straight down only reaches low and close in: hover lower before giving up
            above = [c[0], c[1], bottom + h + hv]
            try:
                plan = self.plan_pose(above, pitch_deg=pitch_deg, yaw_deg=yaw + 90.0, speed=speed)  # jaws close across the narrow side
                break
            except HarnessError as e:
                err = e
        else:
            raise err
        self.execute(plan)
        self.gripper("open")
        self.allow_touch(o["id"], True)
        self._line(at, pitch_deg, speed)  # straight down, keeping the jaw orientation reached at the hover
        g = self.gripper("close")
        if not g["stalled"]:  # the jaws met: nothing between them
            self.gripper("open")
            self._line(above, pitch_deg, speed)
            return {"holding": False, "id": o["id"], "gripper": g, "why": "the jaws closed fully: the object was not between them"}
        self.attach(o["id"])
        self._line(above, pitch_deg, speed)
        return {"holding": True, "id": o["id"], "gripper": g, "held": self.observe()["held"]}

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
        self._line(at, pitch_deg, speed)
        self.gripper("open")
        placed = self.detach()
        self._line(above, pitch_deg, speed)
        return placed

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
def connect(retries=60) -> Episode:
    return Episode().connect(retries)


def color_name(rgb) -> str:
    from .perception.boxes import colour_name
    return colour_name(np.array(rgb[::-1], float))


def top_down_yaw(o) -> float:
    """Jaw yaw (deg) that closes across an object's narrow side."""
    return o["obb"]["yaw_deg"] + 90.0


def footprint(o) -> np.ndarray:
    """The four corners of an object's box on the table (x, y)."""
    c, (l, w, _), y = o["obb"]["center"], o["obb"]["size"], math.radians(o["obb"]["yaw_deg"])
    R = np.array([[math.cos(y), -math.sin(y)], [math.sin(y), math.cos(y)]])
    return np.array([[-l, -w], [l, -w], [l, w], [-l, w]]) / 2 @ R.T + c[:2]
