"""The scene model's state and its rules, without ROS: every object the harness believes is on the table,
which one is in the jaws, which the gripper may touch, and what the planner's copy lacks.

Objects come from perception (`update`, one look) and from the agent (`add`); `forget` takes one out
for good. Ids persist across looks: a new detection takes the id of the nearest known object of the
same colour (Hungarian matching on distance plus colour difference). An object the camera cannot see
(behind the arm, out of the picture) stays in the model where it was last measured; one that is gone
from a place the camera does see is forgotten after `MISS_LOOKS` looks.

`changes()` answers what the planner's copy lacks as plain data; the harness sends it (scene.py).
"""

import math
import time

import numpy as np
from scipy.optimize import linear_sum_assignment

from .perception.boxes import Obj, colour_name
from .rpc import HarnessError

KEEP_S = 3.0  # something gone from where the camera could see it is forgotten after this long ...
MISS_LOOKS = 3  # ... and this many looks in a row without it (looks happen around motions, not on a clock)
STILL_M = 0.006  # a detection this close to the known box, and this close in size, is the same box unmoved
BLEND = 0.3  # the weight of the new measurement then
MOVED_M, MOVED_DEG = 0.004, 4.0  # the planner's copy of an object is replaced when the model's has changed by this much


def _wrap90(a):
    return (a + 90.0) % 180.0 - 90.0


def stands_on(xy, bottom_z, others):
    """What a thing let go at `xy` with its underside at `bottom_z` comes to rest on: the highest of `others`
    ((thing, xy, size, top_z)) that it is over and whose top is at most 2 cm above that underside. None: the table.
    The practice world drops boxes by the same rule."""
    under = [(top, t) for t, uxy, size, top in others if np.hypot(*(np.asarray(uxy) - xy)) < max(size[:2]) / 2 and top <= bottom_z + 0.02]
    return max(under, key=lambda u: u[0])[1] if under else None


class SceneModel:
    def __init__(self):
        self.objects: dict[str, Obj] = {}  # perceived
        self.agent: dict[str, Obj] = {}  # agent-defined objects: never replaced by perception
        self.forgotten: list[tuple[np.ndarray, float]] = []  # (xy, radius) places perception must not re-add
        self.n = 0
        self.notes: list[str] = []
        # per arm (None: the one arm of a single-arm harness; in the cell each arm looks through an ArmScene):
        self.holds = {}  # arm -> {"id", "T_rel" (the object in the tool's frame), "size", "shape"} while something is attached
        self.touches = {None: set()}  # arm -> ids its gripper may touch
        self.version = 0  # counts changes a plan must not outlive (harness.scene_version)
        self.mirrored = {}  # id -> (centre, size, yaw, shape) as the planner has it

    def clear(self):
        """Forget every object (a new calibration or practice layout). What is held, may be touched and is in
        the planner stays, so the next `changes()` removes from the planner what is gone."""
        self.objects, self.agent, self.forgotten, self.n, self.notes = {}, {}, [], 0, []

    def new_id(self) -> str:
        self.n += 1
        return f"obj{self.n}"

    def all(self) -> list[Obj]:
        return list(self.objects.values()) + list(self.agent.values())

    def get(self, oid: str) -> Obj | None:
        return self.objects.get(oid) or self.agent.get(oid)

    def obj(self, ref) -> Obj:
        """The object for an id or an object dict; refused when the model has none."""
        oid = ref["id"] if isinstance(ref, dict) else str(ref)
        o = self.get(oid)
        if o is None:
            raise HarnessError(f"unknown object {oid!r}: call objects() and find it again by position, size or colour ({[x.id for x in self.all()]})")
        return o

    @property
    def held(self):
        return self.holds.get(None)

    @property
    def touch(self):
        return self.touches[None]

    def _held_ids(self):
        """What any arm holds: the planner's attached objects, not the table's."""
        return {h["id"] for h in self.holds.values()}

    # ------------------------------------------------------------------ what perception sees
    def update(self, dets: list[Obj], now: float | None = None, unseen=lambda o: False) -> None:
        """One look's detections. `unseen(o)`: the camera cannot see where `o` is (behind the arm, out of view),
        so not finding it there is no reason to forget it."""
        now = time.time() if now is None else now  # the robot's clock: simulated time in the simulator
        held = self._held_ids()
        for o in self.objects.values():
            if o.id not in held and unseen(o):
                o.seen_t = now
        dets = [d for d in dets if not any(np.hypot(*(d.center[:2] - xy)) < r for xy, r in self.forgotten)]
        # an agent object suppresses a perceived one that is the same thing (same place, about as tall and as long),
        # not something standing on it: a cube put on a flat mat the agent defined must still be seen
        dets = [d for d in dets if not any(np.hypot(*(d.center[:2] - a.center[:2])) < max(a.size[:2]) * 0.6 and abs(d.top_z - a.top_z) < 0.01
                                           and abs(max(d.size[:2]) - max(a.size[:2])) < 0.025 for a in self.agent.values())]  # fmt: skip
        known = [o for o in self.objects.values() if o.id not in held]
        if known and dets:
            cost = np.array([[np.hypot(*(o.center[:2] - d.center[:2])) + (0.0 if colour_name(o.color[::-1]) == colour_name(d.color[::-1]) else 0.08)
                              for d in dets] for o in known])  # fmt: skip
            rows, cols = linear_sum_assignment(cost)
            pairs = [(r, c) for r, c in zip(rows, cols) if cost[r, c] < 0.12]
        else:
            pairs = []
        matched_d = set()
        for r, c in pairs:
            o, d = known[r], dets[c]
            matched_d.add(c)
            if d.occluded:  # the arm hides part of it: keep what was measured whole
                o.state, o.seen_t = "hidden", now
                continue
            if d.keep_pose and np.hypot(*(o.center[:2] - d.center[:2])) < 0.04:  # something stands on it: its own top is hidden
                o.state, o.seen_t = "visible", now
                continue
            d.id, d.seen_t, d.on = o.id, now, (o.on if np.hypot(*(o.center[:2] - d.center[:2])) < 0.03 else None)
            d.shape, d.kind = o.shape, o.kind
            dyaw = (d.yaw_deg - o.yaw_deg + 90) % 180 - 90
            if np.hypot(*(o.center[:2] - d.center[:2])) < STILL_M and np.abs(d.size - o.size).max() < STILL_M and abs(dyaw) < 10:
                # it has not moved: average with what was measured before, so a still object's box settles instead of jittering
                d.center, d.size = (1 - BLEND) * o.center + BLEND * d.center, (1 - BLEND) * o.size + BLEND * d.size
                d.yaw_deg, d.bottom_z = o.yaw_deg + BLEND * dyaw, (1 - BLEND) * o.bottom_z + BLEND * d.bottom_z
            self.objects[o.id] = d
        for c, d in enumerate(dets):
            if c not in matched_d and not d.occluded:
                d.id, d.seen_t = self.new_id(), now
                self.objects[d.id] = d
        seen = {d.id for d in dets if d.id and not d.occluded} | {known[r].id for r, c in pairs}
        for oid in list(self.objects):
            o = self.objects[oid]
            if oid in seen or oid in held:
                o.misses = 0
                continue
            o.state = "hidden"
            if o.seen_t >= now:  # the caller knows the camera cannot see its place now (behind the arm, out of view)
                continue
            o.misses += 1  # its place was in view and nothing was there
            if o.misses >= MISS_LOOKS and now - o.seen_t > KEEP_S:
                del self.objects[oid]
        for o in self.objects.values():
            if o.state == "hidden" and not o.note:
                o.note = "not seen in the last look: kept where it was last measured"

    # ------------------------------------------------------------------ what the agent says
    def add(self, a: Obj) -> None:
        """An agent's object. It stands for what perception had at that place, which goes."""
        for o in list(self.objects.values()):
            if np.hypot(*(o.center[:2] - a.center[:2])) < max(a.size[:2]) * 0.6 and abs(o.top_z - a.top_z) < 0.015 and o.id not in self._held_ids():
                del self.objects[o.id]
        self.agent[a.id] = a

    def forget(self, ref, block=True) -> None:
        """Take an object out; perception will not add a perceived one again at that place (unless `block` is False)."""
        o = self.obj(ref)
        if o.id in self._held_ids():
            raise HarnessError(f"'{o.id}' is in the jaws: open the gripper and detach() first")
        self.objects.pop(o.id, None)
        self.agent.pop(o.id, None)
        if block and o.source == "perception":
            self.forgotten.append((o.center[:2].copy(), max(0.015, max(o.size[:2]) * 0.6)))

    def allow_touch(self, oid: str, allowed: bool, arm=None) -> None:
        t = self.touches.setdefault(arm, set())
        (t.add if allowed else t.discard)(oid)

    # ------------------------------------------------------------------ the jaws
    def attach(self, o: Obj, T_rel, arm=None) -> None:
        """`o` is in the jaws, at `T_rel` in the tool's frame. The planner takes its world copy away when it attaches it."""
        self.mirrored.pop(o.id, None)
        self.holds[arm] = {"id": o.id, "T_rel": T_rel.round(5).tolist(), "size": [float(v) for v in o.size], "shape": o.shape}
        o.state, o.on = "held", None

    def carry(self, T_tcp, arm=None) -> Obj | None:
        """Move the object `arm` holds with its tool at `T_tcp`; returns it (None when nothing the model knows is held)."""
        held = self.holds.get(arm)
        o = self.get(held["id"]) if held else None
        if o is not None:
            T = T_tcp @ np.array(held["T_rel"])
            o.center, o.bottom_z = T[:3, 3].copy(), float(T[2, 3] - o.size[2] / 2)
            o.yaw_deg, o.state = _wrap90(math.degrees(math.atan2(T[1, 0], T[0, 0]))), "held"
        return o

    def detach(self, T_tcp, table_z: float, arm=None) -> Obj:
        """Let go of the held object with the tool at `T_tcp`: it stands where it is, on what is under it or on the table
        (table_z None: it stays in the air, where another arm's jaws hold it)."""
        o = self.carry(T_tcp, arm)
        top = None if table_z is None else stands_on(o.center[:2], o.bottom_z, [(u, u.center[:2], u.size, u.top_z) for u in self.all() if u.id != o.id])
        o.on, o.bottom_z = (top.id, top.top_z) if top is not None else (None, o.bottom_z if table_z is None else table_z)
        o.center[2] = o.bottom_z + o.size[2] / 2
        o.state, o.seen_t, o.misses = "visible", time.time(), 0
        del self.holds[arm]
        return o

    # ------------------------------------------------------------------ the planner's copy
    def changes(self) -> tuple[list[str], list[Obj]]:
        """What the planner's copy lacks since the last call: (ids to remove, objects to add or replace). An object is
        reported again only when it has moved or changed size by `MOVED_M` or turned by `MOVED_DEG`. The held
        object is the planner's attached one, not part of this."""
        want = {o.id: o for o in self.all() if o.id not in self._held_ids()}
        gone = [i for i in self.mirrored if i not in want]
        for i in gone:
            del self.mirrored[i]
            for t in self.touches.values():
                t.discard(i)
        changed = []
        for i, o in want.items():
            sig = (np.array([o.center[0], o.center[1], o.bottom_z]), np.array(o.size, float), float(o.yaw_deg), o.shape)
            old = self.mirrored.get(i)
            if old is None or np.abs(sig[0] - old[0]).max() > MOVED_M or np.abs(sig[1] - old[1]).max() > MOVED_M or abs(_wrap90(sig[2] - old[2])) > MOVED_DEG or sig[3] != old[3]:
                changed.append(o)
                self.mirrored[i] = sig
        return gone, changed


class ArmScene:
    """One arm's view of a scene model that several arms share (the cell): the objects are everyone's, what this arm
    holds and may touch is its own. Everything else is the model's."""

    def __init__(self, model: SceneModel, arm: str):
        self.__dict__.update(model=model, arm=arm)
        model.touches.setdefault(arm, set())

    held = property(lambda self: self.model.holds.get(self.arm))
    touch = property(lambda self: self.model.touches[self.arm])

    def allow_touch(self, oid, allowed):
        self.model.allow_touch(oid, allowed, self.arm)

    def attach(self, o, T_rel):
        self.model.attach(o, T_rel, self.arm)

    def carry(self, T_tcp):
        return self.model.carry(T_tcp, self.arm)

    def detach(self, T_tcp, table_z):
        return self.model.detach(T_tcp, table_z, self.arm)

    def __getattr__(self, name):
        return getattr(self.model, name)

    def __setattr__(self, name, value):   # notes, version
        setattr(self.model, name, value)
