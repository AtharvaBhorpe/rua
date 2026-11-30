"""`rh`: the robot SDK as the agent's kernel sees it.

Primitives run on the harness server (see harness.py for what each checks). The skills below
(move_to, pick, place) are plain Python built from those primitives, so the agent can read
them, copy them and write better ones; they gain no extra powers by living here.
"""

import math

import numpy as np

from .rpc import Remote


class HarnessError(Exception):
    pass


_r = None


def connect(retries=60):
    global _r
    _r = Remote(retries=retries)
    return _r


def _remote():
    if _r is None:
        connect(retries=1)
    return _r


# ---------------------------------------------------------------- primitives (server side)
def observe():                          return _remote().observe()
def objects():                          return _remote().list_objects()
def add_object(id, **kw):               return _remote().add_object(id, **kw)
def remove_object(id):                  return _remote().remove_object(id)
def allow_touch(id, allowed=True):      return _remote().allow_touch(id, allowed)
def attach(id):                         return _remote().attach(id)
def detach():                           return _remote().detach()
def solve_ik(pos, **kw):                return _remote().solve_ik(list(pos), **kw)
def plan_pose(pos, **kw):               return _remote().plan_pose(list(pos), **kw)
def plan_line(pos, **kw):               return _remote().plan_line(list(pos), **kw)
def plan_joints(q, **kw):               return _remote().plan_joints(q, **kw)
def plan_named(name, **kw):             return _remote().plan_named(name, **kw)
def preview(plan, path=None):           return _remote().preview(plan, path)
def execute(plan):                      return _remote().execute(plan)
def gripper(position="open", duration=1.0): return _remote().gripper(position, duration)
def stop():                             return _remote().stop()


# ---------------------------------------------------------------- skills (plain Python)
def tcp():
    return np.array(observe()["tcp"]["pos"])


def move_to(pos, pitch_deg=90.0, yaw_deg=None, speed=None, line=False):
    """Plan and execute in one go. Prefer plan + preview + execute when you are unsure."""
    p = (plan_line if line else plan_pose)(pos, pitch_deg=pitch_deg, yaw_deg=yaw_deg, speed=speed)
    return execute(p)


def home(speed=None):
    return execute(plan_named("ready", speed=speed))


def obj(id):
    for o in objects():
        if o["id"] == id:
            return o
    raise HarnessError(f"no object '{id}'")


def grasp_yaw(o):
    """Jaw yaw (deg) that closes across the object's narrow side."""
    y = o.get("yaw_deg", 0.0)
    return y if o["size"][0] <= o["size"][1] else y + 90.0


def pick(id, hover=0.05, grasp_height=None, speed=None, pitch_deg=90.0):
    """Top-down pick: hover above, open, descend in a straight line, close, attach, lift.
    grasp_height: tool height above the object's bottom (default: 60% of its height, at most 2.5 cm)."""
    o = obj(id)
    c = np.array(o["center"], float)
    bottom = c[2] - o["size"][2] / 2
    gh = grasp_height if grasp_height is not None else min(0.6 * o["size"][2], 0.025)
    yaw = grasp_yaw(o)
    above = [c[0], c[1], bottom + o["size"][2] + hover]
    at = [c[0], c[1], bottom + gh]
    execute(plan_pose(above, pitch_deg=pitch_deg, yaw_deg=yaw, speed=speed))
    gripper("open")
    allow_touch(id, True)
    # straight down and back up, keeping whatever jaw orientation the arm reached at the hover
    execute(plan_line(at, pitch_deg=pitch_deg, speed=speed))
    gripper("close")
    attach(id)
    execute(plan_line(above, pitch_deg=pitch_deg, speed=speed))
    return observe()["held"]


def place(pos, hover=0.05, speed=None, yaw_deg=None, pitch_deg=90.0):
    """Top-down place of the held object so its bottom rests at height pos[2] (default: the table)."""
    held = observe()["held"]
    if not held:
        raise HarnessError("not holding anything")
    pos = list(pos) + [0.0] * (3 - len(pos))
    # attach() stored the object's pose in the tool frame; for a top-down grasp its centre sits
    # T_rel[2,3] metres further along the approach axis (straight down) than the tool point.
    d = float(np.array(held["T_rel"])[2, 3])
    tool_z = pos[2] + held["size"][2] / 2 + d
    above = [pos[0], pos[1], tool_z + hover]
    at = [pos[0], pos[1], tool_z + 0.003]
    execute(plan_pose(above, pitch_deg=pitch_deg, yaw_deg=yaw_deg, speed=speed))
    execute(plan_line(at, pitch_deg=pitch_deg, speed=speed))
    gripper("open")
    placed = detach()
    execute(plan_line(above, pitch_deg=pitch_deg, speed=speed))
    return placed
