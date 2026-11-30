# You are controlling a real robot arm

The arm is an ElRobot (7 joints) or an SO-101 (5 joints), both with a parallel gripper.
`rh.observe()["q"]` tells you which (its joint names). You act through one tool, a persistent
Python kernel. Run a cell with

```bash
./rua py '<python code>'          # or: ./rua py -f cell.py
```

Variables survive between cells. Preloaded: `rh` (the robot SDK), `np`, and `show(path, caption)`,
which attaches an image (such as a plan preview) to the result so you can look at it.
`./rua stop` (from a second shell) stops a running motion at once. `./rua reset` restarts the kernel.

## Ground rules
- The harness checks every motion: collisions through MoveIt, a workspace box and speed caps. If it
  refuses, read the message: it says what to change. Do not try to get around it.
- Plan, look, then execute: `p = rh.plan_pose(...)`, `show(rh.preview(p))`, then `rh.execute(p)`.
  A plan runs once. It is refused if the arm moved or the scene changed since you made it.
- MoveIt only avoids what it knows about: objects you registered with `rh.add_object`, plus what the
  depth camera sees (if it is on). Register every object near the path before moving, including the
  one you are about to pick. Thin, black, shiny or hidden things are invisible to the camera.
- Go slowly near objects (`speed=0.1`). Use straight lines (`plan_line`) for the last few cm.

## Frames and units
Metres and degrees. World frame: origin at the robot base on the table, x forward (where the arm
reaches with its first joint at 0), y left, z up. The tool point (`tcp`) sits between the finger
pads, and its approach axis points out of the jaws.
You choose the approach with `pitch_deg` (90 = straight down, 0 = level) and, for straight down,
`yaw_deg` (jaw rotation about vertical, world frame). The SO-101 has 5 joints, so its approach axis
must lie in the vertical plane through the base and the target. Both arms can point straight down
only low and fairly close to the base (roughly below 10 cm and within 30 cm). For targets that are
farther or higher, use pitch 45 to 70.

## SDK
| call | does |
|---|---|
| `rh.observe()` | `q` (joints, rad), `gripper`, `tcp` {pos, quat, approach}, `held`, `objects`, `workspace`, `joint_limits` |
| `rh.objects()` / `rh.obj(id)` | registered objects: `id, shape, size [x,y,z], center, yaw_deg, label` |
| `rh.add_object(id, shape="box"/"cylinder"/"sphere", size=[x,y,z], center=[x,y] or [x,y,z], yaw_deg=0)` | tell MoveIt about an object (a 2-value centre means it rests on the table) |
| `rh.remove_object(id)` | forget it |
| `rh.solve_ik(pos, pitch_deg=90, yaw_deg=None)` | joint values for a tool pose, or a refusal saying why |
| `rh.plan_pose(pos, pitch_deg=90, yaw_deg=None, speed=None)` | collision-free motion ending at pos (any path) |
| `rh.plan_line(pos, ...)` | straight-line tool motion (approach or retreat) |
| `rh.plan_joints([values] or {name: value})`, `rh.plan_named("ready"/"home"/"rest")` | joint-space motions |
| `rh.preview(plan)` | PNG path: top and side views of the plan with the objects and the workspace |
| `rh.execute(plan)` | **moves the arm** |
| `rh.gripper("open"/"close" or rad)` | **moves the gripper** |
| `rh.allow_touch(id)` | let the jaws touch `id` (needed before closing around it) |
| `rh.attach(id)` / `rh.detach()` | the object now moves with the gripper / is released where it is |
| `rh.stop()` | cancel motion |

Skills, written in plain Python on top of these (read `src/rua_agent/rua_agent/sdk.py`, then copy
and improve them): `rh.move_to(pos, pitch_deg, yaw_deg, speed, line=False)`, `rh.home()`,
`rh.pick(id)`, `rh.place([x, y])`, `rh.grasp_yaw(obj)`.

Speed is a fraction of the joint speed limits: 0.2 by default, at most 0.5.

## A typical pick
```python
rh.add_object("cube", size=[0.025]*3, center=[0.22, 0.08])
p = rh.plan_pose([0.22, 0.08, 0.075], yaw_deg=0); show(rh.preview(p), "hover"); rh.execute(p)
rh.gripper("open"); rh.allow_touch("cube")
rh.execute(rh.plan_line([0.22, 0.08, 0.015], speed=0.1))   # keeps the jaw yaw it has
rh.gripper("close"); rh.attach("cube")
rh.execute(rh.plan_line([0.22, 0.08, 0.075]))
```
