---
name: recover
description: What to do when the harness refuses a call, a motion stops part way, a grasp closes on nothing, or the scene model is wrong. Use it when a call raises HarnessError or the result is not what you meant.
---

Read the message first: each one says what to change. Never send the same numbers again. Find the line
that matches, below.

- **`execution ended with CONTROL_FAILED`**: the arm stopped short. `observe()` for where it is, and
  `annotate("scene")` and `annotate("overhead")` to look. If something is in the way, back out the way you came,
  slowly. If not, plan again from where it is. Twice the same: stop and tell the operator; a joint may not be
  taking commands (the bridge's log says "Not written"). On 5 Dec this was the orange's wrist roll sagging under
  a held cube: fixed in the bridge since; if it comes back, report it, do not work around it.
- **`straight line blocked after N% of the way ... cannot keep that orientation`**: the edge of the reach for
  that tilt. A lift out of a grasp: lift less high (2-4 cm is enough to clear the table), or plan a free
  `plan_pose` from where the arm stopped. An approach: tilt less (pitch 60-70, not 90) or work closer to the
  base. Seen on 5 Dec, the orange lifting a cube 33 cm from its base at pitch 75: stopped at 92 %, then at
  62 % lower; `place` from where it stood worked.
- **`no collision-free IK ... inside an obstacle`**: first look for a phantom. `annotate("overhead")`: a box
  where nothing is, often where an arm's own link was (black boxes 12 cm tall next to an arm), or a second box of
  the object you want. `forget_object` the phantoms within 15 cm of the target, then plan again. If no
  phantom: the target is out of reach for that tilt (try pitch 45-70).
- **`no feasible grasp: ... hits <arm>_Gripper...-><objN>`**: the jaws would hit `objN`. If `objN` is a
  phantom, forget it. If it is real, choose a grasp across the other side, or move the neighbour first.
  **`... out of reach`** for every candidate: the object is too far; `cell.who_reaches(id)` for another arm,
  or ask the operator to move it closer (an ElRobot reaches about 30 cm well).
- **`unknown object 'objN'`**: the harness looked again (every motion does) and the ids changed. Find the
  object again by position, size or colour in `cell.objects()`; never keep ids across motions. Colour
  changes with the light (the pink cube read [245,106,152] then [149,111,130]): match by position first.
- **`only the scene camera measures objects`**: `segment` works on the scene camera only. For an object
  seen only from above, measure it off the overhead picture (the board's 10 cm axis gives the scale) and
  `define_object` it with a few mm margin.
- **The object is measured the wrong size** (two cubes touching measured as one, a side cut off): look
  again 2-3 times (`reperceive`); still wrong, `define_object` it at its real size with `replace=[id]`.
  SAM 3 (`segmenter: sam3`) fixed the touching pink and cyan cubes; it still missed the cyan from above.
- **`pick` returned `holding: False`** (the jaws closed fully): the object was not between them. Open,
  look again, and grasp from the new measurement. Never repeat the same grasp.
  Twice on nothing while the close-ups looked right: the jaws are off the model in a direction no camera shows
  (the SO-101's tag plate hides its jaws from above). Hover, and ask the operator which way and how far the real
  jaws are off; `nudge` by that, go straight down slowly. On 5 Dec the SO-101 ran about 12 mm in -x near
  (-0.11, 0.16); the operator's "slightly to your right" fixed the third try.
- **`now collides ... the path it runs now`**, or a goal in collision while another arm moves: that arm's
  path is in the way. Wait a second or two and plan again. A plan refused because the scene changed:
  plan again; plans run once.
- **`servo readings are more than a second old`**, **MoveIt is down**, the kernel lost its connection:
  nothing here fixes that. Tell the operator (`./rua reset` restores the kernel after they restart it).

- **The arm sags without a command** (`observe()` shows the tool far lower than the last motion left it; the
  bridge logs "Not written" for a shoulder joint 0.2-0.3 rad from its command): a servo has overheated and cut
  its torque. Command nothing. Tell the operator to hold the arm; they restart the stack (torque off), lay the arm
  down, and let the servo cool below 45 C before torque on. On 5 Dec the orange's shoulder (id 2) reached 65 C
  after minutes stretched to 36-42 cm and dropped the tool onto the cubes. Prevent it: work within about 28 cm
  of an ElRobot's base, and do not leave an arm stretched out while you think: `home()` first.

When you do not know the arm's state: `stop()`, `observe()`, a picture from two cameras, then `home()`. If it
holds something by accident, `place` it on a clear spot and open.

Before stopping a stack (torque goes off and every arm drops): bring each arm low (`plan_named("rest")`), or
ask the operator to support it. The black's rest pose is in self-collision: ask.

Done when the arm is somewhere you can name, holds nothing by accident, and the operator knows anything
that needs a person.
