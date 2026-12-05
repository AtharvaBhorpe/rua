# The cell: three arms, one scene, one agent

Design, 5 December 2026. Status: the user answered its three open questions (marked below); taken as approval. Terms in **bold** are in [GLOSSARY.md](../../../GLOSSARY.md).

## Why

The hackathon demo is three arms on one table working as a line: an orange ElRobot and a black
ElRobot on one side, an SO-101 opposite and between them. NormaCore sponsors the robotics track,
and the team wants to win it. The presentation is in about 27 hours (Sunday 6 December, morning).

Today the harness drives one arm whose base is the origin of the world. Nothing knows about a
second arm, and the servos are driven by our own serial driver, not by NormaCore's Station.

## What must happen live

Must have:

1. An object is put anywhere in the **cell**. One request in words. The agent decides which arms
   take part, and the object is moved across the cell, set down in a **handover zone** and picked
   up by the next arm as often as the route needs. No route or position is fixed in code.
   - The objects, for now, are the blue and the pink cube (the user's answer). Today's perception
     finds things by colour against the white table and is unreliable for white, grey or black
     things; the white tagged eraser and printed parts need a tag or depth detector, which belongs
     to the assembly design.
   - "Anywhere" means anywhere in the **visible area**: the part of the table the perceiving
     cameras see (the user's answer). Its border is drawn in the Rerun viewer and on `annotate`
     pictures, with a label, so the operator sees where an object may be put. Handover zones and
     the start and end spots must lie inside it; a target outside it is refused with a message
     that says so. The table next to each base is outside it today.
2. Recovery is a must-have (the user's answer), in this order. First the two cases that mostly
   reuse what exists: the jaws close on nothing (the gripper's `stalled` result: look again,
   retry); an object is moved by hand (the plan is refused and remade). The third case, an object
   dropped while carried (notice it, find it, carry on), needs new detection and a search, and
   comes after the lidar and voice.

Then, in this order, each with its own short design when its turn comes: lidar slow-down (bands of
distance set the speed of the next motion, the nearest band stops the running one; a demonstration,
not a rated safety function), voice and an operator screen (start from `rain-droid/norma-core-5`,
which has both), assembly of printed parts with an OK/NOK check, Station and then the harness on
the Jetson Orin Nano, a local model in place of Claude.

Not goals: two arms moving at once (wanted later, once one at a time works); full 6D object pose
(objects stay upright boxes with a turn angle until an assembly part needs more); a practice world
with three arms; a VLA or self-trained policy; cameras through Station (it stores compressed video;
calibration and depth need the raw pictures).

Would make it a failure even if it runs: an arm that moves on stale servo readings; an arm that
touches another arm; a demo that only works from taught positions; breaking the single-arm practice
world, its tests and its benchmark.

## What is on the table (measured 5 December)

| | |
|---|---|
| orange ElRobot | bus `5B8E113741`, 8 servos, calibrated (matches `config/elrobot/elrobot.control.yaml`), gripper tag 103, wrist camera FHD C3 |
| black ElRobot | bus `5B79018826`, 8 servos, **never calibrated** (limits 0..4095), tag 104, wrist camera KD-USB |
| SO-101 | bus `5B91029197`, 6 servos, calibrated, tag 102, wrist camera Innomaker |
| centre board | ChArUco 9x6, taped to the middle of the table for good |
| RealSense D435f, D435 | above the table; each sees all 27 board markers and the middle of the table |
| UGREEN webcam, high | sees 23 board markers and the tags of both ElRobots (only when the 720p picture is enlarged: use its full resolution) |
| KD-USB webcam, low | behind the SO-101; sees its tag |
| 2 RPLidar C1 | on the table at opposite corners; not used in this design |

Everything is on one USB 2 port. All seven colour streams run at once at low resolution; depth with
everything running is untested.

## Approaches

**How the arms share a scene.** (a) One MoveIt with all three arms in one robot model, one harness
process. (b) One MoveIt and one harness per arm, a thin layer that lets one arm into a handover zone
at a time. The user chose (a): every plan is checked against the other arms where they really are,
and two arms moving at once becomes possible later. It costs a combined robot model and a harness
that separates what is shared from what is per arm. (b) reuses everything as it is but gives no
collision check between arms.

**Who drives the servos.** (a) NormaCore Station owns the three serial buses and a bridge node feeds
`ros2_control`. (b) Keep our C++ Feetech driver. The user chose (a), for the sponsor. Only one
program can hold a serial port, so it is one or the other per arm. Tested on 5 December: Station
0.1.0-beta.11 moved the SO-101's wrist roll with no Station calibration, and reports servo state
about 1000 times a second (longest gap 17.5 ms). (b) stays selectable as the fallback (below).

**Which servo calibration.** (a) Keep ours: Station passes raw steps, and our joint files say what a
step means. (b) Recalibrate in Station. The user chose (a). Station's Auto Calibrate is never to be
run: it rewrites gains and sets the overload threshold to 25 %.

## The design

### Layers

```
agent (Claude Code)  ->  kernel: `cell`  ->  harness server (one process, one port)
                                                |  one MoveIt client, one scene model, the cameras
                                             move_group: one robot model, root = the cell frame
                                                |  three arm groups, three gripper groups
                                             ros2_control: three hardware components, six controllers
                                                |  JointState topics, one pair per arm
                                             station bridge (new, Python)
                                                |  Station's TCP client
                                             NormaCore Station  ->  three servo buses
```

### The cell frame

Origin: the centre board, z up from the table top. It is the root link of the robot model, so every
tool pose MoveIt reports is already in cell coordinates and the harness needs no frame conversion
(today it has none, and `arm.py` returns poses in the model's root frame).

Each arm's base sits under the root at a fixed pose that comes from calibration (below). Changing a
base pose means restarting the MoveIt stack: it is part of the robot model.

### Robot model and MoveIt (new package `src/rua_cell`)

- One URDF: `world` -> `orange_base_link`, `black_base_link`, `so101_base_link`. Every link and
  joint of an arm carries its prefix (`orange_`, `black_`, `so101_`).
- The ElRobot's `elrobot_arm.xacro` has no prefix today (literal names): it becomes a macro with a
  `prefix` parameter, default empty so the single-arm files keep working. The SO-101's macros
  already take one.
- Groups `orange`, `black`, `so101` (base to tool frame) and `<name>_gripper`. Collisions inside
  one arm stay disabled as in today's SRDFs; pairs between arms are all checked.
  `scripts/gen_acm.py` can regenerate the list.
- IK: pick_ik per group with each arm's present settings. Planners: OMPL for all, Pilz as today.
- Controllers: `<name>_arm_controller` and `<name>_gripper_controller`, all
  `JointTrajectoryController` at 50 Hz, with the 0.3 rad path tolerance (the stall abort) on every
  arm, including the SO-101, which has none today.
- Hardware per arm, chosen by a launch argument: `mock` (tests), `station` (the bridge), `feetech`
  (today's C++ driver on that arm's port: the fallback if the bridge fails us at the venue).

### The Station bridge (new, in `rua_agent`)

One node for all arms. For each arm it is given the bus serial, the joint file (the same
`*.control.yaml` the C++ driver reads) and the joint prefix. It must do what the C++ driver does
today, which is the specification:

- At start, per servo: torque off, lock the EEPROM (so the writes that follow stay in RAM), then
  the file's gains, overload threshold, limits, torque limit (registers 16 and 48), protection
  current and homing offset; then torque on. At shutdown: torque off.
- Angle = direction x (step - centre step) x 2 pi / 4096, and back, truncating toward zero.
- Each cycle: publish the arm's joint positions and velocities; write the commanded positions with
  acceleration 50 and speed 2400.
- New: it does not pass on readings older than 0.5 s, and the harness refuses to plan or execute
  for an arm without fresh readings (timeline open item 4).

`ros2_control` talks to it through `topic_based_ros2_control` (in our package channel, not yet a
dependency; its parameter names are from memory and must be checked once installed). Station itself
runs from a pinned release, started by a pixi task with only its servo driver enabled. Its address
is a parameter, so moving Station to the Jetson later is a change of address.

### The harness

One process holds what is shared: the MoveIt client, the **scene model**, the cameras, the table and
the calibration store. Each arm holds what is its own: config, planning group, tool link, **arm
model**, plans, gripper, the object it holds and the links allowed to touch it.

The single-arm harness becomes the one-arm case of the same code (no prefix, base at the origin), so
the practice world, its tests and `scripts/bench.py` keep running and there is one code path.

What changes, from the survey of the code:

- `ros_client.py`: controller, gripper action and halt topic names, and the gripper joint name, are
  fixed strings today; they come from the arm. Joint readings are taken per arm from the one
  `/joint_states`.
- Geometry that assumes the base is at the origin takes the arm's base pose: the tool's heading
  (`geometry.tool_orientation`, `assist.tool_pose`), the calibration pose filter, the base axes in
  `annotate`, the viewer's map. The table slab is centred on the board.
- Scene: one model in the cell frame. One held object and one touch set per arm. The picture mask
  joins all arms' outlines.
- Plans: a plan is also refused if any other arm has moved since it was made (the other arms were
  obstacles in its check). While one arm executes, `execute` and `gripper` for another are refused.
- Server: one port. Each arm call names its arm; calls about objects and cameras do not.
- Viewer: the three arms' twins from the one URDF, the shared objects, each camera, and the border
  of the visible area. The border is computed, not drawn by hand: where each perceiving camera's
  picture meets the table plane, from its calibrated pose.

### Cameras and perception

- First version: one RealSense is the camera that perceives objects, in the cell frame. Then the
  second is added: both look, detections closer than a few centimetres are merged before the scene
  model is updated. The user wants both; the order is mine.
- The UGREEN watches the gripper tags during calibration and gives the pictures for `annotate`.
- Wrist cameras and the low webcam are not used by this design.

### Calibration of the cell

1. Servo zeros: the black ElRobot is calibrated by hand with `pixi run elrobot-calibrate` into its
   own files (not over the orange arm's). Done once, before Station holds the port.
2. Rough base poses, by ruler from the board to each base, to start with (a few centimetres is
   enough to move safely with the other two arms folded).
3. Cameras: each fixed camera is placed from the centre board with one picture and no motion (the
   maths of today's `relocalize_camera`).
4. Each arm in turn, the others folded: today's `calibrate_scene` routine with a camera that sees
   its tag. It solves the joint zeros and the tag's mount as today. Because the camera's pose in
   the cell is known from step 3, it also gives the arm's base pose in the cell. Stored per arm;
   the MoveIt stack is restarted to take it up. The camera: the UGREEN at full resolution for both
   ElRobots; the D435f for the SO-101 (it read tag 102 at 34 px wide, and a RealSense brings its
   own lens data, where the low webcam has none). If the D435f sees the tag in too few poses, the
   UGREEN. *My call.*
5. Check: `annotate` draws every arm's jaws "now" on one picture. Jaws off the real jaws mean that
   arm's calibration is off.

Handover zones are computed, not measured: the table points two arms can both reach, from each
arm's `reach`.

### What the agent holds

One kernel with `cell`. `cell.orange`, `cell.black`, `cell.so101` each have today's `ep` calls
(`observe`, `grasps`, `plan_pose`, `execute`, `pick`, `place`, ...). Shared: `cell.objects()`,
`cell.annotate(...)`, the cameras, `cell.who_reaches(id or point)` and `cell.handover(a, b)`. All
positions are in the cell frame. Passing an object is a skill in plain Python on top, for the agent
to read, copy and improve, as `pick` and `place` are today. `agent/CLAUDE.md` is rewritten for the
cell.

## Tests

Test first, every piece (the user asked for this).

- Without ROS: step-to-angle mapping against the C++ driver's rules; the bridge against a fake
  Station (start-up writes in order, stale readings withheld); geometry from an arm's base; base
  pose from board, camera and tag; one held object per arm; a plan refused when another arm moved;
  a second arm refused while one executes; handover zone from two toy arms.
- With the mock stack (own ROS domain and port, own process group): the three-arm model loads; each
  group plans; a goal inside another arm is refused; the single-arm practice world suite still passes.
- On the table, with the operator, recorded and written into `docs/timeline.md` and
  `docs/benchmarks.md`: each arm under the bridge; cell calibration and the `annotate` check; a
  real pick per arm; pass trials (how many of N).

## Order of work

| stage | what | proves |
|---|---|---|
| 0 | (operator, in parallel) calibrate the black ElRobot's servos; clear the table; measure the bases | |
| 1 | bridge, and the SO-101 alone under MoveIt through Station | Station as the hardware layer |
| 2 | three-arm model on mock hardware; the harness as a cell | one scene, checks between arms |
| 3 | the real three arms through Station; cell calibration | one frame |
| 4 | first real pick and place, one arm | accuracy (never shown on the real arm yet) |
| 5 | pass across the cell on a spoken-style request; recovery | must-haves 1 and 2 |

Then lidar, voice and screen, assembly, Jetson, local model.

## Risks

- **Accuracy.** No real pick has succeeded; the orange ElRobot's tool was 2 to 3 cm from the model
  after its first calibration. Stage 4 is where this is met. If it cannot be fixed in time, the
  fallback is larger objects and wider jaw openings.
- **Time.** Stages 1 to 5 are most of the hours left. The later items may not all fit.
- **The bridge.** Python between Station and a 50 Hz controller is untested under a real
  trajectory. The `feetech` hardware choice is the way back.
- **USB 2.** Depth from two RealSenses with the webcams running may not fit on one port.
- **A local model on 8 GB.** Small models write this kind of code poorly. The fallback for the last
  item is the harness on the Jetson with Claude over the network.

## Left to the builder

File and class names; how the server's calls carry the arm; where base poses are stored and how the
launch reads them; how detections from two cameras are merged; how handover zones are sampled and
cached; whether duplicate material names in the combined URDF need renaming; the exact SRDF
generation.
