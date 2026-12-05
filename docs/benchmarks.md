# Benchmarks

What we measure, how to repeat it, and every result so far. The rule: run the practice-world
benchmark before and after any change to perception, planning or the skills, and write down real-arm
measurements the day they are taken. Raw rows are in [benchmarks/results.jsonl](benchmarks/results.jsonl).

## The practice-world benchmark

```bash
pixi run sim-elrobot                                   # the mock arm and MoveIt
ros2 run rua_agent rua serve --robot elrobot --world sim --truth
python scripts/bench.py --trials 12 --note "what changed"
```

Each trial lays out three random boxes within the arm's top-down reach, looks, picks one with
`pick_verified` and places it on a random free spot with `place_verified`. The seed is fixed, so two
code versions face the same twelve layouts. It scores:

- **found all:** the look found all three boxes;
- **picked:** `pick_verified` reported success;
- **placed:** the box really ended within 15 mm of the target (from the practice world's ground truth);
- **place error:** median distance from the target, over the placed trials;
- **time per trial:** median, pick and place together.

### Results

| when | commit | what | found all | picked | placed | place error | time per trial |
|---|---|---|---|---|---|---|---|
| 3 Dec 06:39 | `9852a2f` | main before PR #8: `pick` tries fixed hover heights and jaw turns | 9 / 12 | 12 / 12 | 9 / 12 | 4.2 mm | 27 s |
| 3 Dec 06:33 | `660caae` | PR #8: `pick` uses the grasp planner (`ep.grasps`) | 9 / 12 | 12 / 12 | 9 / 12 | 3.0 mm | 33 s |
| 4 Dec 12:58 | `cb44f28` | main before the arm model | 9 / 12 | 12 / 12 | 9 / 12 | 3.8 mm | 29 s |
| 4 Dec 21:41 | `f285456` | the arm model (PR #10); laptop on battery | 9 / 12 | 11 / 12 | 8 / 12 | 4.1 mm | 39 s |
| 4 Dec 21:51 | `cb44f28` | main again, same session as the row above | 9 / 12 | 12 / 12 | 9 / 12 | 3.8 mm | 39 s |

**The arm model (4 Dec).** All joint offsets are zero in this world, so this run only checks
that nothing else changed. Time per trial is the same as the base in the same session (39 s; the
laptop was on battery, hence slower than the 29 s at midday). One trial differs: in trial 4 the
arm model's run failed with "MoveIt could not plan" on the way to the hover pose, in two runs out
of two, where the base picked and placed in two out of two. Replaying that layout did not settle
it: the base found the hover pose in 4 of 4 tries but its plan failed once in 5; the arm model
found none in 6, with the battery at 5 % and a 0.2 s limit on each IK call. **So an unchanged
benchmark is not shown yet**: replay trial 4 on mains power. An earlier run with the change (7 of
12, 43 s per trial) was discarded: it ran on a MoveIt that the test suite had used before.

**What this says.** The grasp planner did not raise the success rate here: both versions fail the
same three trials, and the planner costs about 6 s more per trial for its reach and collision
checks. The placement error is slightly lower (3.0 against 4.2 mm), which twelve trials cannot
separate from chance. The practice world's boxes stand apart on a clear table, where the old
fixed-pose pick already works; the planner's checks are for neighbours and awkward reach, which
this benchmark does not yet contain.

**Where the failures come from, in both versions:**

| trials | what happened | cause |
|---|---|---|
| 5, 10 | the look missed one of the three boxes, the wrong box was picked, and the target box stayed where it was (81 and 169 mm off) | perception |
| 4 | one box missed by the look, but not the one to pick: still placed | perception |
| 7 | the place target at x 0.15, y 0.13 has no straight-down pose | `place` only tries straight down |

So the next gains in this benchmark are in perception (3 of 12 looks miss a box) and in `place`
trying other approach angles, not in grasping.

**Still to add:** layouts with boxes close together, the agent in the loop with and without
`annotate` pictures (the look-before-you-move claim is not measured yet), and the same trials on
the real arm.

## One-off measurements

### Where the tool lands with hidden joint errors (4 Dec)

`python scripts/landing.py` with the mock arm running: the practice world hides 1.5 degrees in
each joint's zero, `calibrate_scene` runs (24 views, 0.5 px; offsets of joints 2 to 6 solved
within 0.2 degree), then the tool is sent to twelve poses and down a 3 cm line from each. Error:
the practice world's true tool position against the position asked.

| | main before (`cb44f28`) | the arm model (PR #10) |
|---|---|---|
| pose goal, 12 poses: median, worst | 8.2 mm, 12.8 mm | 2.0 mm, 3.7 mm |
| 3 cm line down, 10 lines: median, worst | 5.1 mm, 10.7 mm | 1.9 mm, 2.8 mm |
| `observe()`'s tool position against the truth: median, worst | 5.7 mm, 11.6 mm | 1.0 mm, 1.3 mm |

Before, calibration only moved the drawing; now the same offsets are taken out of every pose
goal. Not measured on the real arm.

### Calibration in the practice world (2 Dec)

The practice world can hide an error in each joint's zero. With 1.5 degrees hidden:

| | before `calibrate_scene` | after |
|---|---|---|
| tool position error, median over 548 poses | 8.8 mm | 1.4 mm |
| solved joint offsets against the hidden ones (joints 2 to 6) | | within 0.1 degree |
| camera position error | | 4.0 mm (the first joint's hidden 0.3 degrees turns the whole frame) |
| tag seen | 3 of 13 random poses | 24 of 33 with aiming |

With the overhead camera watching the tag and the scene camera placed from the board: both
cameras within 3 mm, 24 tag views in 25 poses.

### Calibration on the real ElRobot (2 Dec, 23:05)

| | result |
|---|---|
| tag views used / moves | 24 / 39 |
| tag fit | 4.9 px, about 2.6 mm (so101-amp reached 2.4 px at a lower resolution) |
| board fit, overhead and scene cameras | 0.34 px (0.2 mm) and 0.60 px (0.3 mm) |
| table height, tilt | -1.5 mm, 1.4 degrees |
| D435 height map over the table | median 1.5 mm, 10th to 90th percentile -6.0 to 5.1 mm |

Hover test, 6 cm above the board's centre, fingertip measured by the wrist camera against the
board:

| fingertip against the joint angles | measured | predicted by the solved offsets |
|---|---|---|
| forward | 14 to 20 mm short | 9 mm |
| sideways | 11 mm | 8 mm |
| height | 19 to 29 mm low | 10 to 12 mm |

![The fingertip against two predictions at the hover pose: red from the joint angles, green with the solved offsets](images/hover_marks.jpg)

### Lens calibration, ElRobot wrist camera (2 Dec)

69 samples of the ChArUco board. Checked afterwards against the board: 0.2 to 0.3 px on live views
with 9 corners at 54 cm; 0.86 px (worst 1.8) on one view with 21 corners. Not yet proven at the
picture's edges.

### Cameras on USB 2 (2 Dec)

| D435 setting | colour | aligned depth |
|---|---|---|
| driver defaults, 640x480 | 13 fps | 2.6 fps |
| 640x480 at 15 fps, set by hand | 15 fps | 10.5 fps |
| 1280x720 colour at 6 fps, depth 640x480 | 4.7 fps | 1.9 fps |

![The D435's colour, depth and overlay of the arm](images/d435_colour_depth.jpg)

### Shoulder servo during a lift (2 Dec, 23:21)

| time | shoulder | motor current | lag behind the trajectory |
|---|---|---|---|
| 0 to 2 s | starts lifting | up to 42 mA | under 1 degree |
| 3 to 5 s | lifting | 157 to 205 mA | about 1 degree |
| 6 s on | stopped | flat 125 mA | grows to 10 degrees, then the move aborts |

### Cost of the Rerun viewer (2 Dec)

| | CPU |
|---|---|
| first version: full-size undistort on every poll | 11 cores |
| cached remap to 1280 wide, OpenCV limited to two threads | 0.2 of a core in the server, 0.1 in the viewer |
| one snapshot call | 13 ms (was 120 ms) |

### The SO-101 through NormaCore Station (5 Dec, 05:00)

MoveIt, the trajectory controller at 50 Hz, the station bridge, Station 0.1.0-beta.11, 12 V.

| | |
|---|---|
| Station's servo state, three buses, 22 servos | about 1000 updates a second, longest gap 17.5 ms |
| `/joint_states` through the bridge | 50.0 Hz, period 0.020 s, standard deviation 0.12 ms |
| Wrist roll 10 degrees at speed 0.2 | largest tracking error 2.23 degrees |
| `ready`: elbow 71 degrees, wrist 82 degrees, in 7.65 s | largest tracking error 3.52 degrees (elbow); the abort is at 17 degrees |
| End of `ready` | shoulder 1.4, elbow 1.7 degrees from the goal; tool 3.5 mm from the plan's end |
| Torque-on | no servo more than 2 steps of 4096 from where it was |

One arm, slow motions, no load. Not measured: a pick, a fast trajectory, three arms at once.

### Test suite

26 tests pass at `660caae` (14 offline, 12 against the mock arm and practice world), in 3.5 minutes.

### SO-101 perception regression check (5 Dec, 06:45; uncommitted changes)

97 passed, 12 practice-stack integration checks skipped, in 15.25 seconds. Includes the saved
D435f frame and GPU SAM 3 test. Initial duplicate-model run hit OOM; passed with the live
perception server stopped during testing. The live scene went from six objects (four spurious)
to the two visible blocks after local-height and camera-edge checks plus a cold scene rebuild.
See [before](images/so101-perception-before.jpg) and [after](images/so101-perception-after.jpg).
No before/after pick-place benchmark was run; this is a perception regression check, not a
measurement of grasp accuracy. Wrist eye-in-hand calibration is still nominal.

### History, and the cell code on the practice world (5 Dec, 12:56, `c23d93e`)

![Every practice-world benchmark run](images/benchmarks_history.png)

The last run is the cell's harness (one harness per arm, the held object now in the collision
checks, MoveIt's scene emptied at server start) on the single-arm ElRobot practice world: 10 trials
(the earlier runs had 12), all boxes found in 8, picked 9, placed 6; perception 10.6 mm from the true
box (14.7 to 15.1 before), placing 2.0 mm (3.0 to 4.2 before). Of the four failures, one is new: a
plan refused for leaving the workspace box near its top (z 0.40). One is old (straight down out of
reach at (0.151, 0.127)). Placed fell from 75 % to 60 %: with 10 trials that is 6 against 9 of 12,
within what two or three trials change; not investigated.

### Real arms in the cell (5 Dec)

| | |
|---|---|
| Torque-on of all three arms through one Station bridge | no servo more than 26 steps of 4096 (2.3 degrees) |
| Each arm to `ready` and back, the others holding | every joint within 1 degree of its goal; the others 0.0 degrees |
| Orange picks the pink cube, hover check | tool 1.4 to 3.5 mm from the hover point (after the 5 degree joint margin; 13 mm before it) |
| Handover orange to SO-101 through the table | done once, at the edge of both arms' reach (they share 1 to 3 cm) |
| SO-101 to black | the cube set down at `handover`'s spot (2.8 cm inside both reaches); the black's pick not done |

Not measured: a repeated handover (a success rate), anything with the cameras as they stand now.

### Real arms: calibration after the move to the short side (5 Dec, 22:45 to 23:30)

| Arm | Watching camera | Fit | Views | Joint offsets (deg) | Table tilt | Check |
|---|---|---|---|---|---|---|
| SO-101 | KD overhead | 3.68 px | 24 (44 poses) | lift 2.99, elbow -1.84, wrist 0.42 | 0.99 deg | jaws drawn on the real jaws (by eye) |
| Orange | UGREEN | 6.24 px (7.5 and 6.3 refused at the 6 px limit) | 32 (42 poses) | 1.35, 4.80, -1.28, -3.25, -0.18 | 0.34 deg | tag on the D435: 1.8 px, 0.6 mm |
| Black | UGREEN | 4.29 px | 32 | 4.40, 1.99, -0.44, -3.57, 2.37 | 2.07 deg | D435 from its tag 35 mm / 2.3 deg from the board's: placed from the board instead |

Board after the black's torque cut, through the UGREEN: 1.0 mm (black) and 2.7 mm (orange) from the saved placements. D435
placed from the board for both ElRobots: 12 looks of 10 markers, 0.21 px. In the cell, `check_calibration` on every camera: the orange 0.9 mm (UGREEN); the SO-101 3.7 mm (UGREEN), 6.6 mm (KD);
the black 15 mm (D435 and D435f agree), after the D435f was placed again (it had moved 31 mm). Not measured: a pick.

Black calibrated again through the D435 (6 Dec, 00:30): 1.71 px over 32 views (4.29 through the UGREEN), table tilt
0.74 deg (2.07). D435 against the board 0.0 mm for both ElRobots. UGREEN placed again after a knock (it had moved 23 mm),
D435f placed again on the clear board (11 mm). Not measured: the black's tag at a raised pose with the new calibration.
The black's tag raised, wrist turned (00:50): D435 4.2 mm, D435f 9.4 mm, KD 9.5 mm (before: 15.7, 14.9, 11.5).
The black through D435f + D435 together (01:30): 2.28 / 1.87 px, tilt 2.35 deg; in-fit D435 2.0 mm, D435f 0.7 mm; KD (independent) at rest 14.2 mm (11.5 with the D435-only calibration).
