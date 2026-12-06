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

### The baseline before cuRobo, and the joint-7 gap (5 Dec, 20:25 and 20:45, `f22a865`)

| run | found all | picked | placed | seen err | place err | s/trial |
|---|---|---|---|---|---|---|
| baseline: ROS 2 + MoveIt | 9 | 10 | 1 | 7.5 mm | 2.8 mm | 21.5 |
| + `solve_ik` tries the 180 deg jaw flip | 9 | 10 | **8** | 8.0 mm | 3.3 mm | 36.5 |

The baseline's nine failures were all the hover IK at the place point: the 5 degree joint margin
(`cf61c3f`) closed the only `joint_7` angle for the radial jaw yaw (timeline, 5 Dec 20:15). The time per
trial rose because the trials now go on to the place and the look after it. With SAM on the GPU, perception
is 3 to 8 mm from the true box in the trials it finds all boxes (10.6 mm at 12:56). The two failures left:
a perception miss, and the edge of the top-down reach at (0.228, -0.127).

### cuRobo in place of MoveIt, ROS still the transport (5 Dec, 21:56 and 22:04)

| run | found all | picked | placed | seen err | place err | s/trial |
|---|---|---|---|---|---|---|
| MoveIt + jaw flip (20:45) | 9 | 10 | 8 | 8.0 mm | 3.3 mm | 36.5 |
| cuRobo, IK seeds all near the current pose | 9 | 10 | 7 | 5.3 mm | 1.1 mm | 39.0 |
| cuRobo, wide seeds for free poses (reverted) | 9 | 10 | 7 | 6.6 mm | 3.4 mm | 34.0 |

Planning itself: about 20 ms per plan, 1 to 2 ms per IK on the RTX 5060 (MoveIt's OMPL plans were allowed 3 s).
The time per trial is the motions and the looks, not the planning. The failures: the perception miss (both),
the reach edge at (0.228, -0.127) (both), and the far corner (0.23, 0.117), which MoveIt reaches straight down
and cuRobo does not. Picture of a plan: `docs/images/curobo_plan_over_box.jpg`.

### FLASK in place of cuRobo, on the CPU (6 Dec, 04:51, branch `zenoh-flask`)

| run | found all | picked | placed | seen err | place err | s/trial |
|---|---|---|---|---|---|---|
| cuRobo, IK seeds near the current pose (5 Dec, 21:56) | 9 | 10 | 7 | 5.3 mm | 1.1 mm | 39.0 |
| FLASK + our DLS IK, the shortest of 8 seeds | 8 | 10 | 7 | 10.2 mm | 1.2 mm | 33.3 |

Same seed, same 10 layouts. The FLASK run had the GPU hidden (`CUDA_VISIBLE_DEVICES=`), so perception fell back
to colour masks: that is the 10.2 mm "seen" error and the extra missed look, not the planner. The one planner
failure is the far corner (0.23, 0.117) again, the pose cuRobo also missed ("straight line blocked after 90 %").
The `commit` field in `results.jsonl` says a48a50f: the run was on the uncommitted `zenoh-flask` tree.

Planner alone, 36 random collision-free poses of the ElRobot (seed 0): IK 36/36, median 2.3 ms, p90 6.9 ms
(the first, least-squares IK: 8.9 ms); plans 36/36, median 0.1 ms (an empty table: the straight joint line is
free; the first spike, with boxes in the way: 27/27, median 0.6 ms). Planner start-up: 0.01 s (cuRobo: about 30 s, and 2.4
GB of GPU memory). With another arm running a path, its reserved spheres make each scene about 85 ms to build
(1793 spheres for a 1.25 rad turn): IK and plan build it once per call.

![A FLASK plan around a 16 cm wall](images/flask_plan_around_wall.jpg)

### Real cell, FLASK, two arms picking at once: first try (6 Dec, 05:40)

| arm | job | result |
|---|---|---|
| SO-101 | pink cube (-0.04, 0.032) to (0.02, -0.08) | picked and placed, 0.4 mm from the target, 60 s |
| orange | cyan block (-0.133, 0.008) to (-0.21, -0.08) | first motion aborted by the controller (`PATH_TOLERANCE_VIOLATED`) after about 10 s |

No overlap: the SO-101's first plan was refused twice by the orange's reserved path, and it ran after the orange stopped.
Timeline entry, 05:00–05:45.

### Real cell, FLASK: the SO-101 stacks the cyan block on the pink cube (6 Dec, 09:25)

Placed, standing (pictures), turned ~45 deg to the cube; pick to `ready` 57 s at speed 0.15. The try before it aborted
(wrist roll 0.30 rad behind) until the planner took the SO-101's calibrated joint ranges (timeline, 08:50).

### FLASK offline: the acceleration limit and the SO-101's wrist-roll band (6 Dec, 08:20)

`Planner.plan()` on 25 random start/goal pairs the straight joint line cannot join (a 6 cm box in front of the arm):

| a_max / v_max | ElRobot planned | SO-101 planned |
|---|---|---|
| 0.5 (in use) | 12/25 | 0/25 (fails in 105 ms) |
| 1, 2, 5 | 12/25 each | 0/25 each (1.7 s) |

The SO-101 with start and goal wrist roll in [-1, 1]: 20/20 planned. Any roll: 1/20. Its sphere model is in self-collision
for wrist roll ~1.1–2.3 rad (camera mount against the wrist), which cuts its joint space in two. See timeline, 08:00.

### Real cell, FLASK, two-arm assembly: a stack (6 Dec, 07:00)

The orange lays the cyan block at (-0.14, -0.08). The SO-101 picks the pink cube at the same time, waits, and stacks it on the block.

| | orange (base) | SO-101 (top) |
|---|---|---|
| placed | yes | yes, on the block (pictures) |
| time moving | 38.9 s | 48.8 s |

Both arms moving at once: 12.9 s. Whole run: 102.7 s, speed 0.15. The cube as seen is 10.7 mm from the base's model pose
(the base was declared by hand, so this is not a measured offset). No refusal from the bridge, no abort.

### Real cell, FLASK, two arms picking at once: second try (6 Dec, 06:20)

| | orange | SO-101 |
|---|---|---|
| job | cyan block (-0.133, 0.008) to (-0.22, -0.09) | pink cube (0.019, -0.08) to (0.06, -0.13) |
| placed, error | yes, 1.8 mm (marked hidden by its camera at the check) | yes, 2.2 mm |
| time moving | 51.0 s | 39.4 s |

Both arms moving at once: **29.7 s**. Whole run: 77.8 s, against about 145 s for the two jobs one after the other. Speed
0.15 for both, after the orange's shoulder lagged at 0.3 in the first try. No plan was refused for the other arm's path.

### Real arms in the cell (5 Dec)

| | |
|---|---|
| Torque-on of all three arms through one Station bridge | no servo more than 26 steps of 4096 (2.3 degrees) |
| Each arm to `ready` and back, the others holding | every joint within 1 degree of its goal; the others 0.0 degrees |
| Orange picks the pink cube, hover check | tool 1.4 to 3.5 mm from the hover point (after the 5 degree joint margin; 13 mm before it) |
| Handover orange to SO-101 through the table | done once, at the edge of both arms' reach (they share 1 to 3 cm) |
| SO-101 to black | the cube set down at `handover`'s spot (2.8 cm inside both reaches); the black's pick not done |

Not measured: a repeated handover (a success rate), anything with the cameras as they stand now.

## Real cell, cuRobo: two arms pick at once (6 Dec 2026, 02:00)

Orange on the pink cube (4x3x5 cm), SO-101 on the cyan one (5x3x2 cm), 16 cm apart, speed 0.3. Hover, descent and
lift are each one `plan_together` motion; the jaws closed one arm after the other. One trial.

| Step | Result |
|---|---|
| Both to hover (from parked) | 9.7 s; tool 3 to 4 mm from the hover point |
| Both down | 2.7 s; tool 0.4 to 1.6 mm from the grasp point (in xy) |
| Close | both stalled at 23 to 24 mm: both held |
| Both up | 2.7 s; both cubes in the jaws (picture) |

| Both down again (place) | 3.1 s; tool within 0.4 to 1.6 mm (xy) of where it grasped, 3 mm higher |
| Open, detach, both up | 2.7 s; both cubes on the board where they were picked (pictures), measured again within 3 mm |

Not measured: a success rate.

## Real cell, cuRobo: a cube from the orange to the SO-101 (6 Dec 2026, 02:30–03:20)

| Way | Result |
|---|---|
| In the air, end grips on the 4.6 cm cube (tool points 3.5 cm apart, every check on) | failed: the orange's jaws stalled on the cube's top edge, the cube stayed on the board; stopped before the SO-101 moved |
| Through the table: orange picks (pitch 75, 33 cm out), puts down at (-0.13, -0.09), SO-101 picks | done, 1 of 1; both picks verified; put down 3 mm from the asked spot; SO-101 stalled at 18 mm |

| SO-101 to the black through the table, cube put down at (0.12, -0.03) | put down 1 mm from the spot; the black missed twice (stalls at 12.7 and 2.1 mm, cube knocked over): its calibration check reads 12.0 mm (orange 0.6, SO-101 2.8) |

Speeds 0.15 (orange) and 0.2 (SO-101). At 0.3 the orange's joint_2 fell 0.31 rad behind on its way out of the parked
pose (limit 0.3) and the controller aborted, once.

## Lidar slow-down and stop on the real cell (6 Dec 2026, branch `zenoh-flask`)

The orange arm alone, rest <-> ready at speed 0.15, 8 moves, while the operator walked into the lidar's zones.
"Took" counts planning and the look after the move, about 2 s (moves 2, 6, 8).

| move | to | planned (s) | planned at | took (s) | zones seen | nearest (cm) | result |
|---|---|---|---|---|---|---|---|
| 1 | ready | 21.98 | 0.35 (NEAR at the start) | 22.87 | NEAR, clear, CRITICAL | 13.2 | stopped |
| 2 | ready | 0.22 | 1.0 | 2.54 | clear | – | done |
| 3 | rest | 7.67 | 1.0 | 4.46 | clear, CRITICAL | 15.3 | stopped |
| 4 | rest | 14.69 | 0.35 | 9.07 | FAR, NEAR, CRITICAL | 18.8 | stopped |
| 5 | rest | 3.34 | 1.0 | 4.36 | clear, CRITICAL | 19.1 | stopped |
| 6 | rest | 1.20 | 1.0 | 2.42 | clear | – | done |
| 7 | ready | 7.66 | 1.0 | 15.05 | clear, FAR, NEAR, CRITICAL | 20.6 | stopped |
| 8 | ready | 0.27 | 1.0 | 2.33 | clear | – | done |

Five stops out of five entries into CRITICAL. Each next move started from where the arm stood, once the zone was clear.
Move 7 shows the running slow-down: a 7.66 s path at full speed was still running 15 s later, after FAR and NEAR, when
the CRITICAL stop came. Not measured: the joint speed through each change (the run logged zones, not joint angles).

## Where the time goes in one task (6 Dec 2026, 09:33, real cell, from the agent's session log and plans.jsonl)

The task: "pick the pink cube and put it on the cyan cube" (three commands, the SO-101).

| command | answered after | agent thinking | tool calls | of which arm motion | tool steps |
|---|---|---|---|---|---|
| 1 "pick the pink cube ... on the blue cube" | 20.8 s | 19.1 s | 1.8 s | 0 | 5 (it saw a person by the SO-101 and asked) |
| 2 "it's the cyan cube" | 190.5 s | 96.9 s | 88.9 s | 16.4 s | 19 |
| 3 "table is clear" | 88.8 s | 31.7 s | 55.3 s | 13.5 s | 7 |

The arm moved for about 10 % of the time from a command to its answer. Half of the time is the agent thinking between
steps (2 to 25 s each). The rest of the tool time: `grasps` 9.3 s, a plan with its picture 9.2 s, camera looks 0.7 to
1.5 s each (one before a big move, one after every move), pictures read by the agent.
