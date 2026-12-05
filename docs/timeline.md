# RUA development timeline

The running record of the hackathon build: what was built when, what broke and how it was fixed,
which decisions were made against which alternatives, and what the measurements said. It is the
source for the final presentation. How each feature works is in [how-it-works.md](how-it-works.md);
the numbers are in [benchmarks.md](benchmarks.md).

**Keeping it up to date** (also in the repo's `CLAUDE.md`): after every feature, fix or real-arm
session, add an entry under its date with what changed, what went wrong, the decision and its
alternatives, the measurement, and a picture or recording. Say what was not tested.

Sources: 30 Nov and 1 Dec are reconstructed from git history and pull requests #1 to #7. The
decision numbers quoted there (D6, D7, D8, D10, D13, D17, D20) come from the project's planning
document, which is not in this repository. 2 Dec onwards was written as the work happened.

## At a glance

| when | milestone | PR |
|---|---|---|
| 30 Nov | First commit: agent harness on ROS 2 Jazzy and MoveIt 2 for the ElRobot and the SO-101 | |
| 1 Dec, morning | Scene model, perception and a practice world; ElRobot motor calibration; straight lines by Pilz; confirm mode and a stall watchdog | #1 to #5 |
| 1 Dec, evening | First motion of the real ElRobot: driver fixes, gains, `plan_swivel` | #6, #7 |
| 2 Dec | Real cameras, the so101-amp calibration workflow, a ChArUco board, the Rerun viewer, look before you move | #8 |
| 2 Dec, 23:05 | First camera-to-arm calibration on the real arm: 4.9 px over 24 views | #8 |
| 4 Dec | The arm model: one module says where the tool is, and the solved joint offsets now move the arm as well as the drawing | #10 |

## What works, and what does not yet (3 Dec)

| | state | evidence |
|---|---|---|
| Planned, collision-checked motion of the real ElRobot | works | moves to named poses and through 39 calibration poses without a collision the planner knew about |
| Perception, pick and place in the practice world | works, 9 of 12 in the benchmark | 12 end-to-end tests pass; see [benchmarks.md](benchmarks.md) |
| Three real cameras read by the harness (D435, UGREEN overhead, wrist) | works | colour and aligned depth at about 15 fps (USB 2), all visible in the Rerun viewer |
| Wrist camera lens calibration | works | 0.2 to 0.3 px on live views, 0.86 px over 21 corners |
| Camera-to-arm calibration on the real arm | runs, not yet accurate enough | 4.9 px; fingertip measured 2 to 3 cm below the model |
| Rerun viewer | works | survives server restarts; costs about 0.3 of a CPU core |
| Look before you move (`annotate`, `grasps`) | works in the practice world | not yet used on the real arm |
| Picking a real object | not attempted | blocked by the calibration error above |
| `calibrate_depth`, `calibrate_wrist` on real hardware | not run | |
| D435 on USB 3 | not working | every cable tried links at USB 2 |

## 30 November: the starting point

One commit: an agent harness in which a coding agent writes Python against a small robot SDK,
and every motion is planned and collision-checked by MoveIt 2 before anything moves.

**Decision: the agent writes code, not single tool calls.** Loops, maths and checks run in a
persistent Python kernel, so one model turn can do a whole pick. Alternative: one tool call per
motion, which costs a model turn per step. This is the "code as policy" idea of AMP1 and of
so101-amp.

**Decision: MoveIt is the only door to the arm.** The agent's kernel runs with ROS discovery off,
so its code cannot publish to the controllers; everything goes through the harness. Alternative:
trust the agent's code to be careful. A guard against mistakes, not a security boundary.

## 1 December: a scene to act in, then the real arm

**Morning (PRs #1 to #5), all on the mock stack.**

- Perception ported from so101-amp: boxes fitted to colour blobs, depth blobs and segmenter
  masks, with depth used for height only. A tracker gives every object an id that survives being
  hidden, pushed and carried.
- A practice world (`--world sim`): boxes, a camera with noisy depth, jaws that hold a box. The
  arm still runs through ros2_control and MoveIt, so the same code path is tested.
- ElRobot motor calibration from end-stop midpoints, with an EEPROM backup first.
- Straight lines by MoveIt's Pilz LIN planner. Measured: a 5 cm line takes 1.3 s instead of
  1.8 s; a verified pick about 24 s instead of 25 to 26 s.
- Confirm mode (the operator presses Enter for each move) and a stall watchdog: a joint more
  than 0.3 rad behind its trajectory aborts the move. Chosen over a Python watcher thread because
  it is one config block running in the C++ control loop.

**Evening (PRs #6, #7): the real ElRobot.** What went wrong on first contact, and the fixes:

| problem | fix |
|---|---|
| Wrist rolls (joints 5, 7) turn about 340 degrees, so a sweep wrapped the encoder | read their two stops one at a time |
| The tool settled about 16 mm low under load | joints 2 to 4 get P 32, I 4 and 70 % torque |
| At 100 % torque a lift lost the servo bus, probably supply sag | capped at 70 % |
| EEPROM writes timed out at startup | driver keeps the EEPROM locked and writes the live torque limit |
| False self-collisions between parts one joint apart | those pairs are no longer checked |
| `RUA_PORT=/dev/ttyACM1` crashed the harness (it also read it as its TCP port) | TCP port renamed `RUA_SERVER_PORT` |

![Where things stood on the evening of 1 Dec: what was waiting at the arm, and what was left to build](images/plan_1dec.jpg)

## 2 December: cameras, calibration, a viewer, and looking before moving (PR #8)

### What was built

1. **Real camera backend.** `rua serve --world ros` reads cameras from ROS topics.
2. **so101-amp's calibration workflow**, with every move planned by MoveIt.
3. **A ChArUco board** in place of a checkerboard plus loose tags.
4. **The Rerun viewer** from so101-amp, adapted to three cameras and the ElRobot's URDF.
5. **Look before you move**: `ep.annotate`, `ep.grasps`, and a `pick` that uses the planned grasp.

![The setup from the overhead camera: arm, ChArUco board, D435 on its tripod](images/setup_overhead.jpg)

![The overhead camera's first view of the table](images/overhead_first_view.jpg)

![The wrist camera's first picture: the D435 on its tripod, the board, the fingertips](images/wrist_first_view.jpg)

![The D435's view of the ChArUco board, 37 cm away](images/d435_board_view.jpg)

### Decisions

| decision | alternatives considered | why | what it gave |
|---|---|---|---|
| Solve the camera pose from a tag on the gripper seen at many poses | measure the camera by hand; touch board points with the tool | needs no hand measurement, and the same data gives the joint zero errors | in the practice world, tool error 8.8 mm to 1.4 mm with hidden 1.5 degree joint errors |
| ChArUco board, not checkerboard plus loose tags | keep so101-amp's checkerboard and AprilTags | a checkerboard must be seen whole, so every view the arm covers is lost; ChArUco works from any part and serves the wrist camera too | all 40 corners found; 27 found with the arm over the board |
| Measure the printed board with a ruler | trust the PDF's sizes | the print came out 4 % small (28.9 mm squares, not 30) | removed a 3 to 4 % error in every camera distance |
| An overhead camera for calibration, the D435 for perception | calibrate with the D435 alone | on USB 2 the D435 gives 640x480, where the 19.1 mm tag is about 16 px wide; the overhead webcam sees it at about 43 px | 24 tag views in 39 moves; the D435 is then placed from the board alone |
| Aim poses at the camera after the first four sightings | random poses only | random 7-joint poses showed the tag in 3 of 13 | 24 of 33 in the practice world |
| Keep-out boxes and a narrowed workspace for the first real run | clear the table completely | the table could not be cleared; MoveIt plans around boxes it is told about | 39 moves, no contact |
| Separate launch, topics and calibration files for the ElRobot's cameras | reuse the SO-101 workspace's camera launch | that launch loads the SO-101's lens file, and a calibration COMMIT would overwrite it | the two arms cannot corrupt each other's calibration |
| Rerun viewer that polls the harness | RViz with camera displays added by hand each launch | one persistent window, no manual setup, and it draws the model on the pictures | survives server restarts; RViz no longer opens on every launch |
| Draw plans and grasps on the real camera picture | the top-and-side diagram (`ep.preview`) | a diagram cannot show a jaw pad landing on a neighbour, or a calibration that has drifted | not measured yet: it needs the agent in the loop |
| Grasp planner inside the harness, checked with MoveIt | port so101-amp's own kinematics and collision checks | MoveIt already holds the scene and the robot; one source of truth | no gain on the first benchmark: 9 of 12 placed with it and without it |
| Servo overload threshold 60 % on the lifting joints | leave 25 %; remove the protection | at 25 % a normal lift trips it; 60 % stays under the 70 % torque cap, so a jam still trips | not yet confirmed on the arm |

### What went wrong, and how it was corrected

| when | what happened | cause | correction |
|---|---|---|---|
| 2 Dec | D435 refused to open | no udev rule for the D435 (only for the D405) | udev rule with `uaccess`, numbered below 73 |
| 2 Dec | D435 and OAK only ever link at USB 2 | the laptop's ports do link hubs at 10 Gbit/s, so the cables are the suspects; unresolved | run at 640x480; use the overhead webcam for calibration |
| 2 Dec | ROS's lens calibrator crashed on CALIBRATE | it reads `CharucoBoard.chessboardCorners`, removed in OpenCV 4.8 | `charuco_calibrator.py` runs it with the faults patched |
| 2 Dec | The harness reader got 8 pictures in 12 s | best-effort subscription drops most full-size pictures | reliable subscription: 23 fps |
| 2 Dec, 21:12 | The arm's driver stopped reporting joints; the harness kept using stale angles | a servo bus read error; cause unknown | restart the arm launch. Open: the harness should refuse stale joint readings |
| 2 Dec, 22:50, 23:14, 23:21 | The shoulder stalled mid-lift and the move aborted | servo overload protection: above 25 % load for 2 s it drops to 20 % torque; a stretched lift needs about 33 % | overload threshold 60 % on joints 2 to 4 |
| 2 Dec, 23:21 | The arm swung sideways and knocked the D435 | a joint goal for one joint let MoveIt choose the other six; the keep-out boxes had just been removed | unnamed joints now stay where they are |
| 2 Dec, 23:40 | The test server used 11 CPU cores | the viewer's data call undistorted 1080p pictures 8 times a second, and OpenCV woke a thread per core | one cached remap to 1280 wide; OpenCV limited to two threads: 0.2 of a core |
| 2 Dec | The Rerun twin was drawn in scattered pieces | a clear on the whole recording took the meshes off their links | clear only the drawn items |
| 3 Dec, 00:02 | The arm's driver lost the bus again | the USB hub shared by the serial adapter and two cameras dropped off and reconnected | open: give the serial adapter its own laptop port |
| 3 Dec, 00:04 | A test cleanup command killed the real arm's launch | it matched on `rviz:=false`, which the real launch also carried | test processes are now run in their own process group and killed by group |

![ROS's lens calibrator crashing on CALIBRATE with 49 samples collected](images/calibrator_crash.jpg)

![A hand on the table, seen by the overhead camera just before a requested run: the run was not started](images/hand_in_reach.jpg)

![Putting the D435 back after the arm knocked it](images/d435_put_back.jpg)

![The shoulder stalled on the way up from the hover test and the gripper came down on the board](images/stall_after_hover.jpg)

The stall, as logged from the shoulder servo during a lift of the shoulder alone: it lifts for
three seconds at 157 to 205 mA, then stops dead at a flat 125 mA while its lag behind the
trajectory grows to 10 degrees. A lag of about 1 degree while it was still lifting shows the
position control itself was tracking; the flat current is the servo limiting its own torque.

![The Rerun twin drawn in scattered pieces, before the fix](images/rerun_twin_scattered.jpg)

### The first real calibration (23:05)

![The gripper tag (AprilTag 25h9, id 3) seen by the overhead camera](images/gripper_tag.jpg)

![The tag as first mounted: seen almost edge-on, and unreadable](images/tag_zoom.jpg)

![All five processes up before the run: wrist camera, overhead camera, D435, harness server, kernel](images/terminals_all_up.jpg)

| | result |
|---|---|
| tag views used | 24, from 39 moves |
| tag fit in the overhead camera | 4.9 px, about 2.6 mm |
| table height and tilt from the board | -1.5 mm, 1.4 degrees |
| both cameras against the board | under 0.4 mm |
| solved joint offsets | joint 3: +3.7 degrees, joint 5: -3.6 degrees, others under 1 degree |

**The check that mattered: a hover test.** The tool was sent to 6 cm above the board's centre
and the wrist camera, which sees both the fingertips and the board, measured where the tip really
was.

![The arm at the hover pose, from the overhead camera](images/hover_overhead.jpg)

![The wrist camera's view at the hover pose: fingertips over the board](images/hover_wrist_view.jpg)

![The same moment from the D435: colour, brightened, and its depth](images/depth_at_hover.jpg)

| fingertip against the joint angles | |
|---|---|
| forward | 14 to 20 mm short |
| sideways | 11 mm |
| height | 19 to 29 mm too low |

The solved offsets point the right way (they predict 16 mm) but do not explain all of it. A pick
aims a few millimetres above the table, so this error would drive the jaws into it. **Picking on
the real arm is on hold until this is fixed.** Suspects: joint zeros taken from end-stop midpoints
of printed parts, backlash and flex under gravity, and a calibration that only covered a narrow
set of poses.

### The viewer and the annotated pictures

![Before: RViz, with the two camera panels added by hand after every launch](images/rviz_before_rerun.jpg)

![The Rerun viewer after a server restart](images/rerun_viewer.jpg)

![What the agent sees before a pick: the jaws at hover (yellow) and grasp (orange), drawn on the camera picture](images/annotate_grasp.jpg)

## 3 December: a benchmark, and this record

**A benchmark that can be repeated** (`scripts/bench.py`): twelve seeded pick-and-place trials in
the practice world, scored against its ground truth. It was run on main as it was before PR #8 and
on PR #8.

| | found all boxes | picked | placed | place error | time per trial |
|---|---|---|---|---|---|
| before PR #8 | 9 / 12 | 12 / 12 | 9 / 12 | 4.2 mm | 27 s |
| PR #8, grasp planner | 9 / 12 | 12 / 12 | 9 / 12 | 3.0 mm | 33 s |

**What it showed.** The grasp planner did not raise the success rate: both fail the same three
trials, two because the look missed a box and one because `place` only tries a straight-down
approach. So the next work on success rate belongs in perception and in `place`, not in grasping.
The benchmark does not yet have boxes close together, which is what the planner's collision checks
are for, and it does not measure the agent looking at annotated pictures.

**Decision: keep a written record and benchmark every change.** This file, `how-it-works.md` and
`benchmarks.md` are kept up to date as part of each change, and runs are screen-recorded
(`scripts/record_view.sh`). Alternative: reconstruct it all before the presentation. The first
benchmark already paid for itself by contradicting an assumption.

## 4 December: one answer to "where is the tool" (PR #10)

**What changed.** A new module, `rua_agent/arm.py`, is the arm model
([how it works, section 8](how-it-works.md)). Its interface is `pose(q)` (the tool's true pose
for encoder angles), `reach(pos, quat, seed)` (encoder angles whose true pose is the one asked
for) and `true(q)`, with the joints' names, limits and link chain. The calibrated joint offsets
are applied inside it and nowhere else. Behind the seam are two adapters: `MoveItArm` (MoveIt's
robot model and IK service) and `ToyArm` (four joints in plain Python, for tests without ROS).
The harness's own `fk`, `_ik`, `_fk_off`, `_q_cal` and `_q_true` are gone: every caller asks the
arm model.

**What was wrong before.** "Where is the tool" had two answers. The offsets that `calibrate_scene`
solves were added by hand in seven places (what is drawn and what perception masks), and not in
planning, IK, the workspace check, `observe()` or the tool position a plan reports. The picture
showed the tool in one place and MoveIt moved it to another, about 16 mm apart on the real arm.
And the harness could not be built without MoveIt, so none of this could be tested offline.

| decision | alternatives considered | why | what it gave |
|---|---|---|---|
| `reach` compensates for the offsets: solve for the true angles, subtract the offsets, command that | apply the offsets only to what is drawn, as before, and fold them into the servo zeros by hand | the picture and the motion must agree, and a pick aims a few millimetres above the table | landing error 8.2 mm to 2.0 mm (below) |
| On a calibrated arm the harness walks a straight line itself, a `reach` every 5 mm; Pilz only while all offsets are zero | start Pilz from the true angles and take the offsets out of its trajectory (needs a start state in `ros_client.plan_line`); send Pilz a shifted goal (the line bends, and a 7-joint arm need not end where asked) | every step of the walk is an exact `reach`, and the walk already existed as the fallback | line error 5.1 mm to 1.9 mm |
| Named poses and joint goals stay encoder angles | shift them by the offsets too | they name a joint configuration, not a tool pose | unchanged |
| A toy arm as the second adapter | a mock of MoveIt | a real second adapter proves the seam, and its kinematics are 10 lines | 7 offline tests with no ROS running |

**The measurement** (`scripts/landing.py`): the practice world with 1.5 degrees hidden in each
joint's zero, `calibrate_scene`, then the tool sent to twelve poses and down a 3 cm line from
each. Error is the practice world's true tool position against the position asked.

| | before (`cb44f28`) | with the arm model |
|---|---|---|
| pose goal, 12 poses: median, worst | 8.2 mm, 12.8 mm | 2.0 mm, 3.7 mm |
| 3 cm line down, 10 lines: median, worst | 5.1 mm, 10.7 mm | 1.9 mm, 2.8 mm |
| `observe()`'s tool position against the truth: median, worst | 5.7 mm, 11.6 mm | 1.0 mm, 1.3 mm |

What is left is the first joint's hidden 0.3 degrees, which calibration cannot see, and the IK
tolerance. Two of the twelve lines were out of reach in both runs.

![The tool asked to a point (cyan) in the practice world with hidden joint errors: before, it lands 8 mm away; with the arm model, on it](images/arm_model_landing.jpg)

**Tests.** 21 offline (14 before; 7 new in `test_arm.py` on the toy arm) and 33 with the stack
(26 before), all passing.

**Benchmark** (offsets are zero in this world, so it only checks that nothing else changed): 8 of
12 placed against 9 of 12 on the base, run in the same session. The one trial that differs
(trial 4) is **not explained**. Replaying its layout, the base found a hover pose in 4 of 4 tries
and the arm model in 0 of 6, but the base's hover plan also failed once in 5, and the laptop's
battery was at 5 % by then, with a 0.2 s limit on each IK call. Until this is replayed on mains
power, "zero offsets means identical behaviour" is not proven. See [benchmarks.md](benchmarks.md).

**What went wrong.**

| what | cause | correction |
|---|---|---|
| The work was stopped half-way (a background agent was stopped) and resumed by a second one | | saved as a WIP commit; the second agent kept the design and finished it |
| A grasp that hits something reported its contacts at the encoder angles, although the reach before it had been checked at the true ones | left over from the first half | `_reach` asks at `arm.true(q)` |
| The first benchmark run with the change gave 7 of 12 at 43 s per trial | run on a MoveIt that had served the test suite before, and on battery | discarded; every run on a fresh stack; the base run again in the same session (39 s per trial for both) |
| The first target set for the landing measurement had four poses out of reach | chosen by eye | probed for reach first |
| No screen recording of the benchmark | no Rerun window was open, and the agent ran in the background and could not ask | none: there is no clip for this entry |
| The benchmark with hidden joint errors after calibration, and the replay of trial 4, were not done | the laptop's battery ran out | open items 10 and 11 |

**Not tested.**

- **Nothing here ran on the real arm.** With a saved calibration (`~/.rua/calib/<robot>/robot.json`)
  the real arm's motion is now shifted by the solved offsets, and every straight line is the
  harness's own walk, not Pilz. The first real calibration's offsets (joint 3: +3.7 degrees,
  joint 5: -3.6 degrees) were judged suspicious: **recalibrate, or delete that file, before
  trusting a motion.**
- MoveIt still plans and checks collisions at the encoder angles. `reach` checks its answer at
  the true angles, so near the table the two can disagree and a plan can be refused. Not measured.
- Pick and place with hidden joint errors after calibration (only tool landing was measured).
- `plan_swivel` and the wrist camera's pose with offsets that are not zero.

## 5 December: the plan's rules as their own module (stacked on PR #10)

Candidate 2 of the 4 December architecture review. The rules that make the harness "the only door"
(a plan is refused if the tool leaves the workspace box or moves too fast, if it is older than two
minutes, if the scene changed since, or if the arm moved) were inline in two methods that also
built and sent ROS messages, and a plan's private parts (`"_qs"`, `"_names"`, `"_traj"`, `"_tcp"`)
were read in four other places.

**What changed.** `rua_agent/plan.py`: a `Plan` holds the path (encoder angles, times, the true
tool pose at each point), checks it when it is made, and answers `refusal(q, scene, now, ...)`. The
harness keeps the ROS side: building the trajectory, the last collision re-check against MoveIt,
the operator's prompt and the execution. Every message the agent sees is unchanged.

**Decision.** A plain class over joint angles and poses, not a module that also re-checks
collisions: that check needs MoveIt's current scene, so it stays in the harness, fed by
`plan.waypoints()`. Alternative considered: leave the rules in place and only stop the private keys
leaking. That would not have made the refusals testable.

**Measured.** Every refusal now has an offline test: 26 offline tests pass (21 before, 5 new). The
code is 35 lines shorter in the harness.

**Not tested.** The simulator suite and the benchmark did not run: the real arm was plugged in, and
the rule is no simulator while it is. The refusal messages the simulator tests look for were checked
by hand against the new code.

### Each camera as one module (candidate 3)

A camera's state was spread over nine attributes on the harness (`cam`, `wrist`, `overhead`,
`cam_model`, `T_base_cam`, `T_base_overhead`, `T_tcp_wrist`, `depth_bias`, `_view_maps`), read and
written 45 times in four files, with 8 branches on the camera's name. Adding the overhead camera on
2 Dec had touched six places and produced two bugs.

**What changed.** `rua_agent/cameras.py`: a `Camera` holds its picture source, its lens, its depth
bias and where it is (`pose(tool)`: fixed in the world, or riding on the tool by its calibrated or
nominal mount), and gives the viewer its undistorted picture. The harness keeps `cams`, one per
name. Afterwards none of the nine attributes remain, and 3 name checks remain, all in
`calibrate_scene` choosing which camera watches the gripper tag.

**Bugs this removed, found while moving the code:**

- `calibrate_wrist` asked for the wrist camera's calibrated pose before finding it, so it could
  never run the first time. It now asks only that the camera exists.
- The depth bias was applied to whichever camera's depth was asked for, not only the scene
  camera's, and `calibrate_depth` re-fit on top of the old bias. The bias now belongs to its camera,
  and `calibrate_depth` measures raw depth.

**Decision.** One class for both sources (ROS topics and the practice world), with the practice
world's `rgb()` and `depth()` taking the same `fresh` argument as the ROS camera's. Alternative:
leave the attributes and only gather the name branches into one function, which would have kept
the state spread out.

**Measured.** 30 offline tests pass (26 before, 4 new in `test_cameras.py`). The harness files are
20 lines shorter.

**Not tested.** The simulator suite and the benchmark: the real arm was plugged in. Not run on the
real cameras either. The harness's refusal messages for a missing camera are unchanged.

### Each harness call declared once (candidate 4)

Which harness methods cross the wire was written down in three lists that had to agree by hand:
`harness.API` (what the server allows), `sdk.PRIMITIVES` (what `ep.<name>` forwards) and the
`nolock` set in `rpc.serve` with a special case for `view_state` (what does not wait for a running
motion). They drifted several times this week, and once a viewer method named `view` silently
replaced the agent's `ep.view()`. There were also two `HarnessError` classes.

**What changed.** `rpc.CALLS`, one table in the module both sides already import, gives each call
its name, who may call it (`agent`, or `server` for the viewer's `view_state`) and how it waits
(`lock`, `free`, or `idle` for "never waits, and looks again only while nothing else runs"). The
server serves it, `sdk.PRIMITIVES` is derived from it, and the new `test_calls.py` checks it: every
name is exactly one method on `Harness` and its mixins, no `ep` skill hides a call, and no name is
in the table twice. `HarnessError` now lives once, in `rpc.py`. The calls allowed, the lock-free
ones and the refusal for an unknown call are the same as before (compared name by name against the
old lists). The `agent/CLAUDE.md` table gained `ep.view`, `ep.sim_setup` and `ep.sim_truth`, which
the agent could call but were not listed, and lost `rh.footprint`, which does not exist.

**Decision.** A table in `rpc.py`, not a decorator next to each method: the agent's kernel imports
only `sdk.py` and `rpc.py`, never the harness and its ROS imports, so a decorator on the harness
methods would not be readable by the client without asking the server. Alternative considered: the
client asks the server for the list on connect. That would make `ep.<anything>` open a connection
just to say "no such call", and fail without a server where it now fails with the list of calls.

**Measured.** 32 offline tests pass (30 before, 2 new). The three lists and the second error class
are gone; the table and its explanation make the package 4 lines longer overall. Planting the old
`view` clash (a `view` method on `Harness`), an undeclared name, a misspelt wait, or a skill named
`stop` each makes the new test fail.

**Not tested.** The simulator suite: the real arm was plugged in. Every call and refusal it relies
on (including "not part of the API" and `Remote().view_state`) was checked by reading against the
new code.

### The scene model owns its own state (candidate 5)

What the harness believes is on the table was split over two objects. Perception's `Tracker` held
the objects (perceived, agent-defined, forgotten places); the harness's scene code held the object
in the jaws, the touch set and what MoveIt had been sent, and wrote into the tracker's dictionaries
directly to forget an object or to drop what an agent's box replaced. `_mirror` worked out what had
changed and sent it to MoveIt in one function, so none of that could be tested without MoveIt. The
rule for what a released object stands on was written twice, once in `detach` and once in the
practice world.

**What changed.** `rua_agent/scene_model.py`: a `SceneModel` (the old `Tracker`, moved out of
`perception/boxes.py` and renamed) holds all of it: the objects, `held`, `touch`, and what MoveIt
has. Its interface: `update(dets, now, unseen)` for one look (the bookkeeping for objects the camera
cannot see moved in from `_perceive`), `add` an agent's object, `forget`, `allow_touch`, `attach`,
`carry` (the held object follows the tool), `detach` (onto what is under it, or the table),
`clear`, `obj` (the "unknown object" refusal), and `changes()`, which returns what MoveIt's copy
lacks as plain data, `(ids to remove, objects to add)`. The harness's `_mirror` is now three lines
that turn that into collision objects and send them. No caller writes the model's dictionaries.
The practice world drops a released box with the same `stands_on` function. Object ids, states,
what MoveIt is sent and in which order, `scene_version` bumps and every message are as before.

**Decision.** The stands-on rule is shared: read side by side, the two copies were the same rule
(over the footprint, at most 2 cm under the underside, highest top wins), differing only in the
type of box and in measuring heights from the table. Alternative: keep the practice world's own
copy, so the world's physics stays independent of what the harness believes. Rejected because the
copies could drift apart without anyone deciding it, and the practice world's physics is described
as exactly this rule. The ROS messages stay in the harness, and only the sending is a step there:
the review judged the seam hypothetical (one adapter, MoveIt), so there is no backend interface.
The checks before an attach or detach that need the arm (how far the object is from the jaws) and
the messages to MoveIt stay in the harness, in the same order as before, so a refused scene update
leaves the model as it was.

**Measured.** 39 offline tests pass (32 before, 7 new in `test_scene_model.py`: forgetting, an
agent's box replacing a perceived one, attach and detach onto a mat and onto the table, the
stands-on rule, `changes()` reported once and only past 4 mm or 4 deg, the held object kept out of
the world copy, and `clear`). The practice world's release was checked by hand: a box let go over
another lands on its top, elsewhere on the table. `scene.py` is 60 lines shorter, `boxes.py` 77; the
new module is 202 lines with its explanations, 63 more in the package overall.

**Not tested.** The simulator suite and the benchmark: the real arm was plugged in. Every scene
behaviour the simulator suite relies on (pick and place keeping the object and its id, stacking,
forget then reperceive, `define_object` with an id, `segment`'s refusal, the stale-plan refusal
after `define_object`) was checked by reading against the new code. While checking, collecting the
simulator suite with pytest made it try the harness port once at import (it connects to see whether
a server is up); nothing was sent beyond that probe.

### Practice world and real world behind one seam (candidate 6)

The harness asked "am I in the practice world?" by testing `self.world is None` in 10 places in
three files (23 uses of `self.world`): before and after the gripper moved, to keep the practice
arm in step, to skip loading and saving calibration files, for calibration's targets, for the
settle pause between calibration views, for whether a measured table replaces the config's, and in
`sim_setup` and `sim_truth`.

**What changed.** `rua_agent/world.py` names what genuinely differs and nothing else: `follow`
(keep the world's arm in step), `jaws` (where the jaws will stop), `calibration_targets`,
`saves_calibration`, `settle_s`, and `practice()` / `truth()` for the two practice-only calls. Two
adapters implement it: `RealWorld` (the servo decides where the jaws stop, the files keep the
calibration; also a server started without a practice world) and the practice world, `SimWorld`,
which gained those few members. `self.world` is now always one of the two, never `None`. Motions,
jaw results, calibration files, refusals and their order are as before: the real world's `follow`
does nothing and does not even read the joints, and its `jaws` returns the opening asked for.

**Decision.** The practice world is its own adapter, not wrapped: it is already the camera source
behind `cameras.py`, and a wrapper would have forwarded a dozen attributes the scripts and tests
read (`joint_offsets`, `T_tcp`). Whether calibration lives in files stays one flag,
`saves_calibration`, that `_init_calib`, `_save` and the table update read, rather than a storage
adapter with load and save: candidate 7 restructures calibration's storage and can replace the
flag with a store per world. Alternative considered: move `sim_setup`'s world side into the
adapters as `setup()`, the real one refusing. Rejected because the refusal must come before the
"open the gripper" check and before the scene model is cleared, so `sim_setup` asks
`world.practice()` first and then works on what it gets.

**Measured.** Branches on which world: 10 before, 0 after; 3 branches on `saves_calibration`
remain, each asking the world a question. `self.world` appears 13 times in the harness files.
44 offline tests pass (39 before, 5 new in `test_world.py`: the practice jaws stopping on a 3 cm
box at 60 % and holding it, the box riding with the jaws and dropping when they open; the real
world passing the opening through without reading the arm; calibration saved and loaded only in
the real world; calibration targets from the config or the practice world, with its refusal
without targets; and `sim_setup` and `sim_truth` refusing in the real world in the same words).
The three harness files are 6 lines shorter; with the new module the package is 48 lines longer.

**Not tested.** The simulator suite and the benchmark: the real arm was plugged in. Every
practice-world behaviour that suite relies on (jaws that hold and stall in `pick_verified`,
`sim_setup` with and without targets, `sim_truth`, `calibrate_scene` with `targets=True`, the
refusals) was checked by reading against the new code and by the offline tests. Not run on the real
arm either; its path through the gripper and calibration is the same code with `RealWorld`'s
constants.

### A calibration store, and the next calibration pose as a pure function (candidate 7)

The review marked this one *Speculative*: calibration itself is still 2 to 3 cm off, so the code
around it may change again. It was kept small. Calibration results were read in `_init_calib`,
written through `_save` (7 calls) and one file was deleted by path in `calibrate_scene`, with the
practice world's "saves nothing" as the flag `world.saves_calibration` in three branches. Choosing
the next calibration pose (random candidates; the marker facing up while there are fewer than four
sightings; then facing a rough camera fitted from them) was inline in `calibrate_scene`, and neither
it nor `_advice_scene` had a test.

**What changed.** `rua_agent/calibration_store.py`: `load()`, `save(name, data)`, `drop(name)`, with
two adapters. `Files` writes `<workdir>/calib/<robot>/<name>.json` exactly as before (same names,
`indent=1`, `saved_at`, the same `calibration from ...` line at start); `Memory` keeps the practice
world's results for the run. The world hands out its store, `world.calibration_store(dir)`. The
flag had a second meaning, "the measured table replaces the config's", which is not about storage:
it became `world.table_z`, the table's height when the world knows it (the practice world's,
already there) or None for the real world, where calibration measures it. No `saves_calibration`
is left. The pose choice is `next_view(cands, samples, fk, model, marker)` in `calibration.py`: the
first candidate worth a picture, given the sightings so far, the arm's pose function without the
offsets, the camera's lens and the gripper marker; `calibrate_scene` calls it once per pose to try.

**Decisions.** The store loads and saves; it does not hold the results. They stay where they are
used (the camera's pose in its `Camera`, the joint offsets in the arm model, the board and table on
the harness), so nothing else had to change. Alternative: a results object that everything reads,
which would have touched the harness, the viewer state and the cameras for no behaviour gained.
`next_view` takes the candidate iterator rather than drawing its own: the random draws must carry on
across calls for the same seed to give the same poses. It refits the rough camera on each call
instead of caching it per sighting count: the same numbers, a few milliseconds more per pose against
a MoveIt plan per pose. Not done: splitting the rest of `calibrate_scene` (the temporary swap of the
scene camera's pose, the table update, the report) into pieces. It reads top to bottom as one
procedure, and while calibration still moves under the 2 to 3 cm error it is not worth the churn.

**Measured.** 49 offline tests pass (44 before, 5 new). The new ones: the real arm's `robot.json` of
2 Dec saved again through the store comes out byte for byte the same; a calibration in the real
files' format (all four files) loads into the cameras, the joint offsets, the board and the table
height, with the same start-up line; the practice store; `next_view` (the marker must face up before
four sightings; once aimed, 19 of 20 picks put the marker in the true camera's view where random
poses do in 21 %); and every branch of `_advice_scene`. Checked once outside the test suite: all
four files in `~/.rua/calib/elrobot/` re-saved through the store (into a temp dir) are identical to
the originals, and the old pose loop and the new one pick the same poses for 10 seeds and pose
counts, with and without `normal_tcp`. `calibration.py` is 4 lines shorter; with the 51-line store
and 9 lines in the two worlds the package is 56 lines longer.

**Not tested.** The simulator suite and the benchmark: the real arm was plugged in. What the
simulator's calibration test relies on (`calibrate_scene` with `targets=True` keeping the table at
the config's height, `check_calibration`, `relocalize_camera`, `calibrate_wrist`'s refusal) was
checked by reading against the new code. Not run on the real arm: no calibration was redone, and the
saved files were only read.

## 5 December, 04:00: three arms on one table, and a first test of NormaCore Station

At the venue the table now holds three arms (orange ElRobot, black ElRobot, an SO-101 opposite
them), two RealSenses, two overhead webcams, three wrist cameras and two RPLidar C1. The aim is one
**cell** (see [GLOSSARY.md](../GLOSSARY.md)): all arms and objects in one MoveIt scene, with the
agent choosing which arm does what. Nothing of that is built yet; this entry is the survey and one
throwaway test. The design is still being agreed.

![One frame from each of the seven cameras, after they were aimed at the board taped to the centre of the table](images/cell_seven_cameras.jpg)

**What was found.**

| | |
|---|---|
| Cameras | All seven stream at once on one USB 2 port (webcams as MJPEG 640x480, RealSense colour at 424x240). Both RealSenses see all 27 markers of the centre board, the UGREEN 23, the low webcam 14 |
| Tags | The arms carry different tags: SO-101 102, orange ElRobot 103, black ElRobot 104. The UGREEN reads the ElRobots' tags only when its 720p picture is enlarged twice (they are 20 to 35 px wide) |
| Servo buses | `5B8E113741`: 8 servos, offsets and limits equal to `config/elrobot/elrobot.control.yaml` (the calibrated ElRobot). `5B79018826`: 8 servos, limits 0..4095, never calibrated. `5B91029197`: 6 servos, calibrated (the SO-101) |
| Overload setting | The calibrated ElRobot's lifting joints read 25 %, not the 60 % of its config. Our driver writes its config when it starts; whatever replaces it must do the same |

**The Station test.** NormaCore sponsors the track, so the question was whether their Station can
be the hardware layer under MoveIt instead of our own serial driver. Station 0.1.0-beta.11 ran on
the laptop with only its servo driver enabled (cameras left to the kernel), found all three buses,
and left every servo's torque off. Through its Python client the SO-101's wrist roll was turned 100
steps (about 9 degrees) and back, with torque on that servo only.

| measured | |
|---|---|
| Position writes with no Station calibration | accepted: goal 2185 reached 2176, back to 2091 from 2085 |
| State updates | about 1000 per second for 22 servos, longest gap 17.5 ms |

**Decisions so far**, each with what it was chosen over:

- One MoveIt scene for all three arms (the user's choice), over one harness and MoveIt per arm
  with turn-taking. It costs a combined robot model; it gives collision checks between the arms.
- Station owns the servo buses and a bridge feeds `ros2_control`, over keeping our C++ driver.
  Only one program can hold a serial port, so it is one or the other.
- The existing servo calibrations stay. Station passes raw steps, so our step-to-angle files keep
  working. Station's Auto Calibrate is not to be used: it rewrites the overload threshold and gains.
- The board taped to the centre of the table is the origin of the cell.

**Clip.** `recordings/20261205-035621-station-spike-so101.mp4`: the low overhead webcam during the
wrist turn (6 s; not reviewed).

**Not tested.** Depth streams with all cameras running. Station under load (a trajectory at 50 Hz on
three buses). Any motion of either ElRobot. The bridge itself does not exist yet.

## 5 December, 05:00: the SO-101 planned by MoveIt and moved by Station (branch `cell-stage1`)

Stage 1 of the cell design (`docs/superpowers/specs/2026-12-05-cell-design.md`). NormaCore Station now
owns the SO-101's serial bus, and our C++ serial driver is out of the path for that arm.

**What changed.**

- `rua_agent/servo_map.py`: one arm's step and angle rules, and what the driver writes to a servo
  at start. The C++ driver is the specification, and the tests use the SO-101's own joint file.
- `rua_agent/station_link.py` and `vendor/norma_core/`: Station's Python client (MIT, from
  `rain-droid/norma-core-5`) and a link that keeps the newest register dump of every servo and
  sends register writes. `pixi run station-fetch` downloads Station 0.1.0-beta.11; `pixi run station`
  runs it with only its servo driver.
- `rua_agent/station_bridge.py`: the bridge. Registers in, `JointState` out at 50 Hz; joint commands
  in, goal registers out. `ros2_control` reaches it through `topic_based_ros2_control`.
- `pixi run so101-station` (and `so101-station-rviz`, torque off): the SO-101's MoveIt stack on the
  bridge.
- The harness refuses `execute` and `gripper` when the bridge has not reported fresh servo readings
  for a second.

**What went wrong on the real arm, in the order it happened.**

| what | cause | correction |
|---|---|---|
| The topic-based hardware would not start | it has no `current` state interface, which the SO-101's description exports | the SO-101 has its own control description for Station, `config/so101_station.urdf.xacro` |
| At torque-on the wrist turned 27 degrees on its own; pan, roll and jaws a few degrees | `ros2_control` commands 0.0 on every joint until a controller takes it over. The bridge refused only commands more than 0.5 rad from a joint, so the joints nearer to zero went there | a joint takes no command until one arrives within 0.05 rad of where it is (a controller's first command is the present angle) |
| The arm controller shut itself down | the arm rests with its shoulder at -1.81 rad, 0.07 rad past the lower limit in its joint limits file, and `ros2_control` 4.47 stops a controller whose joint is outside its limits | `config/so101/so101.joint_limits.yaml`: the shoulder's lower limit is -1.85. The servo's own limit is unchanged |
| The controller's reference was 0 on every joint | by default the trajectory controller takes the hardware's last command as the arm's state, and the topic-based hardware starts its commands at 0.0 | `set_last_command_interface_value_as_state_on_activation: false` |
| Still 0 | the arm controller was activated 55 ms before the bridge's first message, so the measured angles it took were the hardware's initial 0.0 | the launch starts the controllers only after the first message on `/robot_joint_states` |
| MoveIt refused every plan: "base_link - table, lower_arm_link - shoulder_link" | the harness had never planned for a real SO-101. Its base mesh reaches the table slab, and folded at rest the forearm lies on the shoulder | the base link may touch the table; that one pair is allowed in the SRDF the launch gives MoveIt |
| `ep.gripper("close")` stopped at 70 % open and said `stalled` with nothing in the jaws | the jaws lagged a one-second close by 0.51 rad; the bridge refused that command as "far from the joint", then every one after it | once a joint is armed, a command is compared with the command before it (0.2 rad), not with the joint |

![The wrist before torque came on, and after: 27 degrees, uncommanded](images/station_wrist_jump.jpg)

Each of the two bridge faults has a test that fails on the old code. Through all of it the shoulder and
elbow never moved uncommanded: the first guard held the joints that were far from zero.

**Decisions.**

- The bridge writes a command when it meets the joint where it is, or carries on from the command
  before. Alternatives: a limit against the joint's present angle (tried; it cannot tell a rogue
  command from a joint that lags), and starting the hardware's commands at the present angles (the
  plugin takes them from the robot description, which is written before the arm is read).
- The SO-101's rest pose is made a valid start for MoveIt (wider shoulder limit, base on the table,
  forearm on the shoulder), instead of asking the operator to lift the arm before every start.
- The SO-101's wider limit and extra allowed pair live in this repository, not in the submodule.
  Stage 2's cell model takes them over.

**Measured**, real SO-101, 12 V, each motion confirmed by the operator at the server:

| | |
|---|---|
| Torque-on, after the corrections | no servo more than 2 steps (0.2 degrees) from where it was, four starts in a row |
| Wrist roll +10 degrees and back, speed 0.2 | reached 9.58 of 10.18 degrees, back to 0.53 from 0.18 |
| `ready` (7.65 s, elbow travels 71 degrees) | largest tracking error 3.52 degrees (elbow); tool 3.5 mm from the plan's end |
| Gripper | close: 0.7 % open; open: 99.4 %; neither stalled |
| Stop (Ctrl-C on the stack) | all six servos torque off |
| Station stopped under the running stack | reported stale within a second, joint messages stop; fresh 6 s after Station is back |
| Offline tests, at the end of the session | 84 pass (49 before) |

![Rest, and the `ready` pose reached through MoveIt, the bridge and Station](images/station_so101_ready.jpg)

![The plan to `ready`, as the harness drew it before the operator let it run](images/station_ready_plan.jpg)

**Clips** (low overhead webcam): `recordings/20261205-044028-station-so101-moveit.mp4` (75 s: the wrist
jump at torque-on) and `recordings/20261205-044359-station-so101-moveit.mp4` (15 minutes: the later
starts, wrist roll, `ready`, the gripper stopping short, `rest`). The gripper's second, full close
is not on a clip: the recording had ended.

**After a review of the whole branch** (a fresh reviewer, read-only), five more corrections, each
with a test that failed first:

| found | correction |
|---|---|
| A gap in the readings disarmed a joint only if a command arrived during it. Power lost while a controller held still, the limp arm moved by hand, power back: the old pose would have been commanded | the gap itself disarms |
| A write that failed (Station reconnecting) raised out of the node: the bridge died mid-motion and never came back | a failed write disarms the arm and is logged; a start that fails partway still ends with torque off; one unreachable arm does not stop the others being switched off |
| The goal at torque-on is read before the start-up writes, and writing a different homing offset shifts the reading: an arm given another arm's joint file would jump | the bridge refuses to start when a servo's stored homing offset is not its joint file's |
| A servo that lost power came back limp, without its start-up settings, and was reported fresh | an arm with a servo whose torque reads off takes no commands, and the status says so |
| The launch's wait for the first reading could end at once (the topic not yet known), and a dead bridge left the stack running on frozen angles | the wait names the message type; the stack stops when the bridge does |

The whole suite then ran against the mock arm and the practice world on their own ROS domain and
port: 101 pass (89 offline, 12 simulator), in 3.6 minutes.

**Not tested.**

- **The corrections from the review have not run on the real arm**: the next start of
  `pixi run so101-station` is their first.
- The benchmark (it needs the Rerun window recorded; not run).
- Either ElRobot on Station. Three arms at once. A long or fast trajectory. A pick.
- Station restarted while a trajectory runs (only while the arm was still, torque off).
- Left as they are, from the review: a joint within 0.05 rad of zero still takes the stray 0.0 at
  start (under 3 degrees); the harness refuses on stale readings at `execute` and `gripper`, not
  at planning; a gripper move asked to take under a quarter of a second is refused by the bridge
  and reads as `stalled`; `station-fetch` checks no checksum.

## 5 December, 06:30: the SO-101 through the harness: calibrated, but no pick yet

The SO-101 on Station, the D435f above the centre board as its scene camera, the wrist camera on.

**Calibration** (`calibrate_scene`, 48 poses visited, 24 views used): 2.28 px; camera 0.69 m above the
base; table 13.6 mm below the base frame, tilted 1.4 degrees; joint zeros off by +2.85 (shoulder),
-1.89 (elbow), +1.43 (wrist) degrees. The jaws drawn at `ready` sit on the real jaws.

**Pick attempts on the pink cube at 33 cm reach: five, none held.** Straight down is out of reach
there, so every grasp leaned at 75 degrees. The wrist camera shows why: the jaws are lined up and
centred on the cube from above, but on the way down they arrive about 1 to 2 cm short of where the
model says, and the cube ends up beyond the closed jaws or is pushed over.

| what | cause | correction |
|---|---|---|
| The first calibration move aborted, "goal_time_tolerance" | stretched out, the arm settles more than 0.05 rad short of its goal under its own weight | the SO-101's controllers keep the 0.3 rad stall abort but no end tolerance, as its own controllers had |
| A grasp at mid-cube height was "outside the workspace" | the table was measured 13.6 mm low but the workspace floor stayed at +8 mm | the floor and ceiling move with the measured table (test) |
| The arm stopped 5 mm from a pose, and a 10 mm correction moved it 5 mm | P 16 and no I gain on every joint | `config/so101/so101.control.yaml`: P 32, I 4 on the arm joints, as the ElRobot's lifting joints. Error at a hover pose 1.7 to 5 mm after |
| Cubes on the board were not found by themselves | they are coloured blocks on a black-and-white pattern | added by pointing at their pixels (`segment`); perception is not changed |

**Not solved:** the 1 to 2 cm shortfall at full reach. It is not in the encoder readings (the reported
tool pose matches the plan): either the arm bends under its weight or the calibration is wrong far
out. Next: a cube within 25 cm, where straight down is possible, and `check_calibration` with the
tag facing the camera at that reach.

**Clip:** `recordings/20261205-053753-so101-first-calibration.mp4` (the screen with the Rerun window,
still recording at the time of writing).

## 5 December, 06:45: SAM 3 perception and the stray boxes in Rerun

Continued the unfinished SAM 3 text-prompt work: the SO-101 asks for `cube` on each look;
point prompting remains available through `segment`, with colour/depth fallback. Depth fills
unpainted faces and constrains the fitted top face. The saved real frame is now a regression fixture.

**Stray boxes:** depth streaks on the bare table passed the absolute 15 mm proposal threshold,
but stood only 3–7 mm above their local neighbours. Those are now rejected using the same local
height measurement as real objects. Regions cut off by an image edge are marked occluded: they
may preserve an already measured box, but cannot create or reshape a whole box. Retention and
detection now share the depth-aware arm outline, rather than retaining things behind an outline
that depth shows the camera sees past. We keep genuinely unseen objects instead of globally
expiring hidden obstacles: dropping real obstacles merely because the arm hides them is unsafe.

**Measured:** before, six objects in one live snapshot, including a false 31×15×12 cm box; after,
two visible objects, the pink and teal blocks, verified through RPC and Rerun MCP. Fresh scene
IDs are `obj1` and `obj2`. Previous perceived collision IDs were removed from MoveIt for the cold
rebuild; the first removal request lacked a frame and was refused, corrected using URDF root
`world`. No controller restarts or motion commands. `rua serve` is running again; its log is
`/tmp/rua-perception-serve.log`.

**Calibration is separate:** the scene camera is calibrated; wrist uses its nominal eye-in-hand
mount and overhead has no pose. Wrist projections are not reliable until `calibrate_wrist` runs.
That routine moves the arm and was not started.

**Checks:** 97 passed, 12 simulator integration tests skipped, 15.25 seconds, on isolated domain
42 and RPC port 16021. Includes real GPU SAM 3 detections and both arm-outline regressions.
Initially a second SAM instance alongside the live server ran out of VRAM and fell back to
colour; rerunning with the perception server briefly stopped exercised SAM successfully.
No practice-world pick/place benchmark or physical grasp/calibration accuracy test this session;
the pink footprint still reads roughly 4×4 cm, so removing ghosts is not proof of grasp accuracy.

**Pictures:** [before](images/so101-perception-before.jpg),
[after](images/so101-perception-after.jpg). Existing recording continued:
`recordings/20261205-053753-so101-first-calibration.mp4`.

## 5 December, 07:01: SO-101 overhead KD-USB lens calibrated; black wrist next

The user's intended cameras are two **KD-USB** webcams, not the UGREEN overhead or the orange
SO-101's Innomaker wrist feed. Fresh direct captures identify the SO-101 overhead at USB path
`1.3.1.2` (currently `/dev/video10`) and the black arm's wrist at `1.3.2.3.4.2` (`/dev/video16`).
Their identical by-id names collide, so use separate by-path identities, resolving the symlink
before giving it to usb_cam. These identities depend on hub ports, not a unique camera serial.

The workcell USB tree disconnected at 06:50 and re-enumerated at 06:52; this initially hid the
additional cameras. Two matching ChArUco boards were visible in the first calibration attempt;
that sample set was discarded and calibration restarted with only the intended board visible.
Board: 9×6 squares, 28.9 mm square sides, 21 mm markers, `DICT_5X5_100`.

**Overhead:** user calibrated and pressed COMMIT. Saved at
`config/so101/kd_overhead_camera_calibration.yaml`, 1920×1080, plumb_bob, fx 692.793 px,
fy 694.073 px, principal point (945.694, 574.263). Log reports 59 collected samples. A ROS
CameraInfo assertion verified live dimensions, K and D match the saved file. Sample archive
preserved at `~/.rua/calibration-samples/20261205-kd-cameras/so101-overhead.tar.gz` before
starting the next calibrator. The calibrator's shutdown exception occurred after saving;
it did not prevent the file or published CameraInfo update.

**Black wrist:** started a separate camera/calibrator on `/black_wrist_kd`, 1920×1080;
COMMIT saved `config/elrobot/kd_wrist_camera_calibration.yaml` at 07:07. Subsequently verified
both saved YAML files have finite lens parameters and match their live CameraInfo dimensions,
K and D at 1920×1080. Wrist samples preserved in
`~/.rua/calibration-samples/20261205-kd-cameras/black-wrist.tar.gz`.
No robot motion. Existing UGREEN/Innomaker calibration files untouched.
The harness still uses its previous camera topics; no extrinsic pose or eye-in-hand calibration
was performed. Overhead reprojection/held-out accuracy and reload after driver restart remain
unchecked. Wide-angle intrinsics are not a measurement of robot pose accuracy.

Pictures: [SO-101 overhead](images/so101-kd-overhead-identification.jpg),
[black wrist](images/black-kd-wrist-identification.jpg).

## 5 December, 07:00: perception with SAM 3, depth and the arm seen past

The pick at 6:30 failed because the cube's box was wrong before anything moved: perception keeps only
coloured pixels, the pink cube has a white, tagged side, and the box was fit to the rest (36 x 24 mm,
centre 9 mm off). The jaws came down on top of the cube. A real frame from the D435f is now a test
fixture (`test/data/so101_two_cubes.npz`); its reference is the cube's top face as depth measures it.

| what | before | after |
|---|---|---|
| Pink cube, colour only | 9 mm off, 36 x 24 mm | colour grown with the depth region that stands up with it, top face from depth: 5.6 mm off, 36 x 31 mm |
| Pink cube, SAM 3 (`perception.segmenter: sam3`, `prompts: [cube]`) | not used | 3.8 mm off, 44 x 40 x 30 mm; repeatable to 1 mm over three looks |
| Pale teal block | not found (chroma 15, below the colour threshold) | found by SAM 3: 52 x 33 x 19 mm |
| Pink cube at `ready` (live) | dropped: the gripper's outline, 17 cm above it, covered it in the picture, and a new object "partly hidden by the arm" is never added | each link's outline is cut where depth sees well below that link |
| The SO-101's overhead webcam | no pose: nothing drawn on it | `relocalize_camera("overhead")` places any fixed camera from the centre board, one picture, no motion |

SAM 3 (transformers 5.24, the cached `facebook/sam3` weights, fp16 on the RTX 5060): 2.3 GB of GPU
memory, 0.4 to 0.7 s a look after a 17 s warm-up. Without a GPU it falls back to colour and depth.
Perception also says now, in `observe()["notes"]`, which regions it found no box for, and which it
did not add because the arm hides them.

![Both cubes found by SAM 3, the boxes over the whole cubes](images/sam3_both_cubes.jpg)

**Not known:** the cubes' true sizes (asked for). Without them, 44 x 40 mm cannot be called right or
wrong. **Not tested:** a pick with the new boxes; the wrist camera (not calibrated: boxes drawn on it
are misplaced, `calibrate_wrist` moves the arm and needs the operator); the benchmark.

## 5 December, 07:35: cameras identified and placed; the SO-101's wrist camera calibrated, poorly

**Cameras.** The operator named all seven, one window at a time (`config/cell/cameras.yaml`, by USB port
or serial). The KD overhead was placed from the centre board with `relocalize_camera("overhead")`:
35 cm up beside the SO-101; the jaws drawn on its picture land near the real gripper. Two RealSenses
on the same USB 2 bus starve each other (3 fps each, driver watchdog errors); the D435 stays off
while the SO-101 works. A RealSense read as a plain video device gives frames cut off, the rest
green: open it through its driver.

**Block sizes.** The operator measured pink 55 x 45 x 30 mm and teal 65 x 45 x 20 mm. Perception
reads 44 x 40 x 30 and 52 x 33 x 19. The camera's scale was checked against the board (squares
from depth points: 29.25 mm against 28.9), and boxes of the measured sizes cover the outlines worse
(overlap 0.78 and 0.64 against 0.94 and 0.96). Unresolved: asked for a second measurement.

**`calibrate_wrist`** (20 poses, 18 used): 38 px RMS, the mount moved 24 mm from the URDF's. The lens
alone fits the board to 0.26 px in one wrist picture, so the error is not the lens: it is the arm's
own pose error at these reaches (1 to 2 cm, as in the failed picks), magnified at 20 to 40 cm from
the board. The result is saved; it is not trusted. The scene calibration of 05:45 ran with the old,
weak servo gains; recalibrating with the new ones is the next thing to try for both.

**Clip:** `recordings/20261205-073328-so101-calibrate-wrist.mp4`.

## 5 December, 08:15: the ElRobots on Station, and the black arm's uncommanded motion

**Calibrated.** The SO-101 again, with its stronger gains (scene 5.45 px through the KD overhead;
shoulder +3.29 degrees; wrist 22 px, poor). The orange ElRobot on Station (`hardware:=station` in its
launch, its own ROS domain 11, harness on port 6031): read-only check by the operator, torque on with
no joint moving more than 2 degrees, scene 4.44 px through the UGREEN with joints 3 and 5 at +4.6
and -3.7 degrees (2 Dec: +3.7 and -3.6, so these are real servo zero errors), the D435 placed from
the board, wrist 28 px (8 views; poor). The pink block's top was re-measured: 45 x 41 mm, perception
44 x 40.

**The black ElRobot moved on its own at torque-on.** Its servos had been calibrated with Station; the
operator's export (`ElRobot-5B79018826-ArchLinux-portable-v2.zip`) gave its ranges and offsets, and
`config/elrobot_black/` was built from them with `elrobot_calibrate.to_driver`. At torque-on joint 1
turned about 49 degrees, joint 2 about 87, joint 4 about 144; torque was switched off within a
minute. The operator checked the arm: no damage.

| cause | correction |
|---|---|
| Station stores a servo's offset register in its own encoding (0xF917 for -279). The bridge decoded it as equal to the joint file's -279, wrote its own encoding (0x917), and every reading shifted by up to 1500 steps | the bridge compares the register itself and refuses to start on any difference; the black's joint file has no `homing_offset`, so Station's calibration is never written over |
| The goal at torque-on was read before the start-up writes (the review of stage 1 named this; it was answered with a check that compared decoded numbers, which this encoding defeated) | the goal comes from a reading taken after the writes |
| After the motion joint 2 sat 1000 steps outside its range; torque on would drive it to its limit | the bridge refuses to start when a joint is more than 100 steps outside its range |

Each has a test that fails on the old bridge (28 bridge tests). The offset writes were in RAM; a power
cycle of the black's 12 V supply restored Station's offsets (read back: 0xF917 ...).

**Clips:** `recordings/20261205-075603-orange-calibrate.mp4`, `recordings/20261205-081408-black-torque-on.mp4`.

**Not done:** the black's torque-on with the fixes, and its calibrations. The SO-101's and orange's
wrist calibrations are poor (22 and 28 px) and not understood yet.

## 5 December, 11:10: the black ElRobot calibrated, with both cameras watching its tag

**What went wrong on the way, and the fix each time.**

| failure | cause | correction |
|---|---|---|
| MoveIt refused the start state | the arm was folded tight, joint 4 at 98 degrees, in self-collision | the operator unfolded it by hand |
| `TIMED_OUT` on long moves at speed 0.15 | the ElRobot's servos run slower than MoveIt's time estimate | `allowed_execution_duration_scaling: 2.0` in the bringup |
| state tolerance abort on joint 7 (0.304 > 0.3 rad) | the wrist roll lagged | joint 7 P32 I4, as the SO-101's joints |
| `goal_time` abort at the end of a move | the arm sags a few mrad under gravity | goal tolerances removed (the trajectory tolerance 0.3 stays) |
| rms 7.2 and 6.1 px, over the limit of 6 | poses near the edge of reach | a narrower workspace for the black (x -0.05..0.30, y ±0.30) and `max_rms_px` per run (7) |
| rms 23.1 px | the UGREEN moved during the run (two pictures compared) | the cameras were fixed in place; see below |

**Decision: both cameras watch the tag.** Before, the overhead camera watched the gripper's tag and the
scene camera was placed from the board alone. The new solve (`solve.eye_to_hand_multi`) fits the joint
offsets, the tag's mount and every camera with at least 6 sightings at once, so the D435 is placed by
the arm's own motion as well as by the board. Alternatives: keep the board-only placement (one picture,
but any board error goes straight into the D435's pose), or calibrate each camera separately (two runs
of arm motion, and two answers for the same joint offsets). Result: rms 5.13 px over 32 UGREEN views;
the D435 2.52 px over 25 views. Joint offsets 2 +5.4, 3 -2.2, 5 -3.9, 6 +2.0 degrees.

**Cameras moved.** The operator moved both RealSenses and fixed the UGREEN. Live views with the board's
corner count on each (`camera aiming` recording in Rerun) helped place them. Only camera poses change
when a camera moves: each is placed again from the board, with no arm motion. The SO-101's D435f came
back 0.6 mm from its old pose and its KD overhead 5.3 mm, but the check after it fails: the SO-101's
tag is 36 mm from where its model puts it. The SO-101 itself has probably moved relative to the
board, so it needs `calibrate_scene` again. The orange's cameras could not be placed: the D435 and
UGREEN now publish on the black's ROS domain 12, and the orange's harness runs on 11.

**Wrist:** 17.9 px over 17 of 20 views (SO-101 22, orange 28). At 10 to 30 cm from the tag, 18 px is
about 5 mm of arm error; the camera's lens fits to 0.26 px, so the arm is the limit, not the camera.

**Webcams:** none has autofocus. The KD-USB cameras shipped with `exposure_dynamic_framerate` on,
which slows them in dim light; `config/udev/99-rua-cameras.rules` keeps it off (install with sudo).
The real limit is one USB 2 bus shared by four cameras: 8.5 to 12 frames a second at 1080p.

![The black's jaws drawn on the UGREEN's picture after the calibration](images/black_jaws_ugreen_after_two_camera_calib.jpg)
![The same on the D435's picture](images/black_jaws_d435_after_two_camera_calib.jpg)
![The camera aiming view](images/camera_aiming_view.jpg)

**Clip:** `recordings/20261205-110734-black_wrist_calib.mp4` (the scene calibration was not recorded).

**Not tested:** a pick with the black; the SO-101 and orange after the cameras moved.

## 5 December, 11:45: the SO-101 calibrated again; the orange's cameras placed through a relay

**The SO-101's failed check had a different cause.** Its arm stack (Station bridge, ros2_control,
MoveIt) and its wrist camera had stopped; its harness server was still answering from old readings,
and a server started before `max_rms_px` existed refused the option. Stack, wrist camera and server
were started again; torque on moved no joint more than 6 steps (0.5 degrees). A screen recording from
05:37 had never stopped (4.5 GB); stopped by its PID.

**SO-101 scene calibration, both cameras watching the tag:** 5.25 px over 32 KD overhead views, the
D435f 2.16 px over 17. Shoulder lift +3.09 degrees (this morning +3.29), elbow -1.2. Table at -7.7 mm,
tilted 0.4 degrees. The jaws drawn on the D435f's picture sit on the fingers.

**The orange and the shared cameras.** The D435 and UGREEN publish on the black's ROS domain 12; the
orange runs on 11. Moving the orange to 12 was asked for, but both ElRobot stacks use the same node and
topic names (`/move_group`, `/controller_manager`, `/joint_states`, `/station_bridge`), so on one
domain each would command the other's arm. Decision: relay the five camera topics from 12 to 11 (a
40-line rclpy script with one context per domain, in the scratchpad) until stage 2 gives every arm its
namespace. Alternatives: namespace the ElRobot launch now (that is stage 2's work), or compute the
orange's camera poses offline from the black's (a second code path for the same thing). Through the
relay the D435 arrives at 9 frames a second, the UGREEN at 4 (1080p raw over the loopback).

The orange's stack was also down; it was started read-only (torque off) so the harness sees its real
joints. The D435 moved 41 mm and the UGREEN 209 mm from their old poses; the check: the orange's tag
3 mm (6 px) from where its model puts it.

![The SO-101's jaws on the D435f's picture after the calibration](images/so101_jaws_d435f_after_recalib.jpg)
![The orange's jaws on the D435's picture, through the relay](images/orange_jaws_d435_after_cameras_moved.jpg)

**Clip:** `recordings/20261205-111354-so101_recalib.mp4`.

**Not tested:** the SO-101's wrist camera after its recalibration.

**Then:** the relay was slow (UGREEN 4 Hz, D435 9 Hz). Passing raw bytes alone made it worse (1 Hz):
the subscription was best effort, and a 6 MB picture lost any of its fragments is dropped whole.
Reliable subscription, raw bytes, and the UGREEN in its own process: D435 colour and depth 15 Hz (its
full rate), UGREEN 7 Hz (enough to watch the tag). The operator moved every orange joint by hand with
the readings following; torque on: all 8 servos on, both controllers active, the bridge refused three
commands of 0.0 rad that ros2_control sent before its first reading (as designed), and no joint moved
more than 2.2 degrees.

## 5 December, 12:30: stage 2, the cell as one robot model

The plan: `docs/superpowers/plans/2026-12-05-cell-stage2-single-model.md`. Decision by the user: one
URDF, one move_group and one harness for all three arms (the alternative, a thin layer over the three
running stacks with the other arms as obstacle boxes, was about half a day but cannot plan two arms
moving at once). Work is on the branch `cell-stage2`.

**Task 1, the ElRobot's model takes a prefix.** `elrobot_arm.xacro` is now a macro
(`elrobot_arm prefix`); its ros2_control block takes the prefix and the two topics of the Station
bridge. The single-arm model is unchanged: same links, joints and origins as before (a test compares
with the saved URDF), and the whole harness suite passes on its practice world (118 tests, own ROS
domain 31, port 6051, own working folder so the real calibrations in `~/.rua` cannot be written).

**Task 2, the cell's model (`src/rua_cell`).** `cell.urdf.xacro`: `world` is the cell frame (the
centre of the board, z up); each arm hangs under it by `<arm>_root`, its own single-arm frame, at the
pose in a bases file. `scripts/gen_cell_config.py` writes the SRDF, the six controllers, kinematics
and limits from the single-arm files with each arm's prefix, so there is one source for them. Groups:
`orange`, `black`, `so101`, their grippers, the three pairs and `cell`. No pair of links on two
different arms is exempt from the collision check (a test). Decisions: the generator instead of
hand-written copies (three arms, two of them the same model: copies would drift); gripper controllers
keep no path tolerance (the jaws stop on the object); ros2_control's command clamp is left off for the
cell, as the ElRobots have never run with it. Today's calibrations put the arms' bases at
(-0.22, -0.37), (0.15, -0.37) and (0.00, 0.39) m from the board's centre, the two ElRobots facing the
SO-101.

**Task 3, where each arm stands.** Every arm's `calibrate_scene` found the same board, so its base
in the cell is the inverse of where it saw the board (`scripts/cell_bases.py` writes
`config/cell/bases.yaml`). The ChArUco frame has its origin at a corner and z into the table; the cell
frame is its centre with z up. From today's calibrations: orange (-0.218, -0.372, +0.003) m at 86.7
degrees, black (0.149, -0.377, -0.013) at 84.8, SO-101 (0.000, 0.390, +0.006) at -90.1. The black
stands 1.3 cm lower and 1.8 degrees tilted by its calibration; not yet checked with a ruler. An arm
without a calibration stops the script, which names it and writes nothing.

**Task 4, the cell's launch.** `pixi run cell-mock` (no arm moves; own ROS domain) and `pixi run cell`
(Station, torque on; `RUA_CELL_ARGS="so101_hardware:=mock"` for an arm that is away). One ros2_control
with a hardware block per arm, six controllers, one move_group, one Station bridge for the arms on
Station, controllers started after the first reading of every real arm. The launch refuses to start
without a base pose for every arm. On mock hardware (domain 31): each of `orange`, `black`, `so101`
plans alone, with only its own joints in the trajectory; `orange_so101` plans both arms in one
12-joint trajectory; a black pose that reaches into the orange is a collision between the two arms
and a plan to it fails, while the same pose turned away plans. What went wrong: my first collision
goal fixed 4 of the black's 7 joints and MoveIt planned to it, by turning the free wrist joints until
the camera cleared the orange; the goal now fixes all seven. Not tested: Station hardware in this
launch (Task 10, with the operator).

**Task 5, the ROS client per arm.** The gripper action, the two halt topics and the gripper joint's
name were fixed strings in `ros_client.py`, and the age of the servo readings was one number for the
whole bridge. They now belong to an `ArmLink` per arm (`MoveItClient.arm(name, controllers,
gripper_joint)`); one arm alone gets today's names. `stop()` halts every registered arm's controllers.
In the cell a stale orange no longer blocks the black: each arm follows its own entry in the bridge's
report. 118 offline tests pass.

**Task 6, one harness per arm inside the cell.** `Harness(..., arm_name, prefix, shared, T_world_base)`.
Positions in and out are in the cell frame; the workspace box, the tool's heading and the grasp
approach are worked out in the arm's own frame through its base pose (the identity for one arm
alone, so the single-arm harness is the same code). The scene model is one for all arms, with a held
object and a touch set per arm; an arm's look only forgets objects in its own part of the table.

Decisions. (1) Cameras are per arm, not shared: an arm's camera pose, joint offsets and base pose come
from one solve and agree to a few mm, while two arms' calibrations of the same camera disagree by 1
to 1.5 cm today (the black's base came out 1.3 cm low and 1.8 degrees tilted). Sharing one camera pose
would put that error into every pick. Cost: the same object seen through two arms' calibrations sits
a few mm apart, and the last look wins. (2) Calibration is refused inside the cell and stays on the
single-arm stacks: the files stay in the arm's own frame, and the riskiest code keeps one path.
(3) The practice world stays single-arm.

Measured: 133 offline tests; the single-arm practice world suite unchanged (145 pass, own domain 32);
on the cell's mock stack the orange planned and moved to a cell-frame point while the black stayed,
each gripper answered for itself, an object defined through the orange was in the black's list, and
the SO-101 refused a point 0.54 m ahead of its own base. What went wrong: the black's first plan was
refused as leaving its workspace at t=0; its narrowed calibration box (x up to 0.30 m) does not
contain the mock's all-zeros pose (0.35 m ahead). The box is right for the real arm, not a fault.
Not tested: perception through a camera in the cell (needs the real cameras).

**Task 7, the `Cell`.** `rua serve --cell` builds one harness per arm of `config/cell/cell.yaml` on the
cell's MoveIt stack; the kernel then has `cell` in place of `ep`: `cell.orange`, `cell.black`,
`cell.so101` each with every call and skill of `ep`, and `cell.describe()`, `objects()`,
`who_reaches(ref)`, `handover(a, b)`, `stop()`. A call's name carries its arm on the wire
(`orange.plan_pose`). Rules between arms: every plan records where the other arms' joints were, and
is refused once one has moved more than 0.5 degrees; one arm moves at a time. An arm's base pose is
read from the running robot model, so the harness cannot disagree with what MoveIt plans with.

Measured on the mock stack (9 live tests, 139 offline): turning the orange 20 degrees leaves the
black's and the SO-101's joints exactly where they were; the SO-101's tool is reported in the cell
frame, in front of its base at (0, 0.39); an orange plan made before the SO-101 moved 10 degrees is
refused, naming the SO-101; `stop` from a second connection cuts a 10 s orange move short. Handover
points found: orange to SO-101 at (-0.11, 0.01), orange to black at (-0.035, -0.37). What went
wrong: my stop test first passed for the wrong reason: it used the black, whose mock rest pose is
outside its narrowed box, so its plan was refused before it moved and the test took that refusal for
a stop. It now uses the orange and checks that the move began and did not arrive.

**Task 8, several arms in one plan.** `cell.plan_together({arm: goal})`, then `cell.execute(id)`. A goal
is a named pose, joint angles or a tool pose; each tool pose is turned into that arm's joint angles
by its own reach, and MoveIt plans one joint-space trajectory for the SRDF group that is exactly those
arms, checking them against each other along the whole motion. Each arm's tool path is checked
against its own box and speed cap. Limits, stated to the agent in the call's text: no straight tool
lines, and no reaction: if one arm falls behind, all stop. Measured on the mock stack: the orange to
a tool pose and the SO-101's first joint to 25 degrees in one plan; half-way through both were under
way; the orange ended within 5 mm, the SO-101 within 0.5 degrees. A goal one arm cannot reach is
refused by that arm's name. 10 live tests, 142 offline. Not tested: two ElRobots together (the
black cannot move in the mock cell), and anything on the real arms.

**Task 9, skills for varied tasks, the viewer, the agent's guide.** From the user during the work: tasks
vary, so hover, descend, grasp, ascend is one pattern among many (the example: two ElRobots screw a
nut onto a bolt, one holding the bolt from the side with its head on the table). Added: `grasps(id,
side=True)` (level approaches from the arm's own side), `allow_contact(a, b)` (a held part may rest
on the table or on another part), `twist(turns)` (the screwing loop on the last joint, with
regrasps), `look_for(words)` and `cell.find(words)` (objects never seen before, from SAM 3's
outlines), `cell.pass_object(id, to)`. `agent/CLAUDE.md` has a section for the cell and one on
working out the steps of a task, with the nut and bolt as the worked example. The viewer gets the
three twins from the one URDF, each arm's workspace box in the cell frame, and the border of the
visible area: where the edge of each scene camera's picture meets the table.

**A fault found: the held object was never in the harness's own collision checks.** Testing
`allow_contact` on the mock cell, a held bolt was pushed 15 mm into the table with no refusal, with
or without the allowance. Cause: `GetStateValidity` and `GetPositionIK` were sent a robot state not
marked as a diff, and MoveIt then drops the attached objects before it checks. So the path re-check
before a motion runs, and the reach check, ignored what the gripper held, on the single-arm harness
too; straight lines (Pilz) are not collision-checked when planned, so nothing stopped a held part
on a line. Correction: `is_diff=True` on both requests. Measured: the same press is now refused
("something is in the way"), and runs after `allow_contact(bolt, "table")`.

**A second fault, shown by the first fix.** Three single-arm practice tests then failed with "hits
obj1->obj1": an object attached before a server restart was still attached in MoveIt, unknown to
the new server's model. Correction: a server empties MoveIt's scene when it starts (attached
objects, then world objects), as its own model is empty. After it: 164 pass on the single-arm
practice world, 12 live tests on the mock cell, 152 offline.

What else went wrong: my `stop` and collision tests ran helper moves at speed 0.5, which from some
poses exceeds the 0.25 m/s tool cap; they run at 0.3. Not tested: the viewer's cell drawing in the
Rerun window (the window shows the real arms; only its data was checked: 22 joints, three boxes),
`look_for` and the visible area with a real camera, `pass_object` and `twist` on anything but fakes.
The visible-area test was written with its code, not before it.

## 5 December, 13:20: the cell on the real arms; the orange's bus reads slowly

**Switch-over.** The three single-arm stacks were stopped by PID with the arms at rest (all torque
off, checked). The cell stack came up read-only first: one Station bridge read all three arms, and
all 22 joint readings matched the single-arm stacks at the same poses. Torque on: no servo moved more
than 6 steps. All seven controllers active. The D435f runs as `/d435f` in the cell (both RealSenses
called themselves `/camera/camera`); wrist cameras are left out of the cell. The cell server loaded
the three calibrations; every arm's jaws drawn on the UGREEN's picture sit on its real jaws
(picture below). The new Rerun window shows the cell: every camera once, the three twins, each arm's
workspace and visible area.

**The black could not plan:** MoveIt called every pose a collision between its first link and the
table, because its calibration puts its base 12.5 mm into the table plane, 1.8 degrees tilted.
Correction: `table_links` in the arm's config (the base and the first link, which turns about the
vertical and never comes nearer the table) may touch the table. After it all three arms' poses are
valid. The black's base height is still to be checked with a ruler.

**The orange stopped twice on the stall guard** (0.3 rad), first on joint 6, then on joint 4. The
second time joint 2 went forward as planned while joint 4 stayed, and the tool came down onto the
table (z = -2 mm). Stronger gains on joint 6 (P 32, I 4) changed nothing. Measured, with a recorder
during a rescue move sent straight to the controller (MoveIt cannot plan out of a pose in
collision): ros2_control commanded joint 4 smoothly from 89.6 to 79.6 degrees over 8 s, but the
servo's goal and position as Station reported them stayed at 3068/3067 throughout, then jumped to
the end value 2 s after the command finished. Station's own per-servo read stamps then showed it:
on the orange's bus servos 1, 2, 5 and 7 had not been read at all in 10 s, servo 6 four times a
second, while every servo on the black's and the SO-101's buses was read 48 times a second. The
servos themselves were healthy (status clear, 31 degrees C, 12.1 V).

**A bridge fault this exposed.** The bridge judged freshness by when Station's message arrived, not
by when each servo was last read, so it passed 10-second-old positions on as fresh and the controller
drove the arm on them. Correction: each servo's own read stamp counts (`StationLink.lag`); an arm whose
oldest servo reading is over 0.5 s old is stale, nothing is written to it and the harness refuses its
motions. Two tests that fail on the old code. After a restart of the stack the orange's bus is read
again, but slowly: 21 to 40 reads a second per servo, gaps up to 0.52 s, so the bridge now reports
the orange stale now and then and blocks its motions, as it should. The black's and SO-101's buses
are unaffected. Not found yet: why the orange's bus is slow. All three adapters hang off the same USB
hub tree (the black's deeper than the orange's), so the servo chain (a connector, the cable, the
board's supply) is the first suspect.

![Every arm's jaws on the UGREEN's picture, from the cell's model](images/cell_all_jaws_on_ugreen.jpg)
![The cell in the Rerun window](images/cell_viewer_first.jpg)

**Clip:** `recordings/20261205-125217-cell_first_run.mp4`.

**Not tested:** any motion of the black or the SO-101 in the cell; the black at its ready pose
(valid now, not run).

## 5 December, 13:30: the orange's bus fixed by reconnecting; the orange moves in the cell

The operator disconnected and reconnected the orange. Afterwards every servo on its bus was read 48
times a second (gaps under 0.06 s), as on the other two. Both ElRobots had lost power (one supply):
the black's joint 3 sagged 390 steps while limp, inside its range, and torque on held both where they
were. The orange then went to its ready pose and back to rest at speed 0.1: every joint within 0.6
degrees of its target, the black and the SO-101 not moved at all (0.0 degrees). Recorded on joint 4
during the move: the servo's reading followed the command within about 1 degree the whole way, where
before the reconnect it had stayed frozen for 10 s. One internal error came after the first move had
finished, during the harness's look; it did not come again and its cause is not known.

**The viewer, checked through Rerun's MCP** (`scripts/rerun_mcp.py`: logs, state, layout, per-view
screenshots). No errors; it reaches its 2 GB memory limit and drops the oldest data, which shortens
the history only. Corrected: the obstacle map was the one-arm map (one base at the origin); in the
cell it is the table from above in the cell frame with every arm's base, workspace and tool. Labels
of the workspaces and visible areas overlapped; they are now the arm's name, and a visible area's
camera shows on hover. The MCP can attach only while the window is on a visible workspace.

A look through the orange's camera found a grey 2 x 2 x 12 cm object at (-0.24, -0.08) that is not on
the table: probably part of an arm not masked out of that camera's picture. Not yet looked into.

![The cell in the Rerun window, corrected](images/cell_viewer.jpg)

**Not tested:** any motion of the black or the SO-101 in the cell; a pick in the cell.

## 5 December, 13:45: the black and the SO-101 move in the cell; the phantom was the black's tag plate

**Moves.** The black to its ready pose (7.9 s) and the SO-101 to its ready pose (12.7 s), each at
speed 0.1, one at a time, after a picture: every joint within 1 degree of its target, and in each
move the two other arms moved 0.0 degrees. Each arm's jaws drawn on its own camera's picture sit on
its real jaws. All three arms have now moved inside the cell.

**The phantom.** A grey box, 2 x 2 x 12 cm, kept appearing in the scene model on empty table. Drawn
on the black's own D435 picture it sat exactly on the plate at the back of the black's wrist camera,
which carries its tag (first picture). Cause: the arm's outline, masked out of the picture before
perception looks, is one chain of tubes from the base to the jaws; the camera mount and its tag plate
branch off it, and their depth was measured as an object. Correction: on a calibrated arm, one more
tube from the gripper's base to where the calibration found the tag (`T_tcp_marker`), radius 3 cm.
The code that took the outline's last tube to be the gripper now finds it by name. Measured: after
nine looks (three per arm) the model is empty, as the table is (second picture). Test:
`test_the_arms_outline_reaches_its_calibrated_tag`.

Decision: the tag's place from each arm's calibration, rather than the camera mount's link in the
URDF: the calibrated pose is where the plate really is (it was mounted by hand), and it is the same
code for all three arms.

![The phantom box on the black's tag plate](images/phantom_black_tag_plate_before.jpg)
![After the fix: no box](images/phantom_black_tag_plate_after.jpg)

**Clip:** `recordings/20261205-132838-cell_black_so101.mp4`.

**Not tested:** perception of a real object in the cell; a pick in the cell.

## 5 December, 13:40: the orange picks the pink cube; then the bridge crashed and every arm dropped

**The pick.** Perception found the pink cube at (-0.25, -0.05), 44 x 43 mm (measured by hand: 45 x
41), and the cyan one beside it; only the orange reaches them. Two boxes not on the table, both at
the edges of the D435's picture (one 17 cm long, through the cyan cube), were taken out with
`forget_object`; perception at the picture's edge is to be looked at. Grasp: across the short side,
pitch 75 (straight down is out of the orange's reach that far out), drawn on the UGREEN and the D435
pictures and checked by eye. `pick` at speed 0.15: the jaws stopped at 72 % open (stalled: something
between them), the cube attached and lifted to 6 cm. The first pick with the cell.

**The crash.** About 30 s later the Station bridge died with `IndexError` in `state()`: Station had sent
one servo's register dump cut short, and the bridge read the speed register past its end. Its exit
shut the whole launch down, and the bridge's last act, as the single-arm driver's, is torque off on
every arm: all three arms dropped, the orange holding the cube. Corrections: a dump shorter than a
full one is no reading (that arm is stale for the moment, nothing moves on it); an error while
reading, reporting or commanding is logged and withheld instead of ending the bridge. Test:
`test_a_short_register_dump_is_a_missing_reading_not_a_crash` (fails on the old bridge).

Open decision: whether an unexpected end of the bridge should switch torque off (today: the arms
drop) or leave the servos holding their last goal (the arms freeze, with no controller).

**Clip:** `recordings/20261205-133848-cell_orange_pick_pink.mp4`.

## 5 December, 14:00: the pink cube picked again, after a check at the hover point

**The miss that was avoided.** With the cube nearer the orange, the grasp was at pitch 75 with the jaws
across left to right; drawn on the D435, one pad overlapped the cube's edge (51 mm open around 44 mm:
3.5 mm a side). The pick was split: to the hover point with the jaws open, then a look. The real tool
was 13 mm off the hover point (first picture). Cause: joint 5's goal was 184.9 degrees, 0.1 degree
inside its servo's range, and the joint stopped at 180.2 (goal 3946, position 3892; joint 6 also at
its end). The robot model's limits are 1.5 degrees wider than the servos' ranges for joints 5 to 7,
so IK may pick a goal the arm cannot reach. Correction: `joint_margin_deg: 5` for the ElRobots: poses
and grasps keep 5 degrees inside every limit (named poses and joint goals are not held to it). Test:
`test_reach_keeps_off_the_ends_of_a_joints_range`. Alternatives: the URDF limits set from the joint
files (two arms with their own ranges in one model, and it would not cover a joint that stalls before
its end), or a goal tolerance (it would only report the miss).

**Then.** The grasp became straight down (joint 5 at 4.4 degrees, every joint at least 6 degrees from
its end). At the hover point the real tool was 1.4 mm off along the jaws' closing direction, 3 mm along
the fingers and 5 mm low (second picture): no nudge needed. Down in a straight line, the jaws stalled
at 71 % (36 mm) on the cube, attached, lifted (third picture). The agent's guide now says to check at
the hover point on two cameras and to `nudge` a few millimetres.

Also: a script that forgot every object not labelled pink or cyan, run while the orange hid the pink
cube, made the model forget the cube's spot for good; only a new server cleared it. And a cube 8 cm
from the jaws is not added (perception takes a blob that near the gripper for the gripper): the arm
went to rest before looking. The cyan cube's shadow is measured as a grey box (the operator saw it);
taken out by hand, to be fixed in perception.

![The tool 13 mm off the hover point](images/pick_hover_13mm_off.jpg)
![On target after the joint margin](images/pick_hover_on_target.jpg)
![The pink cube held](images/pick_pink_held.jpg)

**Clips:** `recordings/20261205-134952-cell_orange_pick_pink_2.mp4`.

## 5 December, 14:20: the handover strip, the SO-101's camera 9.6 degrees off, and a gripper that would not open

**The handover spot.** `cell.handover("orange", "so101")` gave (-0.11, 0.01), but the orange could not
reach it with the cube held (at any pitch). Measured: the two bases are 76 cm apart and each reaches
about 38 cm toward the other; at cube height they share a strip 1 to 3 cm wide (y -0.02 to 0.01 at
x = -0.10), where only a 45 degree tilt works for the orange. The operator chose to try the strip.
Not fixed: `handover` checks reach without the held object and without the joint margin.

**The SO-101's D435f was 9.6 degrees off.** The cyan cube showed 14 cm from where it stood, and only
through the SO-101's camera. Test: the board's centre is the cell's origin by definition, so each
camera should put it at (0, 0, 0): the orange's D435 and UGREEN and the black's D435 did, to 3 mm; the
SO-101's D435f put it at (-0.108, 0.016, 0.025). Its jaws had drawn right on its own picture because a
tilt of the camera barely shows near the arm and grows with distance. First I took the SO-101's board
pose from the D435f instead (wrong: it tilted the table 8.5 degrees in the SO-101's frame, and the
SO-101 stands flat); reverted from the backup (`~/.rua/calib/so101_pgripper.bak-1415`). Then the D435f
was placed from the board, as `relocalize_camera` does: it moved 18 mm and turned 9.6 degrees, and the
board's centre through it is now (0.000, 0.000, 0.000). Cause: this morning's two-camera solve placed
the D435f from 17 views of the gripper tag, all near the arm; nothing there pins its tilt.

**The gripper that would not open.** The orange set the cube down at the strip, but its jaws stayed at
74 %: the bridge refused every 'open' (89 times). The gripper had been disarmed by a moment of stale
readings, and a gripper closed on a cube never meets its command again, so 'open' looked like a jump.
The cube went back to rest in the jaws; the model had it detached on the table. Correction: a gripper
met once takes every command after (arm joints keep the full rule; the gripper keeps the meeting rule at
start-up). Test: `test_a_gripper_closed_on_an_object_can_still_be_opened` (failed first on the old
bridge, once the test counted only the writes after the stale moment).

**Clip:** `recordings/20261205-135813-cell_handover_orange_so101.mp4`.

**Still open:** the cyan cube's shadow merges with it into one grey box; `forget_object` blocks every
colour in its circle (forgetting the shadow hid the cyan cube); a cube within about 8 cm of the jaws is
not added.

## 5 December, 14:35: the first handover across the cell, orange to SO-101

After the gripper fix (stack restarted) and the D435f placed from the board:
1. The orange picked the pink cube (hover check: 2.0, 3.5, 2.2 mm off; jaws stalled at 71 %).
2. It set it down on the strip at (-0.10, 0.00), tilted 45 degrees (the only way it reaches there);
   the jaws opened fully this time; the cube tipped onto its side as expected (first picture). Then the
   orange folded to rest.
3. The SO-101 looked through its own camera (now right: cyan and pink boxes on the cubes) and planned a
   grasp at 45 degrees from its side across the cube's 31 mm side. At its hover point it was 4.3 mm off
   (2.6 mm along the closing direction) (second picture). The grasp, recomputed with its own gripper
   over the cube, measured the side as 18 mm and opened the jaws only 34 mm: opened fully (50 mm)
   by hand. The straight line down was refused in its last 3 mm (fingertips at the table at 45
   degrees); it stopped 5 mm short along the approach. The jaws stalled at 32 % (16 mm: the foam
   squeezed, or an edge), lifted.
4. Depth (both D435s): the pink pixels 48 to 80 mm above the table, at the tool's height: held. At the
   SO-101's ready pose the table is empty of pink (third picture).

What went wrong and was learned: twice a flat overhead picture made a cube look in or out of the jaws
when depth said the opposite; the operator said so ("use the depth info to see"). A cube's position
from the centre of all pink pixels was 11 cm wrong (pink on other things nearby); the perception look
had it right. Grasps planned with the arm's own gripper over the object mis-measure it: measure before
moving in. To build: grasp proposals that keep the object's size from before the approach; a check of
'held' by depth in `pick_verified`; `handover` that allows for the held object and the joint margin.

![The cube set down on the strip](images/handover_placed_on_strip.jpg)
![The SO-101 at its hover point, jaws open](images/handover_so101_hover.jpg)
![Done: the table empty of pink, the SO-101 holding it at ready](images/handover_done.jpg)

**Clip:** `recordings/20261205-141522-cell_handover_retry.mp4`.

## 5 December, 15:10: SO-101 to black started; the depth cameras moved and placed again; reach maps

**Reach maps.** On the operator's suggestion, each arm's reach on the table is worked out once
(`cell.reach_map(arm)`: a 2 cm grid at 3 cm height, straight down to 30 degrees, inside its box and
joint margin), and `handover(a, b)` takes the point deepest inside both maps. Measured first: the black
reached toward the SO-101 only to y = -0.08 (its box had been narrowed to 0.30 m forward for
calibration), the SO-101 to -0.02: no overlap. The black's box went back to 0.40 m (as the orange's).
Then `handover("so101", "black")` gave (0.08, 0.00), 2.8 cm inside both. The SO-101 set the pink
cube down there at 45 degrees and let go. The hand-defined box for the held cube (registered again
after a server restart) did not move with the real cube, which landed 3 to 4 cm away, and it kept
perception from measuring the real one: the black's grasp would have missed. Paused there.

**The depth cameras moved.** The operator moved both RealSenses. At 640 x 480, from the new low angle
across the table, the D435 read no board markers and the D435f two; the D435f's first placement from
2 markers was not trusted (backup kept). Both cameras went to 1280 x 720 colour (`cell-camera-d435`,
`cell-camera-d435f`); still 3 to 5 and 7 to 9 markers. A camera is placed only when every look reads
8 or more (fewer let the tilt run away, as the D435f's 9.6 degrees this morning). The operator tilted
them down: D435 8 to 10 markers, 0.2 px; D435f 9 to 10, 0.18 px. Checks: the arms' jaws drawn on
each picture sit on their real jaws (the black's at the D435f's edge, not judged), the cubes are boxed.
The side views measure parts of the arms as boxes 4 to 10 cm tall: the arm outline is too thin for
them.

![The D435 placed after the move](images/d435_moved_placed.jpg)
![The D435f placed after the move](images/d435f_moved_placed.jpg)

## 5 December, 15:35: stopped for the move to Ubuntu 26

**The cameras moved again.** Tilting the D435f moved the D435 too (or it was knocked): its old placement
drew the orange's jaws in empty space. The D435f was placed from the looks with 8 or more markers (it
had moved 28 mm and turned 5.7 degrees). The D435 could not be placed: from its new low angle it reads
0 board markers at 640 x 480 and 1 to 4 at 1280 x 720. Both RealSenses are now on one USB 2 bus (bus 3,
480 Mbit/s); at 1280 x 720 colour plus depth they starved each other (no frames, 'uvc streamer watchdog'),
so the cell runs them at 640 x 480 and a placement at 1280 x 720 needs the other camera stopped
(`scripts/place_cam.py`). A camera's place does not depend on its picture
size: the lens data for each size comes from `camera_info`.

**What went wrong on my side this session, and the corrections:** I twice judged from the flat overhead
picture whether a cube was in the jaws when depth said the opposite (the operator: "use the depth info
to see"); a cube's position from all pink pixels was 11 cm off; a stop command matched its own command
line and ended itself (the pattern kill the project rules forbid: PIDs only since); a screen recording
from 09:53 ran unnoticed for four and a half hours (3.9 GB). The operator asked for no more screen
recordings: none are made from now on.

**State at the stop.** The cell stack and Station are left running with torque on, every arm holding:
the orange at rest, the black and the SO-101 raised (a stop switches torque off; the arm move to rest
was not run). Stopped: the cell server, kernel, viewer, both RealSense nodes, the mock test stacks.
Calibration files are in `~/.rua/calib` (not in git; backups `*.bak-*`): copy them to the new machine.

## 5 December, 16:15: on Ubuntu 26.04, and a live check for aiming the cameras

**The new machine.** `pixi install` and a clean build (11 packages, 44 s; the copied `build/` and `install/`
were deleted rather than trusted), the calibrations from `config/calib` restored to `~/.rua/calib`, Station
fetched again (`bin/` is not in git). Ubuntu had no udev rule for the D435 and D435f (`8086:0b07`, only the
D405's): the operator added `/etc/udev/rules.d/99-realsense-d435.rules` (plugdev, 0660). Both RealSenses still
come up at USB 2 (480M) after a replug. Mock stack: 171 passed, 12 skipped, 3 failed (stale plans, nudge,
swivel: "the arm would hit something"); the restored real-cell calibrations are suspected, not tested.

**Aiming the cameras by hand had no feedback:** `place_cam.py` says only at the end whether enough markers were
read. `scripts/cam_check.py` shows each camera live with the markers it reads, green at 8 or more, and how far
it is from its saved placement (orange past 10 mm or 1 degree: knocked, place it again). It reuses
`markers.detect` and `solve.board_pose`, as `place_cam.py` does. First reading, 640 x 480: the D435 5 markers,
57 mm and 11.6 degrees from its saved pose (known out of date); the D435f 9 markers, but 43 mm and 6.7 degrees
from the placement made at 15:35 (the camera or the board moved in the move). Both need placing again.

**Why so few markers: the detector, not the cameras.** At 640 x 480 a ChArUco marker is about 10 px wide, 1.4 px
per bit of its 5 x 5 code, and a corner counts only when the markers next to it decode. On 6 raw frames per
camera, corners found out of 40: the D435 21 to 28, the D435f 30 to 39. Tried: `tryRefineMarkers` (look again
where the board's layout says the missed markers are), tuned thresholds, 2x and 3x upscaling, and mixes.
`tryRefineMarkers` alone gives 40 of 40 on every frame of both; the others add nothing, and the tuned thresholds
once found a 28th marker on a board of 27. Chosen: that one flag, in `markers._charuco`, so every board reading
gets it (`place_cam.py`, `calibrate_scene`, the live check). Accuracy: reprojection 0.25 to 0.43 px (was 0.25
to 0.42), the board's pose within 0.7 mm of the one from the original corners. Offline tests 162 passed. Not
tested: a calibration or a benchmark run with it.

![The live check on the D435](images/cam_check_d435.jpg)
![The live check on the D435f](images/cam_check_d435f.jpg)

**Both cameras placed again (16:40).** The D435f at 640 x 480: 12 looks, all 10 of 10 markers (8 to 9 before the
fix), 0.34 px; it had moved 44 mm and turned 6.8 degrees since 15:35. The D435 had been moved back and lower
again in the meantime (the board about 120 px wide, markers about 7 px): 7 markers at 640 x 480, so it was placed
at 1280 x 720 with the D435f stopped (the USB 2 bus): 12 looks of 10 markers, 0.23 px, moved 151 mm and turned
16 degrees, for both ElRobots. Back at 640 x 480 the live check reads both within 5 mm and 0.2 degrees of the new
placements. Backups: `scene_camera.json.bak-*`. Not checked yet: the arms' jaws drawn on the pictures.

![The D435 after placing](images/cam_check_d435_placed.jpg)
![The D435f after placing](images/cam_check_d435f_placed.jpg)

**Calibration check (16:30), no motion.** Every fixed camera against the board, through each arm's `table.json`:
the D435 3.0 mm and 0.22 degrees (both ElRobots), the D435f 3.0 mm and 0.25 degrees, the UGREEN overhead 9 to 10 mm
and 1.3 degrees. `cell_bases.py` gives the same `bases.yaml`. The UGREEN's 10 mm could be the camera or the board
moving against the arms (the D435s were placed from the board today, so they cannot tell); the operator: the board
cannot have moved. So the UGREEN was placed again from the board (`place_cam.py --overhead`, new: the same sum as
`relocalize_camera`, which refuses to run inside the cell): 12 looks of 10 markers, 0.23 px; recheck 0.1 mm. Not
done: `check_calibration` (the joint offsets), which needs each arm turned to show its gripper tag: all three tags
faced away. The pink cube's box changed between looks from 12 x 3 to 4 x 2 cm (the real one is about 4 cm, at the
D435's lower edge): no pick on it until it measures steady.

**Torque left on by my stop (16:32).** Asked to switch the torques off, I sent SIGINT to the cell's whole process
group: the bridge got it from me and again from `ros2 launch`, and the second one interrupted its torque-off write
(`KeyboardInterrupt` in `stop()`). Torque was then written off straight through Station and read back 0 on all 22
servos. Correction: SIGINT to the launch process only. Proposed, not done: `stop()` ignores SIGINT while it writes.

## 5 December, 17:00: the first real pick on Ubuntu (orange, pink cube), and a place that would not start

**Pick: done.** The operator moved the pink cube fully into the D435's view; three looks measured it 4 x 3 x 3 cm
(it had swung between 4 and 12 cm long at the picture's edge). The first grasps were all refused by `obj8`, a
6 x 5 x 12 cm box that was the orange's own second link, plus four smaller boxes at its base (open item 3): forgotten
by hand. Then: a top-down grasp across the 33 mm side, jaws 48 mm open; the move to hover drawn on both cameras and
run; `pick`: `holding: True`, the jaws stalled at 36 mm. **Measured:** the arm stopped 8 mm below and 7 mm beside
the hover point it was sent to (joint offsets not checked since the move, or sag); the 48 mm opening absorbed it.

![At the hover point](images/orange_pink_hover.jpg)
![Holding the pink cube](images/orange_pink_held.jpg)

**Place on the board's near corner: refused by the bridge, twice.** Straight down does not reach (0.33 m from the
base); 70 degrees plans (6.6 s, lowest 39 mm). Both runs ended `CONTROL_FAILED`: the bridge would not write
`orange_joint_7` (the wrist roll), whose command started more than `ARM_RAD` (0.05 rad) from where the joint was
(0.45 against 0.50, then 0.14 against 0.23): it never took a first command, fell 0.31 rad behind, and the controller
aborted. Under the cube's weight the wrist roll sank between the tries. Stopped after the second try; the jaws were
opened where the arm stood and the cube dropped about 1 cm onto its old place. **Not known yet:** whether joint 7's
servo is too weak or its gains too low for a held load at 70 degrees, or whether the rule should take the
controller's own start point. Next: watch joint 7's error during a move with a held cube, then decide.

**Joint calibration check (17:10).** `check_calibration` (the gripper tag in the model against the camera): the black
6.6 mm (13 px, overhead), the SO-101 7.5 mm (7 px, D435f), both just over the 5 mm limit; the orange's tag (103)
not decoded from any pose tried (pointing down at the cube, and drawn back to 10 cm), though its drawn jaws sit on
its real jaws by eye. Each arm wears its own tag: orange 103, black 104, SO-101 102.

## 5 December, 17:30: the black and the SO-101 calibrated again

The SO-101 (single-arm stack, the D435f watching its tag): 1.51 px over 24 views; joints off by up to 2.35 degrees
(shoulder lift). The black: MoveIt would plan nothing, because at its folded rest its gripper base touched its own
first link in the model (`Gripper_Base - Joint_01`, the start state in collision): the operator lifted it by hand,
torque off. Then 5.63 px over 24 views (the UGREEN watching); joints off by up to 4.2 degrees (joint 5); its base now
1 mm from the table instead of 12.5 mm under it (open item 6). Both fixes of the joint zeros are still to be folded
into the servo zeros (the harness allows for them meanwhile). The D435 had moved again (28 to 42 mm): placed at
1280 x 720, 0.26 px. `cell_bases.py`: the black up 12 mm, the SO-101 by 6 to 10 mm. **Mistake:** before stopping
the black's stack I sent it to "ready", not to rest; with torque off it dropped onto the table (no damage seen).

## 5 December, 17:45: the place works; SAM 3 on the ElRobots; straight lines without Pilz

**SAM 3 for both ElRobots** (`segmenter: sam3`, `prompts: [cube]`, as the SO-101 had). Colour measured the pink cube
47-49 x 22-29 mm, a different size each look, cut by the cyan cube touching it; SAM 3: 46 x 37 x 28 mm, the same in
three looks, 0.6 s a look (the real cube 42 x 33 x 30 mm). It still misses a cube with no clear outline from above (the
cyan, added by hand with `define_object`), and leaves boxes where an arm was (`forget_object`).

**The place that would not start (open item 12): cause and correction.** The bridge writes a joint's first command
after a gap in Station's readings only within 0.05 rad of where the joint is. Holding the cube, the orange's wrist roll
sags 0.08 rad under its goal, and ros2_control's next command is that goal: it never met the joint, and every place
ended in CONTROL_FAILED. New rule (`station_bridge.py`): a command is also written when the servo already drives to it
(within 0.05 rad of its goal register) and the joint is within 0.2 rad of that goal. Such a command changes nothing
on the servo; an arm moved by hand after a power loss (far from its goal) is still refused. Alternatives: a larger
first-command window (would also pass a stale controller after a hand move), or the operator's so101-amp driver in
place of Station (an hour or more for three arms; the old C++ driver had the same 0.05 rad rule). Measured: the test
that reproduces the sag fails without the change and passes with it (33 bridge tests); on the real orange the pick
and the place on the board's near corner both completed, and the bridge refused nothing but the start-up zeros.
What gap disarmed the joint is not logged (the bridge says nothing when readings go stale): not tested.

**Straight lines: the harness's own walk only, no Pilz LIN** (the operator's call). A reach every 5 mm seeded with the
previous step, then the path timed. It is straight in the true joint angles, so calibrated arms need no special
case. Found on the first try: near the edge of the reach, the lift back out of the grasp (tilt 75 degrees) was refused
at 92 % and again, lower, at 62 % of the way ("cannot keep that orientation"); `place` then planned from where the
arm was and completed. To do: let the lift relax the tilt, or end the line where the walk stops when it is close.
Not benchmarked (`scripts/bench.py` needs the practice world).

![plan](images/orange_pink2_plan_overhead.jpg)
![placed, from above](images/orange_pink2_placed_overhead.jpg)
![placed, the D435](images/orange_pink2_placed_scene.jpg)

## 5 December, 22:30: the cell on the short side of the table, calibrated again

**The layout.** The operator moved the cell to the table's short side: the SO-101 in the middle of the short edge, an
ElRobot on each long edge next to it, so the arms share more table for collaborative tasks. `cell_bases.py` agrees:
the SO-101 at (0.00, -0.27) m facing along the table, the orange at (-0.41, 0.00) and the black at (0.37, 0.01) facing
each other, 0.78 m apart, each about 0.49 m from the SO-101.

![Every camera after the move](images/recal_all_cameras.jpg)

**Cameras.** All seven opened in one tiled window (V4L2 by USB port, the RealSenses on their colour node with YUYV) and
the operator named each. Every USB port had changed (`1.3.2.x` to `2.1.x`, PCI `67:00.4` to `67:00.0`):
`config/cell/cameras.yaml` and the `so101-camera-overhead` task updated. `pyrealsense2` added (2.58.3, matching the
driver's librealsense); it sees both RealSenses, both still at USB 2.1.

**Calibration** (single-arm stacks on ROS domain 12, one arm at a time, wrist cameras left out with a copy of the config
without its `wrist:` line). Results in benchmarks.md. The wrist cameras' poses are in the arm's own frame, so the move
does not change them: not redone.

- The SO-101 first: 3.68 px through the KD overhead.
- The orange through the UGREEN: 7.5 px, then 6.3 px with 40 poses, both refused at the 6 px limit. Taken at 7 px:
  6.24 px, and the tag lands 1.8 px (0.6 mm) from the model on the D435. The UGREEN's error is the lens at the edge
  of its picture, where the orange stands; the D435, which the picks use, agrees.
- The black: three failures before it ran. (1) Folded at rest, its model is in self-collision (`Joint_02` against
  `Joint_05`/`Joint_06`): the operator lifted it by hand with torque off and held it while the stack started.
  (2) `joint_2` rests on its hard stop at -1.6122 rad, exactly the URDF limit, and MoveIt refused the start state
  (out by 0.01 mrad). (3) The wrist roll (`joint_7`) fell 0.30 rad behind and the stall watchdog aborted. At the
  operator's call both limits were widened: `joint_2` lower limit -1.65 (the hard stop is the real limit), the
  `joint_7` watchdog 0.6 rad (both ElRobots' wrist rolls sag under the gripper). Then 4.29 px over 32 views, base tilted
  2.07 deg (open item 6 again). Its D435 placement from its own tag was 35 mm and 2.3 deg from the board's: the D435 was
  placed from the board for both ElRobots (`place_cam.py`, 0.21 px). The black's model and the board disagree by about
  3 cm somewhere: expect its picks to be the least accurate.

![SO-101 after calibration, KD overhead](images/recal_so101_kd_after.jpg)
![Orange after calibration, UGREEN](images/recal_orange_ugreen_after.jpg)

**Fixed on the way:** `ep.view(cam)` took the camera as its second argument, against the agent guide and `annotate`:
`ep.view("overhead")` wrote a file named "overhead" and OpenCV refused it. Arguments swapped (no caller passed `path`).
`rua py` stops waiting after 300 s (`--timeout`): a 40-pose calibration outlives it, but the server carries on and
saves.

**Mistake: the black's torque cut where it stood.** After its calibration I sent it to rest and stopped its stack in the
same command. The plan to rest failed and the stop went ahead: torque off at its last calibration pose, so it may have
dropped. Correction: stop an arm only after observe() shows it at rest; never chain the stop after the move. The board
did not move (above). The picture taken then shows the SO-101 (tag 102) lying at rest across the board corner, which I
first took for the black: from above the SO-101 (black links, orange jaws) and the black ElRobot look alike, so read the
tags (orange 103, black 104, SO-101 102) before naming an arm on a picture. Damage to the black: the operator to check.

![After the black's stop: the SO-101 at rest on the board corner, the black at the top right](images/recal_after_black_stop.jpg)

**In the cell (23:45), no motion.** The cell stack started on the new `bases.yaml`; the D435's depth starved on the
shared USB 2 bus (watchdog on its depth endpoint) until it ran at 6 fps. `check_calibration`: the orange 0.9 mm (2.4 to
2.5 px, UGREEN, three readings); the black's and the SO-101's tags faced away from their cameras (the SO-101's is seen
by the UGREEN, but the cell checks it on the D435F). By eye on the UGREEN, every arm's drawn jaws sit on its real
jaws.

**Every camera for every arm (00:00).** At the operator's request: in the cell each arm now also looks through every
other arm's fixed cameras (`cell.py`: their poses are all in the cell frame, so a peer's `Camera` is used as it is, each
physical camera once, by its topic); the SO-101's KD overhead is back in the cell (`overhead: null` dropped from
`cell.yaml`). `check_calibration` measures the tag on every fixed camera that sees it and reports each (`cameras`); ok
when every one is within 5 mm. Alternative not taken: fusing the cameras in perception (one height map from all) — a
larger change, not asked for yet.

Measured with it, three cameras the SO-101's check could not use before: the SO-101 3.7 mm (UGREEN) and 6.6 mm (KD),
without moving it. The black, raised and its wrist turned 90 deg so its tag faced the cameras: first 16.8 mm (D435) and
74 mm (D435f). The two disagreeing showed a camera, not the arm: the D435f had moved 31 mm and 4.5 deg since the SO-101's
calibration placed it at 22:45 (measured from the board, 9 markers); placed again (0.15 px). The D435 and the KD
measured 0.0 mm from their placements. Then the black: 15.2 to 15.7 mm on the D435, 14.4 to 14.9 mm on the D435f — the
two cameras agree, so the black's own calibration is 15 mm off at that pose (the wrist roll, `joint_7`, is not solved
by calibration, and its base is tilted 2 deg). The orange 0.9 mm throughout.

![The black on the KD overhead: the model's jaws on the real ones, the tag edge-on](images/recal_black_kd_jaws.jpg)

**The black calibrated again, through the D435 (6 Dec, 00:30).** The operator asked for the wrist roll to be solved. It
cannot be: the tag rides after `joint_7`, so its zero only turns the tag about the roll axis, the same as a different
tag mount (`T_tcp_marker`), and the solve cannot tell them apart; it would also move the tag alike at every roll, not
15 mm at one pose. The numbers pointed at the black's board pose (`table.json`), seen through the UGREEN (the weakest
lens): both board-placed cameras put its tag 15 mm off, and its tag-derived D435 had been 35 mm from the board's. Taken
instead: calibrate_scene with the D435 watching the tag (a config copy without `overhead:`), so the tag and the board are
read by the one camera the picks use. The SO-101 was left where it lay, 0.45 m from the black's base (calibration keeps
the tool within 0.36 m): its rest and the only folded pose MoveIt accepted would both have brought it nearer. Its own
base and arm, measured as boxes by perception (open item 3), had blocked every SO-101 plan: forgotten by hand.

Result: 1.71 px over 32 views (4.29 before), 74 poses visited; the table's tilt 0.74 deg (2.07: the tilt was the
UGREEN's, not the base's). `cell_bases.py`: the black 9 mm and 1.7 deg from before. The D435 against the board: 0.0 mm
for both ElRobots (the 35 mm mismatch gone).

![The black after calibrating through the D435](images/recal_black_d435_after.jpg)

**The UGREEN knocked by the operator, placed again.** The SO-101 raised off the board in the cell first (its gripper hid
the markers): 9 markers, 0.22 px; it had moved 23 mm and turned 1.8 deg. The D435f, placed earlier from 9 markers with
the black's gripper over the board, was 11 mm and 0.9 deg off on the clear board: placed again (0.16 px). The KD 1 mm.
By eye on the UGREEN every arm's drawn jaws sit on its real jaws; the black at rest, through the KD, 11.5 mm (the KD
reads high: the SO-101 6.6 mm there against 3.7 mm on the UGREEN). Every arm left at rest.

![The UGREEN placed again: every arm's model on it](images/recal_ugreen_replaced.jpg)

**The black's tag at a raised pose (00:50).** Tool at (0.09, 0.06, 0.15), pitch 60 (the old (0.06, 0.06) had no IK
after the base moved 9 mm), wrist roll -85 deg to face the tag to the cameras. D435 4.2 mm (15.7 before the
recalibration), D435f 9.4 mm (14.9), KD 9.5 mm before the roll. The D435 is the camera it was calibrated through, so
the D435f and the KD are the independent reading: about 9.5 mm left, against 0.9 mm for the orange. Back at rest after.

Two refusals on the way, no motion: the wrist roll's plan started more than 0.01 rad from where the arm was (the black's
stretched joints settle slowly after a move, and a check ran between the move and the plan). Settling 3 s, then planning
and running at once, worked. **Mistake:** a command meant to read that output ran the motion script again: the black
repeated its move to the pose it already held, and the roll was refused as above.

![The black raised, wrist turned, on the D435f](images/recal_black_raised_d435f.jpg)

**Not done:** finding the black's last 9.5 mm (its joint zeros folded into the servos, then calibrate again; or a
calibration through two cameras at once); a pick in the new layout.

**Two cameras at once: stopped at the first move (01:10).** The calibration's own two-camera mode (the `overhead` slot
leads and gives the board, the `scene` camera's sightings are solved with it): the D435f in the `overhead` slot (straight
down over the board), the D435 as `scene`. First the SO-101 was lowered in the cell onto the table off the board (its
rest would have dropped onto the board when the cell's torque went off). Both tries aborted on the move to `ready`: the
black's `joint_6` 0.30 to 0.31 rad behind (watchdog 0.3), 1.3 s in; it does move (20 deg further the second time). The
earlier run tonight drove it through 74 poses without a lag: a servo hot or tired after the night is the first
suspect, not measured (Station logs no temperature). Back at rest at speed 0.1. Not done: the two-camera calibration.

## 5 December, 22:30: the gate, for teammates on the wifi

**What changed.** `rua gate` (new, `gate.py`): teammates drive the cell from their own laptops and agents, one at a
time, 5 minutes a turn; admins lengthen, shorten or end the current turn and change the length of the next ones
(`rua remote extend|limit|revoke`). A teammate's `rua kernel`, `rua py`, `rua stop`, `rua status` and the SDK reach it
with `RUA_HOST` and `RUA_TOKEN`; `rpc.Remote` is the only client code that changed. Guide: `docs/remote.md`.

**Decisions.** *A gate in front of the server, not the server on 0.0.0.0:* the server's one shared key and its
unpickling would hand the operator's account to anyone on the wifi; the gate adds names, turns and a filter without
touching the server. *The stdlib's challenge with a per-user key* (name sent first as raw bytes) over TLS or a web
API: no new dependency, the token never crosses the air; the traffic is still not encrypted (ponytail note in
`Gate.serve`: an ssh tunnel off the LAN). *Teammates run their own kernel* rather than sharing the operator's: their
variables, their agent; the operator's kernel and Claude session stay as they were, and are not gated. *A wait of one
turn after a turn*, not a queue: enough for "5 minutes each" with a handful of people; a queue when there is
contention. *Stop on every end of a turn*, release included: the next driver never inherits a moving arm.

**Measured.** `test_gate.py`, 2 tests, pass: wrong token refused; observe without a turn, execute refused without
one; numpy arguments pass and other classes are refused; a picture comes back as a file; `path=` refused; busy
refusal; extend refused to a member and calibration to a member; an admin's extension, then expiry stops the arm
once and refuses the holder; revoke stops it again. `test_calls.py` still passes. The CLI against a gate with no
server: take, extend -100, limit 120, revoke print the right lease (the smoke run also caught the stop message
claiming success when the server was down, fixed).

**End to end (22:40), the mock ElRobot on its own ROS domain (41), the gate on the wifi address.** Two teammates
in separate shells, each with their own kernel (`RUA_HOST`, `RUA_TOKEN`, `RUA_KERNEL_PORT`), and an admin. Alice:
observe without a turn passes, a plan without one is refused; after `rua remote take`, `plan_named("ready")` and
`execute` moved the arm, and `annotate()` came back as a PNG in her own workdir (below). Bob meanwhile: "busy: held by
alice, 262 s left", his plan refused, `extend` refused ("for admins"). A wrong token and an unknown name: both
"refused ... wrong name or token". Over Alice's kernel: an `OrderedDict` and an `object()` refused ("cannot cross the
gate"), `annotate(path=...)` refused, `calibrate_scene` refused to a member. **Expiry during a motion:** Alice ran a
slow move to `rest`; the admin extended her by 60 s, then shortened the turn to 1 s left. Her `execute` ended
PREEMPTED, the gate logged "lease ran out; arm stopped", and the joints, read from the local server every 0.2 s,
changed until 6.3 s and then not once in the next 7.7 s (joint 2 at -32.1 degrees of the -7.5 to rest move). Her next
call: refused; Bob then took the turn. **The teammate install:** a fresh venv on the system Python (3.14, the gate
runs 3.12), `pip install numpy pyyaml` and `pip install -e src/rua_agent`: `rua remote status|take`, `rua kernel` and
`rua py` all worked through the gate. **The suite** with the stack up: 166 passed, 8 failed, 13 skipped, 2 errors;
main's tests against the same stack: 164 passed and the same 8 failures and 2 errors (sim grasp and IK refusals,
`test_cell_bases` on today's calibrations, two cell-model xacro errors), none from the gate.

**Fixed from the run.** `rua gate --host` (bind the wifi address only; 0.0.0.0 also reached the docker and tailscale
networks); the gate's listen backlog 1 to 16 (two teammates connecting at once); `rua remote` prints a refusal as one
line, not a traceback; `docs/remote.md`: a venv (Ubuntu's pip refuses installs outside one), `--host`, a second
kernel's port.

![A teammate's annotate, fetched through the gate](images/gate_teammate_annotate.jpg)

**Not tested.** From a second machine (the teammates were shells on the cell's machine, over its wifi address); the
real cell; the Rerun viewer through the gate (`view_state` is not served).

## Open items

1. ~~The D435 is not placed~~: placed again on 5 Dec, 16:40 (both cameras). Check the jaws drawn on the pictures.
2. **The SO-101 to black transfer:** the cube was set down at `handover`'s spot; the black's pick was
   not done. The model's box for a cube registered by hand does not follow the real cube.
3. **Perception:** shadows measured as grey boxes; `forget_object` blocks every colour in its circle
   (make it colour-specific); a cube within 8 cm of the jaws is not added; side views measure parts of
   the arms as boxes 4 to 10 cm tall (widen the arm outline or drop tall blobs next to an arm).
4. **Grasps** keep the object's size from before the approach (the arm's own gripper hides it after).
   `pick_verified` should check 'held' by depth.
5. **Layout:** the orange and the SO-101 share 1 to 3 cm of table, the black and the SO-101 about 3 cm.
   The SO-101 10 to 15 cm closer to the board would give room for reliable transfers (then
   `calibrate_scene` on the SO-101 and `scripts/cell_bases.py`).
6. **The black's base** came out 12.5 mm below the table and 1.8 degrees tilted: check with a ruler,
   recalibrate if real (its first link is allowed to touch the table meanwhile).
7. **Reach maps** take minutes (one IK call per grid point); keep them per layout. Draw them in the
   viewer (with the transfer spots).
8. The UGREEN and both RealSenses share USB 2: put one RealSense on a USB 3 port.
9. **Final review of `cell-stage2`** (the plan asked for one fresh reviewer over the whole branch): not
   done before the merge, at the operator's request to stop and merge.
10. A harness call made while MoveIt is down breaks the kernel's connection (`rua reset` restores it).
11. The black's D435f jaws were not judged (at the picture's edge); the wrist cameras are not used in the
    cell.
12. ~~**The orange's wrist roll (`orange_joint_7`) cannot start a move while holding:** it sags more than the bridge's 0.05 rad first-command rule allows (5 Dec, 17:00)~~: fixed 17:45, the bridge also takes a command the servo already drives to.
13. **Straight lines near the edge of the reach** stop part of the way when the tilt cannot be kept (the lift after the 17:45 grasp).

**Two cameras at once, with `joint_6`'s watchdog at 0.6 rad (01:30).** The operator chose to widen the watchdog (to
0.6, as `joint_7`) over letting the servo cool. The run then went through: the D435f 2.28 px over 32 views, the D435
1.87 px over 17, 54 poses; joint offsets j2 2.97, j3 1.16, j4 -0.85, j5 -3.84, j6 1.57; table tilt 2.35 deg. At the
end, the two cameras in the fit: D435 2.0 mm, D435f 0.7 mm. The KD, outside the fit, at rest in the cell: 14.2 mm
(11.5 with the D435-only calibration). Two readings, no verdict: the KD itself reads about 3 mm high on the SO-101.
The tilt rose by 1.6 deg while the j2 offset fell by 1.3 deg: with `joint_1` held near 0, a base pitch and a shoulder zero
move the tag almost alike, and each camera's error settles them differently. The D435-only calibration is kept in
`~/.rua/calib/elrobot_black/*.bak-20261206-002735`.

**Mistakes.** (1) The calibration leaves the arm at `ready`, and its stack was stopped there without first going to rest:
the black sagged with no torque (it came to rest on its own, tool at z 0.12 m, `joint_1` turned 8.7 deg). Rule kept from
now on: rest, then confirm with `observe()`, then stop. (2) The calibration wrote the D435f into the black's
`overhead_camera`, the slot that is the UGREEN in the cell: the UGREEN was placed again for the black (0.24 px) and
`cell_bases.py` run again (the black 3 mm across and 9 mm up).

**The viewer drew the gripper tag in the wrong place** (seen by the operator). In 3D, every tag outline the camera sees is
cast onto the table plane: right for a tag on an object, but the gripper tag rides 10 to 20 cm higher, so from a high
camera it lands well away from the arm. Now the server sends where the model puts the gripper tag (tool pose and
`T_tcp_marker`), and the viewer draws it there (`harness.py` `view_state`, `view.py`). The tag outlines on the camera
pictures did not change.

![The gripper tag now drawn at the gripper](images/viewer_gripper_tag_on_model.jpg)

**Back to the D435-only calibration (01:45), and the comparison that chose it did not hold.** The operator chose the
revert; robot, table, D435 and UGREEN files from the 00:27 backup (the two-camera set kept as `*-twocam`), `cell_bases.py`
gave the black's old base exactly. The KD then read the black at rest 14.8 mm, not the 11.5 mm of an hour before at the
same named pose, and the two-camera calibration 14.2 mm: on the KD the two are alike. Measured against the board, the
KD, UGREEN and D435f had not moved (0.0 mm). What changed is the black itself: the same joint angles put its tag a few
mm elsewhere after a night of moves, a sag and torque cycles (play in its joints, not measured). A single reading at one
pose cannot rank two calibrations of this arm; a check over several poses can.

