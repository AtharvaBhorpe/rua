# How RUA works, from first principles

One section per feature: the problem, the idea, and where the code is. History and decisions
are in [timeline.md](timeline.md); measurements in [benchmarks.md](benchmarks.md).

## 1. An agent that writes code, behind one safe door

**Problem.** A language model that moves an arm one tool call at a time is slow, and a model that
can publish to the motors directly can break things.

**Idea.** The agent writes ordinary Python in a persistent kernel (`./rua py '...'`). Its code can
loop, compute and check, so one turn can do a whole pick. The kernel runs with ROS discovery off:
the only way to the arm is the harness server, and the harness only moves the arm along plans
that MoveIt has checked against the scene. On top it enforces its own policy: a workspace box, a
tool speed cap, and a plan runs once, only while the arm and scene are as they were when it was made.

Code: `rua_agent/harness.py`, `rpc.py`, `kernel.py`, `sdk.py`.

## 2. The scene model

**Problem.** MoveIt avoids only what it has been told about, and an agent needs stable names for
things.

**Idea.** One store of objects, each an upright box with an id that survives being hidden, pushed
or carried. Boxes come from the camera (colour blobs, things standing up in the depth image,
segmenter masks) or from the agent (`segment`, `define_object`). Depth is used only for an
object's height against the table beside it, because stereo depth on a plain table is wrong by up
to a centimetre while the outline in the colour picture is good to a few millimetres. The store is
mirrored into MoveIt's planning scene, and the harness looks before and after every motion.

The model is one module that owns its state: the objects, the one in the jaws, the ones the gripper
may touch, and what MoveIt has been sent. Everything that changes it is a method (a look, an agent's
object, forget, attach, carry, detach), and what MoveIt's copy lacks is a question it answers with
plain data, `changes()`: the ids to take out and the objects to add or replace, each reported once,
and an object again only when it has moved 4 mm or turned 4 degrees. Sending that to MoveIt is a
short step in the harness. So the rules (forgetting, what a released object stands on, when MoveIt
needs an update) are tested without ROS. The practice world drops boxes by the same "stands on"
rule.

Code: `rua_agent/scene_model.py` (the model), `rua_agent/scene.py` (the agent's calls and the step
that sends to MoveIt), `perception/boxes.py` (boxes from the camera); tests in
`test/test_scene_model.py`.

## 3. Where is the camera? Calibration from a tag on the gripper

**Problem.** A pixel only becomes a point on the table if the camera's pose in the robot's frame
is known to a few millimetres. A ruler does not get there.

**Idea.** Stick one tag on the gripper and show it to the camera at many arm poses. For each
pose `i` there are two ways round the same loop:

```
base --(arm, from the joint angles: G_i)--> tool --(unknown: Z)--> tag
base --(unknown: Y)--> camera --(seen in the picture: C_i)--> tag
so   G_i Z = Y C_i   for every pose
```

`Y` is the camera's pose and `Z` is where the tag sits on the gripper; neither needs measuring.
Two poses give `G_j^-1 G_i Z = Z C_j^-1 C_i`, the classic `A X = X B`, solved in closed form
(Park and Martin) for a first guess. Then every unknown is refined together so the tag's corners
land on the pixels where they were seen (bundle adjustment).

**Joint zeros come out of the same data.** If a joint reads half a degree off, the tag is not
where the arm model says, in a way that varies with the pose, so each joint's offset can be added
to the unknowns. Two cannot be seen: an offset of the first joint only turns the whole robot
frame, and an offset of the last roll only turns the tag. They are held at zero.

**The table.** A board lying on the table is seen in the same pictures. Its pose gives the
table's height and tilt, and afterwards finds the camera again from one picture if the tripod is
bumped (`relocalize_camera`), or places a second camera that sees the board.

**Aiming.** Random 7-joint poses rarely turn the tag towards the camera. After four sightings a
rough camera position is fitted, and the next poses are chosen to face it. That choice is one pure
function, `next_view(candidates, sightings, fk, lens, marker)`, tested on the toy arm.

**Where results are kept.** One module, the calibration store, knows the files and their format
(`load`, `save`, `drop`): the real world's adapter writes `<workdir>/calib/<robot>/<name>.json`, the
practice world's keeps them in memory for the run.

Code: `rua_agent/calibration.py` (procedures, `next_view`), `rua_agent/calibration_store.py`,
`perception/solve.py` (maths), `perception/markers.py`.

## 4. The ChArUco board and the lens

**Problem.** A plain checkerboard must be seen whole and looks the same turned half a turn. The
arm covers it, and a wrist camera close up never sees all of it.

**Idea.** A ChArUco board is a checkerboard with a small coded marker in every white square. Any
visible part identifies its own corners, so a half-covered board still gives a pose, and the
chessboard corners keep their sub-pixel accuracy. The same board calibrates a camera's lens:
many views of known corners give the focal length, centre and distortion.

Measure the printed board. Ours came out 4 % small, which would have scaled every distance.

Code: `perception/markers.py`, `elrobot_description/scripts/charuco_calibrator.py`, `rua markers`.

## 5. Look before you move

**Problem.** A plan that is valid in the model can still be wrong in the world: the box is not
quite on the object, a jaw pad lands on a neighbour, or the calibration has drifted. Numbers hide
this; a picture shows it, and vision models read pictures well.

**Idea.** Draw the model on a fresh camera picture and make the agent look before every move.
`ep.annotate` projects 3D things through the calibrated camera: the object boxes with id, colour
and height, the workspace, the base axes, a plan's path, and the jaws as two pads. The jaws drawn
"now" are a free calibration check: if they are not on the real jaws, everything else in the
picture is off by the same amount.

`ep.grasps(id)` proposes where to hold an object. For each side the jaws could close across, and
for approach angles from straight down to leaning, it asks MoveIt whether the tool reaches the
grasp pose and a hover pose 6 cm back along the approach without touching anything but the object
itself. The best proposal is drawn as yellow jaws at "hover" and orange jaws at "grasp".

![Hover and grasp jaws drawn on the picture, 3x close-up](images/annotate_zoom.jpg)

Code: `rua_agent/assist.py`, the `Drawer` in `render.py`, `sdk.py` (`pick`).

## 6. The Rerun viewer

**Problem.** Watching a session needed RViz, opened anew at every launch, with camera displays
added by hand, and it cannot draw the model on a picture.

**Idea.** A separate process polls the harness eight times a second for one snapshot (joint
angles, objects, newest plan and grasp, pictures) and logs it to a Rerun window: the arm's twin
from its URDF, the cameras as pinholes so 3D things project onto their pictures, depth as points.
It only reads, so it cannot disturb the arm. The window is its own process: it outlives the viewer
and the server, and the picture starts afresh when a server comes back.

Code: `rua_agent/view.py`, `Harness.view_state`, `scripts/rerun_mcp.py` (screenshots).

## 7. Servo protection and the stall watchdog

**Problem.** A blocked joint must stop pushing, but a normal lift must not be mistaken for one.

**Idea.** Two layers. The servo itself drops to 20 % torque after 2 s above its overload
threshold. The trajectory controller aborts a move when a joint falls 0.3 rad behind. The servos
shipped with the threshold at 25 % of full load; lifting the outstretched arm takes about 33 %,
so the shoulder protected itself in the middle of ordinary lifts. The lifting joints now use 60 %,
still under their 70 % torque cap, so a real jam trips both layers.

Code: `config/elrobot/elrobot.control.yaml`, `elrobot_moveit_config/config/ros2_controllers.yaml`.

## 8. One answer to "where is the tool": the arm model

**Problem.** `calibrate_scene` finds that each joint's zero is a little off (section 3). The
harness added those joint offsets by hand in the seven places where it draws or masks the arm,
and not where it solves a pose, checks the workspace or reports the tool. So the picture showed the
tool in one place and MoveIt sent it to another: about 16 mm apart on the real arm. And every such
question went straight to MoveIt, so nothing that needs a tool pose could be tested without the
whole ROS stack.

**Idea.** One module answers both questions, and it is the only place the offsets appear:

```
pose(q):       encoder angles --(+ offsets)--> true angles --(forward kinematics)--> true pose
reach(pose):   true pose --(inverse kinematics)--> true angles --(- offsets)--> encoder angles
```

Encoder angles are what the servos report and what a trajectory commands. A true pose is where
the tool really is. Every tool pose the harness takes, reports or draws is a true pose: the goal
of `plan_pose` and `plan_line`, `observe()["tcp"]`, a plan's `start_tcp`, `end_tcp` and `min_z`,
the workspace and tool-speed checks, a grasp, the jaws in an `annotate` picture. Joint goals and
named poses stay encoder angles, as typed. With all offsets zero, nothing changes.

MoveIt plans in encoder angles. A pose goal is therefore solved for the true angles, the offsets
are taken out, and MoveIt plans to those joint angles. A straight line by Pilz is straight in
MoveIt's angles, which with offsets is not where the tool really goes, so while any offset is not
zero the harness walks the line itself: a `reach` every 5 mm, each seeded with the one before.

**The seam.** `Arm` is the interface: `pose`, `reach`, `true` (the true angles, for the viewer's
twin), and the joints' names, limits and link chain. Behind it sits an adapter that knows one
arm's kinematics and nothing about offsets. `MoveItArm` is the real one (MoveIt's robot model for
forward kinematics, its IK service for the inverse). `ToyArm` is four joints in plain Python, so
the arm model, and what the harness builds on it (plan checks, grasp reach, calibration views), is
tested in seconds without ROS. Calibration hands `arm.pose` to `solve.py` as its `fk(q, offsets)`,
which is how it tries offsets while it is still solving them.

**What it gave.** In the practice world with 1.5 degrees hidden in each joint's zero, after
`calibrate_scene`, the tool sent to twelve poses landed 8.2 mm from where it was asked (median)
before, and 2.0 mm with the arm model. What is left is the first joint's error, which calibration
cannot see (section 3), and the solver's tolerance.

![The tool asked to [0.18, 0, 0.09] in the practice world with hidden joint errors: before, it lands 8 mm from the point asked; with the arm model, on it](images/arm_model_landing.jpg)

**What it does not do.** MoveIt still plans and checks collisions with the arm at its encoder
angles, a few millimetres from where the links really are: `reach` checks its answer for
collisions at the true angles, the path to it is checked at the encoders'. Folding large offsets
into the servo zeros remains the cure for that.

Code: `rua_agent/arm.py`; tests in `test/test_arm.py`; the measurement is `scripts/landing.py`; the
terms in [GLOSSARY.md](../GLOSSARY.md).

## 9. A plan, and the rules that let it run

**Problem.** The harness promises that the arm moves only along a path that was checked, and only
while that check still holds. Those rules were spread through code that also built ROS messages, so
none of them could be tested without MoveIt running.

**Idea.** A plan is a value: the path in encoder angles and times, plus the true tool pose at each
point. Made once, it checks itself against the workspace box and the tool speed cap. Later, before
it runs, it is asked one question, `refusal(q, scene, now, ttl, tolerance)`: does it have errors, is
it older than its time to live, has the scene changed since it was made, has the arm moved from its
first point? Each answer depends only on numbers, so each has a test. What does need ROS, the last
collision check against MoveIt's current scene, stays in the harness and walks `plan.waypoints()`.

Code: `rua_agent/plan.py`, `Harness._register` and `Harness.execute`; tests in `test/test_plan.py`.

## 10. A camera

**Problem.** Three cameras play different parts: the D435 sees the scene for perception, the
overhead webcam watches the gripper tag while calibrating, and the wrist camera rides on the tool.
Each has a lens, may have depth, and is somewhere: fixed in the world or on the tool. That was
spread over nine attributes of the harness, so every new camera or rule touched many places.

**Idea.** A camera is one object: `rgb()`, `depth()` with its own calibrated bias taken out,
`pose(tool)` for where it is now, and `pinhole()` for the viewer. Calibration writes the camera's
`T`, which means "where it is in the world" for a fixed camera and "where it sits on the tool" for
one on the tool, so asking where any camera is now is the same call for all three. A camera on the
tool that has not been calibrated yet answers with where the robot's description mounts it.

Code: `rua_agent/cameras.py`; the harness's `cams`; tests in `test/test_cameras.py`.

## 11. The practice world, and the seam between worlds

**Problem.** The agent and the tests need somewhere to practise when no arm is plugged in, or before
it is trusted: boxes to find, pick and stack, a camera that is a little off, joints that read a
little wrong, and a ground truth to score against. The harness must run the same code there as on
the real arm, or practice proves nothing. But a few things do differ, and the harness used to ask
"am I in the practice world?" in ten places to handle them.

**Idea.** The practice world (`simworld.py`) is boxes on a table, a rendered tripod camera with
noisy depth, jaws that stop on a box and hold it, and hidden joint and camera errors. The arm itself
still moves through ros2_control's mock hardware and MoveIt, as the real one does. What differs
between the two worlds sits behind one small interface, and the harness asks the world instead of
asking which world it is in:

- `follow(outline)`: keep the world's arm in step with the arm now. The practice world draws the
  arm where its own hidden joint offsets put it; the real arm is where it is.
- `jaws(pct)`: where the jaws will stop. The practice world stops them on a box between them (the
  gripper call then reports a stall, as a held object shows on the real servo); the real world
  passes the request through and the servo decides.
- `calibration_targets(c)`, `calibration_store(dir)` and `table_z`: the practice world has its own
  marker board and gripper marker, hands over its own imperfect calibration, keeps what calibration
  finds in memory and its table where its config says (`table_z`); the real world uses the robot
  config's targets and keeps its calibration in files in `<workdir>/calib`, and its table is where
  calibration measured it (`table_z` is None).
- `settle_s`: the real arm needs half a second to stop swinging before a calibration picture.
- `practice()` and `truth()`: the practice world itself for `sim_setup`, and its ground truth for
  `sim_truth`; the real world refuses both.

Two adapters implement it: `RealWorld` (also used by a server started without a practice world) and
`SimWorld`. The cameras sit behind their own seam (section 10): the practice world is also a camera
source.

Code: `rua_agent/world.py` (the interface and the real adapter), `rua_agent/simworld.py` (the
practice adapter); tests in `test/test_world.py`.

## 12. Station as the hardware layer: the bridge

**Problem.** NormaCore's Station is one program that owns the servo buses, and only one program can
hold a serial port. To use it, our own serial driver has to leave the path, but MoveIt and
`ros2_control` above it should not notice.

**Idea.** Station publishes every servo's registers about a thousand times a second and accepts
register writes. The bridge is a node between that and two `JointState` topics, and `ros2_control`
uses a stock hardware plugin (`topic_based_ros2_control`) that reads joint states from one topic and
publishes joint commands on the other:

```
MoveIt -> trajectory controller -> topic-based hardware -> /robot_joint_commands -> bridge -> Station -> servos
                                                        <- /robot_joint_states   <-        <-
```

The C++ driver is the specification. A servo counts 4096 steps a turn, and a joint file gives each
joint a centre step and a direction: angle = direction x (step - centre) x 2 pi / 4096. At start the
bridge writes what the driver wrote (gains, limits, overload threshold, homing offset, with the
EEPROM locked so they stay in RAM), sets each servo's goal to where it is, and only then switches
torque on. When it stops it switches torque off.

**Three rules of its own**, each learned on the real arm:

- *No old readings.* A reading older than half a second is not passed on, and the harness refuses
  to move when the bridge has not been fresh for a second.
- *A joint must be met where it is.* `ros2_control` commands 0.0 on every joint until a controller
  takes it over. So a joint takes no command until one arrives within 0.05 rad of its present angle,
  which is what a controller sends when it starts. A looser rule let the wrist swing 27 degrees.
- *After that, commands must be continuous.* Each command must be within 0.2 rad of the one before.
  It is not compared with the joint: jaws closing on an object lag their commands on purpose.

It also refuses to start an arm whose servos hold a different homing offset from its joint file (the
wrong file for that arm), and to command an arm with a servo whose torque has gone off (it lost
power, and its start-up settings with it).

Two things had to change above the bridge as well: the controllers start only after the bridge's first
message, and they take the measured angles as their starting point, not the hardware's initial zeros.

Code: `rua_agent/servo_map.py`, `station_link.py`, `station_bridge.py`,
`launch/so101_station.launch.py`, `config/so101_station_controllers.yaml`; tests in
`test/test_servo_map.py`, `test_station_bridge.py` (against `fake_station.py`), `test_stale.py`.

## Whole-object masks without inventing boxes at the camera edge

**Problem.** Colour misses white/tagged faces and pale blocks. Stereo depth sees them, but its
slowly varying table bias also proposes false objects. A clipped outline cannot determine a
complete box, and nominal wrist-camera geometry cannot provide trustworthy image overlays.

**Idea.** SAM 3 text prompts (`perception.prompts: [cube]`) propose whole-object masks on the GPU;
point prompts select a specific object. Colour and depth remain fallbacks. All proposals use the
same silhouette fit, with local depth height and a depth-derived top-face mask. Depth-only
proposals must also clear the local 15 mm height threshold. Edge-clipped proposals cannot create
objects or overwrite a previously whole measurement. Depth well below an arm link clears its
generous outline for both detection and retention; unknown depth does not clear it.

Code: `perception/sam.py`, `perception/boxes.py`, `scene.py`, `config/so101_pgripper.yaml`;
regressions in `test_real_frame.py` and `test_perception.py`. SAM needs GPU memory and cached or
accessible `facebook/sam3` weights; loading another model beside a live instance can fall back
on OOM. Wrist-camera calibration remains a separate, moving `calibrate_wrist()` operation.

![Scene after rejecting depth ghosts](images/so101-perception-after.jpg)


## 13. The cell: three arms as one robot

**The problem.** Three arms share one table. Each alone knows nothing of the others: a plan for one
can pass through another, an object put down by one is unknown to the next, and "where" means a
different thing to each, because each measures from its own base.

**The idea, from first principles.**

- *One frame.* All three arms were calibrated against the same marker board taped to the table. The
  board's centre, z up, is the cell frame. An arm's base in that frame is the inverse of where it
  saw the board, so the three calibrations already say where the arms stand
  (`scripts/cell_bases.py`).
- *One robot model.* The three arms hang under the cell frame in one URDF, each with its own prefix.
  MoveIt then checks every plan for one arm against the other two where they stand, with no extra
  code: to MoveIt they are links of the same robot. A planning group per arm moves one arm; a group
  per pair, and one for all, moves several in one plan, checked against each other in time.
- *One harness per arm, in the cell frame.* Each arm keeps what is its own: its workspace box
  (in its own frame: the check goes through its base pose), its cameras, its calibration, its plans,
  what it holds. They share one scene model, so an object is the same object for every arm.
- *Each arm sees through its own calibration.* An arm's camera pose, joint offsets and base pose
  come from one solve and agree to a few millimetres. Two arms' calibrations of the same camera
  disagree by 1 to 1.5 cm today. So an arm about to grasp looks through its own camera pose, and the
  error between calibrations stays out of the grasp.
- *Rules between arms.* A plan was checked against the other arms standing still, so it is refused
  once one of them has moved, and one arm moves at a time (unless one plan moves several).
  *On `zenoh-flask` the arms move at once instead: "The arms work at the same time", below.*

**What the agent holds.** `cell.orange`, `cell.black`, `cell.so101`, each with every call an arm
alone has, and `cell.who_reaches`, `cell.handover`, `cell.pass_object`, `cell.find`,
`cell.plan_together`. Tasks differ, so the skills are examples in plain Python, and the primitives
cover more than a pick from above: a grasp from the side, contact that is meant
(`allow_contact`: a held bolt resting on the table), a turn of the wrist with regrasps (`twist`).

**A fault this found.** A held object pressed 15 mm into the table was not refused. The harness
asks MoveIt whether a state is valid with a robot state that was not marked as a change to the
current one, and MoveIt then drops what is attached to the gripper before it checks. So the held
object had never been part of the harness's own collision checks (the re-check before a motion runs,
and the reach check), on one arm or three. One flag fixes it. The fix then showed a second fault: an
object attached before a server restart stayed attached in MoveIt, unknown to the new server; a
server now empties MoveIt's scene when it starts.

**The layers, from the agent to the servos.**

```mermaid
flowchart TD
    A["agent (Claude Code)<br/>rua py '&lt;python&gt;'"] --> K["kernel: <b>cell</b><br/>cell.orange · cell.black · cell.so101"]
    K -->|"'orange.plan_pose', 'who_reaches', ..."| S["harness server (cell.py)<br/>one Harness per arm, one scene model,<br/>rules between arms"]
    S --> M["move_group<br/>one robot model (src/rua_cell), root = the board"]
    S --> C["cameras: D435, D435f, UGREEN<br/>each arm sees through its own calibration"]
    M --> R["ros2_control<br/>3 hardware blocks, 6 trajectory controllers"]
    R -->|"/arm/joint_commands_hw"| B["Station bridge<br/>stale readings withheld, a joint met before it moves"]
    B -->|"/arm/joint_states_hw"| R
    B --> ST["NormaCore Station"]
    ST --> O["orange bus"] & BL["black bus"] & SO["SO-101 bus"]
```

**A transfer between two arms**, through the table (`cell.pass_object`, or by hand as on 5 Dec):

```mermaid
sequenceDiagram
    participant Ag as agent
    participant A as arm A (holds it)
    participant Ce as cell
    participant B as arm B
    Ag->>Ce: handover(A, B)
    Ce-->>Ag: the point deepest in both reach maps
    Ag->>A: plan to above it, straight line down
    A->>A: gripper open, detach
    Ag->>A: line up, fold to rest (out of B's way and the cameras')
    Ag->>B: reperceive (through B's own camera)
    Ag->>B: grasps, move to hover, look on two cameras
    Ag->>B: nudge if a few mm off, line down, close
    B-->>Ag: stalled: something between the jaws
    Ag->>B: attach, lift; check by depth that it moved
```

**When the bridge writes a command.** A joint is written only once a command meets it where it is;
after that, each command must carry on from the one before. A gripper, once met, takes every command
(closed on an object it never meets its command again, and must still open):

```mermaid
stateDiagram-v2
    [*] --> Unarmed: start (torque on, holding where it is)
    Unarmed --> Armed: a command within 0.05 rad of the joint
    Armed --> Armed: within 0.2 rad of the last command
    Armed --> Unarmed: readings stale (any servo unread for 0.5 s), or a refused jump (arm joints)
    Armed --> GripperArmed: the joint is a gripper
    GripperArmed --> GripperArmed: every command
    Unarmed --> [*]: a deliberate stop: torque off
    Armed --> Frozen: the bridge ends by an error
    Frozen --> [*]: torque stays on, servos hold their last goal
```

**Reach maps.** Where each arm's tool gets to on the table (a 2 cm grid at 3 cm height, straight down
to 30 degrees, inside its workspace and joint margin) is worked out once. A transfer spot is the point
deepest inside both arms' maps, so neither works at its limit. Measured on 5 Dec: the orange and the
SO-101 share a strip only 1 to 3 cm wide (their bases are 76 cm apart, each reaches about 38 cm toward
the other); the black and the SO-101 share about 3 cm once the black's box goes to 0.40 m.

**Where the code is.** `src/rua_cell` (model, launch; its config is generated by
`scripts/gen_cell_config.py`), `rua_agent/cell.py`, the per-arm parts of `harness.py`
(`T_wb`, `_tool_quat`, `_motion`), `scene_model.py` (`ArmScene`), `sdk.py`
(`Cell`, `pass_object`, `twist`). Tests: `test_cell_*.py`; the live ones need `pixi run cell-mock`.

## 14. Teammates on the wifi: the gate

**Problem.** The team wants to drive the cell from their own laptops and their own coding agents, without sharing the
operator's screen, and the arms must have one driver at a time. The harness server only listens on 127.0.0.1, under
a key shared by every program of the operator's account, and its messages are pickles (which run code when read).

**The idea.** Put one process between the LAN and the server that adds exactly the three missing things: who you
are, whose turn it is, and what may come in. *Who:* each teammate has a name and a token; the connection starts with
the name in the clear, then the stdlib's HMAC challenge with that name's token, both ways, so the token never crosses
the air and a wrong one fails like an unknown name. *Whose turn:* a lease, one holder, a deadline; when it passes (or
an admin revokes it) the gate calls the harness's own `stop` on a connection of its own, which never waits behind the
holder's running motion, and refuses the holder from then on. After a turn the same member waits one turn length, so
"5 minutes each" means each. *What comes in:* requests are read with an unpickler that knows only plain data and
numpy arrays; only the agent's calls of `rpc.CALLS`/`CELL_CALLS` pass, calibration only for admins, and `path=`
(which would write files on the cell's machine) is refused; pictures come back as bytes and land on the teammate's
disk. Everything else, the kernel, `rua py`, the SDK, is the operator's own code running on the teammate's laptop:
`rpc.Remote` goes to the gate when `RUA_HOST` is set.

**Where the code is.** `rua_agent/gate.py` (`Leases`, `Gate`), `rpc._gate_client` and the picture unpacking in
`rpc.Remote.call`, `rua gate` and `rua remote` in `cli.py`. The guide for teammates: `docs/remote.md`. Test:
`test_gate.py` (offline: a fake harness behind the real server, three clients over TCP).

## Planning with cuRobo (branch `zenoh-curobo`)

**The problem.** MoveIt's move_group did the planning, the IK, the validity checks, the collision scene and the
execution, all as ROS services. To leave ROS (Zenoh next) the planner has to become a library the harness calls.
cuRobo v2 is that library, on the GPU: about 20 ms per joint-space plan and 1 to 2 ms per IK on the RTX 5060.

**The idea.** cuRobo checks collisions between *spheres* on the robot and boxes, cylinders and meshes in the world,
and plans by optimising a whole trajectory in parallel from many seeds. So the robot must be described as spheres,
and everything MoveIt did with exact meshes and an allowed-collision matrix (ACM) needs a sphere equivalent:

| MoveIt | here (`planner.py`) |
|---|---|
| meshes of every link | spheres fitted to each mesh, 90 to 99.9 % covered (`scripts/build_curobo.py`) |
| SRDF disabled pairs | the same pairs in cuRobo's self-collision ignore list |
| the base may touch the table (ACM) | the table's top just under the lowest sphere of the `table_links` |
| the jaws may touch what they grasp (ACM) | that object switched off as an obstacle while allowed (`enable`) |
| a held object (attached collision object) | 16 spheres inscribed in it on an extra link at the tool, 1 mm smaller |
| `allow_contact(held, "table")` | the table skipped while that object is held (`allow_pair`) |
| pick_ik, seeded from the current pose | 32 seeds, all near the current pose; the nearest answer that reaches |
| MoveIt's FK (C++, float64) | `Chain`: the URDF chain in NumPy, float64 |

**Building the model** (`python scripts/build_curobo.py elrobot`, output committed in `config/curobo/`):
1. xacro → URDF. The ElRobot's CAD export tilts its joint axes by up to 1 degree, and cuRobo takes only axes along
   x, y or z. Each tilted joint is rewritten exactly: its origin turned so the axis is z, and what hangs from its
   child turned back. Every link stays where it was (checked on random poses: 7e-9 m).
2. The joint speeds MoveIt planned with (its `joint_limits.yaml`, 2 rad/s) go into the URDF.
3. Spheres fitted per link; a link the stochastic fit leaves under 80 % covered is fitted again, denser.
4. Self-collision ignore pairs: sampled by cuRobo, plus the SRDF's, plus the pairs that overlap with the arm parked
   (`named_poses.rest`, 8 deg either way on every joint). The arm sits there at start-up, so that overlap is the
   spheres bulging past the meshes; kept, no plan could start from a parked arm, and in a cell one parked arm blocks
   every arm (6 Dec). The cost: those pairs (e.g. the gripper against the arm's own turntable bracket) go unchecked.

**At run time** one `Planner` per robot model (the arms of a cell will share one). The harness keeps ROS only for
transport: joint states in, and the timed trajectory straight to the arm's joint_trajectory_controller.

**Why float64 FK of our own.** Calibration solves the joint offsets with `least_squares`, whose numerical
Jacobian steps by about 1e-8; cuRobo's FK is float32 and cannot resolve that (calibration came out at 7 px
against a limit of 4). The NumPy chain also answers one pose faster than a GPU round trip.

**Where:** `src/rua_agent/rua_agent/planner.py`, `scripts/build_curobo.py`, `config/curobo/`, test
`src/rua_agent/test/test_planner.py` (needs a GPU).

![A cuRobo plan in the practice world](images/curobo_plan_over_box.jpg)

**The cell: three arms, one planner.** cuRobo fixes its locked joints when the model is built, so three per-arm planners
would each need a rebuild (30 s) whenever another arm moved. Instead there is one planner on the whole cell:
- `planner.cell_model` builds the model at start from the URDF the cell publishes (bases as calibrated) and each arm's
  own spheres, renamed with its prefix.
- Each harness sees it through an `ArmView`: its own joints and tool, with the other arms taken from the live joint states.
- IK asks the other tools to stay where they are. A plan holds the other arms' joints where they are and checks every
  point again; `plan_together` moves the named arms together.
- Code: `planner.py` (`cell_model`, `ArmView`) and `cell.py` (`cell_planner`). Test: `test_cell_mock.py`.
- *Branch `zenoh-flask` replaces all of this with FLASK, one model per arm: next section.*

## Planning with FLASK (branch `zenoh-flask`)

**The problem.** cuRobo needs the GPU (2.4 GB that SAM 3 wants), 30 s to start, and a rebuild of the cell model
whenever a base moves. FLASK (github.com/pairs-lab/flask_re) is a sampling planner on the CPU, built on VAMP: it
checks collisions between robot spheres and the world with SIMD (AVX2), so a check costs microseconds.

**The idea.** Keep everything that was already spheres (the cuRobo fits in `config/curobo/*.yml` are data only now)
and compile them into VAMP:
- `scripts/build_flask.py` (`pixi run flask-build`): writes a spherized URDF (each link's spheres as `<sphere>`
  collisions, the locked gripper joint fixed) and an SRDF (the yml's ignore pairs), runs cricket's `fkcc_gen` to
  generate the robot's forward kinematics as C++, and adds the robot to flask_re's Python module. Both robots, ElRobot
  and SO-101, at pinned commits; `third_party/` is not committed.
- **IK is ours** (FLASK has none): damped least squares on the float64 `Chain`, analytic Jacobian (each joint's
  column is `[a x (p - o), w a]`), stopping at half the tolerance, clipped inside the joint margin while it solves;
  32 seeds (the given one, 15 near it, 16 anywhere). Every answer is checked by VAMP. Median 2.3 ms.
- **The straight joint line first:** if it is free, that is the plan. FLASK's sampled paths wander (a free 25 degree
  pan swung the other joints by 39 degrees). Else FLASK from 8 seeds, the shortest path kept, resampled at 0.01 rad
  steps and every point checked again.
- **What MoveIt's allowed-collision matrix did:** the table under the lowest base sphere; the object being grasped
  switched off; a held object as inscribed spheres attached to the tool (VAMP never checks it against its own arm).
  A held object that may rest on something (`allow_contact`) is checked in two scenes: the arm against everything,
  without what it holds; and what it holds against everything but what it may touch.
- **The cell: one model per arm.** Each arm plans in its own base frame (FK of `<arm>_root` in the cell's URDF), and
  the other arms are spheres in its scene, where they stand (or where `q` puts them). A base that moves needs no
  rebuild. `plan_together` plans each arm alone, puts the paths on one timeline and checks every point with all the
  arms where they are then; it refuses a crossing where one arm must wait for the other.

**Limits:** x86 with AVX2 only (VAMP has NEON; FLASK on the Jetson is untested). A cylinder is a capsule (its ends
rounded past the cylinder). A box held is inscribed spheres: its corners go unchecked.

**Where:** `planner.py`, `scripts/build_flask.py`, `pixi.toml` (`flask-build`, the `cricket` environment). Tests:
`test_planner.py`, `test_cell_mock.py`.

![A FLASK plan around a 16 cm wall in the practice world](images/flask_plan_around_wall.jpg)

## The arms work at the same time (branch `zenoh-flask`)

**The problem.** In the cell one arm moved at a time: the server served one call at a time and held its lock while
an arm waited for its motion, a motion was refused while any other arm moved, and a plan was refused once another
arm had moved. Two arms with two pick-and-place jobs took the sum of their times; assembly (one arm holds, the other
brings a part) could not be done at all.

**The idea, from first principles.** Two arms can move at once if neither ever enters space the other may be in.
While an arm runs a path, the only space it may be in is the space its path sweeps. So:
1. **Reserve the path.** When an arm starts a motion, its planner puts its spheres (and what it holds) at points of
   the path at most 0.03 rad apart into `moving` (`Planner.reserve`). Every other arm sees those spheres in place of
   the arm, until the motion ends. Neighbouring samples' spheres all but coincide, and VAMP's `add_sphere` costs n^2,
   so they are merged per 5 mm cell, the largest kept and grown by the cell's diagonal: still a cover, and 8.7 mm to
   spare round an arm in motion.
2. **Check again at execute,** every point, against the scene and the other arms as they stand or run now
   (`Planner.valid_path`). This replaces both old refusals: a plan made before another arm moved runs if it is still
   clear, and is refused if it now crosses a running path ("plan again" after a second).
3. **Serve the others while one moves.** The server's lock still makes calls compute one at a time (the scene and the
   planners are shared), but an arm gives it back while it waits on its controller or gripper (`rpc.unlocked`). The
   client opens one connection per thread, so an agent runs each arm's job on its own thread.
4. **Assembly:** the two held parts may touch once allowed (`allow_contact(part, base)`): the other arm's held part
   is left out of my held part's scene, never out of my arm's.

The reservation is all of the path until the motion ends (`ponytail:` freeing what is behind the arm as it goes is the
upgrade). Each arm's scene version counts its own changes only: another arm's attach no longer stales my plans,
since the check at execute sees every arm as it is.

**Where:** `planner.py` (`reserve`, `valid_path`, `_env`), `harness.py` (`_motion`, `execute`, `gripper`), `cell.py`
(`execute`), `rpc.py` (`LOCK`, `unlocked`, `Remote`). For the agent: "The arms work at the same time" in
`agent/CLAUDE.md`. Tests: `test_cell_rules.py`, `test_cell_mock.py` (`test_arms_work_at_once_on_their_own_plans`,
`test_a_running_arm_reserves_its_path`, `test_held_parts_may_meet_when_allowed`).


## The lidar proximity sensor (PR 19)

**The problem.** A person's hand near a moving arm. The cameras look at the table, not at who comes close.
**The idea.** A 2D lidar (RPLIDAR C1) sweeps a plane around the cell. A scan of the empty surroundings is the
background; the nearest return that is not background is the distance. Three bands: under 60 cm the next motion is
planned at 0.65 of its speed, under 48 cm at 0.35, under 30 cm (CRITICAL) a running motion is stopped and new ones are
refused. It is a demonstration, not a rated safety function: with no scan (unplugged, stale) nothing is slowed.
**Where the code is.** `lidar.py` (`LidarMonitor`, the sources, `detect_intrusion`), `harness.py` (`_speed`, `execute`,
`lidar()`), `cell.py` (`lidar`, `execute`), `config/elrobot.yaml` (`lidar:`), `config/lidar/`. `cell.lidar()` reads it.

**Front half and the alarm (6 Dec).** Behind the lidar stands the setup, 17 cm away, so only the table side counts:
the saved two-point calibration gives the rotation from the lidar's frame to the table's, and a return counts when it
lies in the half plane on the table's side (`detect_intrusion(front=)`). The repo's alarm runs in the same monitor
thread that stops the arms (`LidarMonitor._alarm`): one sound per zone, again after each clip, silence when clear.
A window with the scan and zones: `scripts/lidar_view.py`.

**The lidar in the twin (branch `zenoh-flask`, 6 Dec).** The web page draws the three zones and the scan where the
lidar stands, so the operator sees which band a hand is in next to the arms it would slow. The scan is in the lidar's
own frame (range and angle), so the twin needs the lidar's pose in the cell: `lidar.pose` names
`config/lidar/calibration_cell.json`, `{R, translation, z}` with cell xy = R · lidar xy + translation. R is a mirror
(determinant -1): the C1 turns clockwise, so its picture is the table seen from below. A heading alone can never fit it.
The page puts a group at that matrix and draws in the lidar's frame: each zone as a band of a half disc (the half that
counts, from `front`), the band a person is in lit up, the background returns white and the new ones red.
**The pose** is the lidar-proximity-alert-system's own two-point fit (`calibration_center_2point.json`: the lidar in
the frame of this table, origin at the front-left corner, y away from the front edge), turned 180 deg into the cell:
the table's front edge, where people come from, is the cell's +y, its left edge the cell's +x (a photo of the setup).
The translation is the puck seen by the overhead camera; the fit's 39.7 cm from the left edge agrees with it to 0.3 cm.
Then the returns lie on all three arm bases and on the desk beside the table, and the counting half faces the open table.
To calibrate again by hand: `scripts/lidar_calibrate.py`, the repo's window (G, Space, click the target at its two spots,
S) reading the scan through the harness; the cameras find the target too and put the table in the cell.
**Where the code is.** `lidar.py` (`intrusion_mask`; `_ScanSource.scan`; `LidarMonitor.view`), `harness.py` / `cell.py`
(`view_state` `"lidar"`; `lidar(pose=, scan=)`), `web_ui.py` (`lidar` in the state message), `web/src/scene/overlays.ts`
(`LidarZones`), `scripts/lidar_calibrate.py`.

![The lidar's three zones in the twin](images/web_twin_lidar_zones.jpg)

**A running motion slows too (branch `zenoh-flask`, 6 Dec).** The speed factor was read once, when a path was timed,
so someone who walked up during a motion met it at full speed until the 30 cm stop. Now each path carries the factor
it was timed at (`lidar_scale`), and while it runs `ros_client.execute` reads the factor every 50 ms. When the factor
falls, the part of the path not yet run is sent to the controllers again, stretched in time by old / new factor, from
where the arms are now (`slower`). joint_trajectory_controller takes the new goal in place of the running one, so the
arm does not stop and start. The arm never speeds up again within a motion: the next motion gets the factor of its own
time. At factor 0 (CRITICAL) the loop stops the arms as well, in case a slower goal went out in the same instant as the
monitor's stop. On the mock cell, a 4.62 s move with NEAR at 30 % took 10.63 s, as 0.3 · 4.62 + 0.7 · 4.62 / 0.35
predicts. With CRITICAL it was cancelled at 1.46 s.
**Where the code is.** `ros_client.py` (`execute`, `_send`, `slower`), `harness.py` (`_lidar_scale`, `_time_path`'s
`lidar_scale`), `cell.py` (`execute`), `test/test_lidar_slowdown.py`.

## The MCP server (branch `zenoh-flask`, 6 Dec)

**The problem.** An MCP client (Claude Code, Claude Desktop, any agent) should drive the cell through tools, without
the `./rua py` kernel and without writing Python.
**The idea.** `rua mcp` is a stdio MCP server with 8 tools on the running harness: `cell_state`, `picture` (a camera
picture with the model drawn on it, as an image), `move` (plan and run in one call: a named pose, [x, y, z] or joint
angles; `look=false`), `gripper`, `pick` and `place` (the SDK's verified skills), `stop`, `lidar`. Each tool is a call of the SDK, so the
harness checks every motion as before: collisions, the workspace box, speed caps and the lidar. Each call runs on its
own thread, so `stop` is answered while a move is running. It is plain JSON-RPC on stdin/stdout with the `initialize`
handshake, written with the standard library; a 2026 client probes with `server/discover`, gets "method not found" and
falls back to `initialize`, as the spec asks.
**Where the code is.** `rua_agent/mcp_server.py`, `cli.py` (`rua mcp`), `.mcp.json` (Claude Code picks it up in the
repo root), `test/test_mcp_server.py` (the protocol, without a harness).

![The picture tool's answer](images/mcp_picture_tool.jpg)

## The web UI (PR 18)

**The problem.** Watching the cell without Rerun or a terminal, from a browser.
**The idea.** `rua serve` starts a small HTTP server (stdlib only) next to the harness. It polls `view_state` 10 times
a second and pushes joints, objects and camera pictures to the page over a websocket; the page draws the cell's own
URDF with Three.js, the cameras with their boxes, and a STOP button (`cell.stop`).
**Where the code is.** `web_ui.py`, `cli.py` (`rua web`, started by `rua serve` unless `--no-web`), `web/` (React; build
once with `cd web && npm ci && npm run build`, the build is not in git). http://127.0.0.1:8765.

