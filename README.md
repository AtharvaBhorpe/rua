# RUA: Robot Use Agent

An agent harness for real robot arms. A coding agent (Claude Code) writes Python against a small
robot SDK in a persistent kernel. Every motion it asks for is planned and collision-checked by
MoveIt 2 on ROS 2 Jazzy before anything moves. The harness supports the **ElRobot** (7 joints) and
the **SO-101** (5 joints), both fitted with the NormaCore pgripper.

```
 Claude Code ──bash──▶ ./rua py '<code>'                                       agent/
                         │
                 persistent Python kernel (rh, np, show)    ROS discovery OFF: the agent's own code cannot reach the robot
                         │ local RPC, authenticated
                 rua harness server  ── policy: workspace box, speed caps, fresh plans only, protected table, stop
                         │ MoveIt services and actions
                 move_group (OMPL + pick_ik, planning scene, OctoMap from the depth camera)
                         │ FollowJointTrajectory
                 ros2_control: arm_controller, gripper_controller
                         │
                 Feetech STS driver (C++)  ── ST3215 / STS3215 servos on the USB bus (no NormaCore Station)
```

## Why it is built this way

- **The agent writes code instead of calling one tool at a time.** Loops, maths and checks happen
  in Python, so one model turn can do a whole pick. This is the AMP1 "code as policy" idea, the
  same one so101-amp used.
- **MoveIt is the safety gate only if it is the only door.** The kernel runs with ROS discovery
  switched off, so the agent's code cannot publish to the controllers. Everything goes through the
  harness, and the harness only moves the arm along MoveIt-checked plans. This is a guard against
  mistakes, not a security boundary.
- **A plan is a promise about one moment.** The harness refuses to execute a plan if the arm has
  moved, the scene has changed or the plan is old. Just before it runs, the harness re-checks the
  path against the current scene, including the camera's OctoMap.
- **MoveIt only avoids what is in its planning scene.** That means the objects the agent
  registers, plus voxels from the depth camera. Thin, black, shiny or hidden things don't show up
  in depth, which is why the agent is told to register what it handles.

## Install (Ubuntu 26.04, Omarchy/Arch, any linux-64)

```bash
curl -fsSL https://pixi.sh/install.sh | sh          # once
git clone --recurse-submodules <this repo> rua && cd rua
pixi install                                          # ROS 2 Jazzy, MoveIt 2, camera drivers, LeRobot
pixi run build                                        # about 4 minutes the first time
```

Serial port access on Arch: add yourself to the `uucp` group. On Ubuntu, the group is `dialout`.

## Try it in simulation (no arm)

Run each command in its own terminal:

```bash
pixi run sim-elrobot        # or: pixi run sim-so101
pixi run serve-elrobot      # or: pixi run serve-so101
pixi run kernel
cd agent && ./rua py 'print(ep.observe()["tcp"]); ep.home(); show(ep.annotate("scene"))'
pixi run sim-test           # 12 end-to-end checks: pick and place, refusals, stale plans, calibration, look before you move
```

Then start `claude` in `agent/`. `agent/CLAUDE.md` teaches it the SDK.

## ElRobot on real hardware

Support the arm while you do this, and keep the power plug within reach.

1. `pixi run elrobot-calibrate` (set `RUA_PORT` if the port isn't `/dev/ttyACM0`). Torque stays
   off. Put every joint roughly mid-travel, then sweep each one from end stop to end stop. The
   wrist rolls (joints 5 and 7) are not swept: you turn each to one stop and then the other.
   Each joint's zero is the midpoint of its stops. This writes `config/elrobot/elrobot.{control,state}.yaml`.
   It replaces any calibration the NormaCore Station wrote to the servos.
2. `pixi run elrobot-real-rviz`. Torque is still off. Move each joint by hand and check that RViz
   follows in the same direction. If a joint moves the wrong way, set its `direction: -1` in both
   yaml files.
3. `pixi run elrobot-real` (torque on). Then `pixi run serve-elrobot` and `pixi run kernel`.
   Start with `speed=0.1`.

## SO-101

The SO-101 layer is your [so_arm101_pgripper](https://github.com/AtharvaBhorpe/so_arm101_pgripper)
workspace, included as a submodule in `src/so_arm101_pgripper`. It provides the description, the
Feetech driver, the MoveIt config, Servo, the cameras and the calibration. Run
`pixi run so101-real-rviz` and then `pixi run so101-real` (both read `RUA_PORT`), followed by
`pixi run serve-so101`.

With [NormaCore Station](https://github.com/norma-core/norma-core) driving the servos instead of the
serial driver: `pixi run station-fetch` once, then `pixi run station`, `pixi run so101-station`
(or `so101-station-rviz`: torque off, move the arm by hand and the model follows) and
`pixi run serve-so101`. Never use Auto Calibrate on Station's page: it rewrites the servos' gains
and overload threshold. How it works: [docs/how-it-works.md](docs/how-it-works.md), section 12.

## Cameras and perception on the real arm

`rua serve --world ros` (or `RUA_WORLD=ros pixi run serve-elrobot`) reads the scene camera from the
topics in the robot's yaml (`perception.scene`). The ElRobot's is the RealSense D435
(`pixi run camera-d435`), with `depth_topic` its depth aligned to colour. Its overhead UGREEN webcam
(`perception.overhead`, `pixi run elrobot-camera-scene`) is for calibration only: `calibrate_scene`
watches the gripper tag with it and then places the D435 from the board, which both must see. The
SO-101's scene camera is the webcam. A webcam has no depth, so heights come from the
outlines. `perception.wrist` adds the wrist camera as `ep.rgb("wrist")`.

Each arm has its own camera launches, topics and lens calibration files; neither reads the other's:

| | ElRobot | SO-101 |
|---|---|---|
| scene webcam | `pixi run elrobot-camera-scene` | `pixi run so101-camera-scene` |
| wrist camera | `pixi run elrobot-camera-wrist` | `pixi run so101-camera-wrist` |
| topics | `/elrobot/scene_camera`, `/elrobot/wrist_camera` | `/external_camera`, `/gripper_camera` |
| lens calibrations | `config/elrobot/*_camera_calibration.yaml` | in the `so_arm101_pgripper` workspace |

To recalibrate the ElRobot's wrist camera lens: with `elrobot-camera-wrist` running, run
`pixi run elrobot-wrist-intrinsics` and show it the printed ChArUco board all over the picture;
COMMIT overwrites `config/elrobot/wrist_camera_calibration.yaml`, then restart the harness.
`perception.wrist` is on in `src/rua_agent/config/elrobot.yaml`, so with `--world ros` the wrist
camera must be running before the harness starts. The same webcam serves both arms, so
`config/elrobot/scene_camera_calibration.yaml` starts as a copy of the SO-101 workspace's.

Until the scene camera is calibrated the harness starts without perception and says so.

## The cell: three arms on one table

The orange and the black ElRobot and the SO-101 are one robot to MoveIt (`src/rua_cell`), in one frame:
the centre of the marker board taped to the table, z up. NormaCore Station drives all three servo buses;
one harness server holds a harness per arm, and the agent's kernel has `cell` in place of `ep`.

```mermaid
flowchart LR
    subgraph table["the table (cell frame: board centre)"]
        O["orange ElRobot<br/>(-0.22, -0.37)"]
        B["black ElRobot<br/>(0.15, -0.38)"]
        S["SO-101<br/>(0.00, 0.39)"]
        BD["centre board"]
    end
    D1["D435"] -.-> table
    D2["D435f"] -.-> table
    U["UGREEN overhead"] -.-> table
```

```bash
pixi run station                        # owns the three servo buses
pixi run cell                           # the three arms under one MoveIt (torque ON); RUA_CELL_ARGS="read_only:=true" first
pixi run cell-camera-d435               # the RealSenses at 640x480 (both share a USB 2 bus);
pixi run cell-camera-d435f              # place them from the board at 1280x720, one at a time
pixi run rua serve --cell --world ros   # the harness for all arms; then `rua py 'cell.describe()'`
pixi run cell-mock                      # the same model on mock hardware, for the tests (own ROS domain)
```

Each arm's calibration (joint offsets, its board pose, its cameras) is made on its own single-arm stack;
`python scripts/cell_bases.py` turns the board poses into the arms' places in the cell. How it works, with
diagrams: `docs/how-it-works.md` section 13. What happened, day by day: `docs/timeline.md`.

## Teammates on the wifi

`pixi run rua gate --host <wifi ip>` next to `rua serve` lets teammates drive the cell from their own laptops and
their own coding agents, one at a time, 5 minutes a turn (admins change it live). On a laptop:
`pip install -e src/rua_agent` in a venv, `RUA_HOST=<ip>:6030 RUA_TOKEN=<name>:<token>`, `rua remote take`, then
`rua kernel` and `rua py` as usual. The guide: [docs/remote.md](docs/remote.md); how it works:
`docs/how-it-works.md` section 14.

The web page (live arms, cameras, typed and spoken tasks behind a Run button) and the lidar:
[docs/web-ui.md](docs/web-ui.md).

## The record

[docs/timeline.md](docs/timeline.md) is the development history: what was built, what broke and
how it was fixed, each decision with its alternatives. [docs/how-it-works.md](docs/how-it-works.md)
explains each feature from first principles, and [docs/benchmarks.md](docs/benchmarks.md) holds
every measurement. `python scripts/bench.py` runs the pick-and-place benchmark in the practice
world; `scripts/record_view.sh start|stop` records the screen while the Rerun window is showing.

## Look before you move

As in so101-amp, the agent draws what it is about to do on a fresh camera picture and looks at it
first. `ep.annotate(cam, plan=p)` draws the plan's path and the jaws at its end; `ep.grasps(id)`
proposes grasps checked with MoveIt for reach and collisions, and `ep.annotate(cam, grasp=g, zoom=True)`
draws the jaws at "hover" and "grasp" in a 3x close-up. Every picture also carries the object boxes
with id, label and height, the workspace, the base axes, and the jaws where the model thinks they
are "now": if those are not on the real jaws, the calibration is off by that much. `ep.pick(id)` uses
the best proposed grasp. `ep.place` still assumes a top-down grasp.

## The Rerun viewer

```bash
pixi run view        # once; leave the window open
```

One window on the harness, laid out as in so101-amp. It polls the harness server (8 Hz) and never
touches the arm or the cameras itself. The window outlives `rua view` and the server: when the
server restarts, the viewer waits, reconnects and starts the picture afresh in the same window.

- **Scene camera with the model drawn on it:** object boxes, the newest plan and the recent tool path.
- **Wrist and overhead cameras**, drawn on the same way. The overhead view outlines the tags it sees.
  Until `calibrate_wrist` has run, the wrist camera is placed by the URDF's mount.
- **The scene model in 3D:** the arm's twin from its URDF, object boxes (green: from the camera,
  yellow: added by the agent, orange: held), and the plan with the jaws drawn at every step.
- **Obstacle map from above** in millimetres, **live depth points**, and a **table of the objects**
  with the waiting plan and the last motion.

While nothing else is running, the viewer also makes the harness look at the scene again twice a
second (`rua view --no-perceive` turns that off). `pixi run elrobot-real` no longer opens RViz;
`RUA_RVIZ=true pixi run elrobot-real` brings it back.

Rerun's own MCP server (`rerun mcp`) works with the window; `scripts/rerun_mcp.py` is a small client
that takes screenshots of it: `pixi run python scripts/rerun_mcp.py call viewer_save_screenshot '{"file_path": "/tmp/view.png"}'`.

## Calibration

The workflow of [so101-amp](https://github.com/AtharvaBhorpe/so101-amp/blob/main/docs/calibration.md),
with every move planned by MoveIt. Run each step from the kernel, for example
`./rua py --timeout 900 'print(ep.calibrate_scene())'`. Results are saved in
`~/.rua/calib/<robot>/`; back that folder up before redoing a step.

**Targets** (sizes and ids go in the robot's yaml under `calibration`; measure them with a ruler):

- one AprilTag 25h9 (or ArUco 4x4) stuck flat on the back of the wrist camera mount, on the
  gripper body and not on a jaw;
- a ChArUco board glued flat on something stiff and taped to the table in the camera's view. It
  serves the scene camera, relocalizing and the wrist camera, and works when the arm covers part
  of it. A checkerboard works for the scene camera too, but the wrist camera then needs 8 to 12
  loose tags taped flat around the workspace (`table_tags`).

`pixi run elrobot-markers` writes `markers/elrobot/board.pdf` and `gripper_tag.pdf` from the ElRobot's
config (for the SO-101: `pixi run rua markers --robot so101_pgripper --out markers/so101`). Print
them on A4 at 100 % ("actual size", never "fit to page"), check the 100 mm bar with a ruler, and
put the measured square and marker sizes in the config if they differ.

| step | call | moves the arm | finds |
|---|---|---|---|
| motors | `pixi run elrobot-calibrate` | by hand | servo zeros and ranges |
| scene | `ep.calibrate_scene()` | yes, about 30 poses | the camera's pose, the joint zero offsets, the table plane |
| depth | `ep.calibrate_depth()` | no | what stereo depth reads too far on the bare table (depth cameras only) |
| wrist | `ep.calibrate_wrist()` | yes, about 20 poses | the wrist camera's mount |
| check | `ep.check_calibration()` | no | the model's gripper tag against the camera's, in pixels and mm |
| tripod bumped | `ep.relocalize_camera()` | no | the camera again, from one picture of the board |

`calibrate_scene` reports the joint offsets it solved. The arm model (`rua_agent/arm.py`) applies
them to every tool pose the harness reports, draws or moves to, so a tool pose asked for is where
the tool really goes. MoveIt still checks collisions by the encoders' angles, and named poses and
joint goals are encoder angles. If an offset is over a degree, fold it into the servo zero as the
report says (`center_tick` in `config/elrobot/elrobot.*.yaml`), restart the arm and calibrate again.
The terms are in [GLOSSARY.md](GLOSSARY.md).

Perception takes anything on the table for an object, the board and loose tags included: cover or
remove them after calibrating, and uncover the board to relocalize.

Try it without an arm: `ep.sim_setup([], targets=True)` puts a marker board and a gripper marker
in the practice world, and `calibrate_scene`, `check_calibration` and `relocalize_camera` run there.

## Depth camera (OAK-D Lite now, RealSense D435 later)

1. Measure where the camera is and enter it in `src/rua_agent/config/camera_extrinsics.yaml`.
2. Start the camera with `pixi run camera-oak` or `pixi run camera-d435`.
3. Start the robot with the OctoMap on: `RUA_OCTOMAP=oak pixi run elrobot-real`, or the same
   launch with `octomap:=oak` in simulation.

To check the extrinsics, look in RViz: the table's points should lie at z = 0.

## Layout

| path | what |
|---|---|
| `src/rua_agent` | the harness: `harness.py` (policy + MoveIt calls), `arm.py` (where the tool is), `sdk.py` (what the agent sees), `kernel.py`, `cli.py`, `render.py`, robot configs in `config/` |
| `src/elrobot/elrobot_description` | ElRobot URDF (from norma-core-5), tool frame, ros2_control xacro, calibration script |
| `src/elrobot/elrobot_moveit_config` | SRDF + collision matrix, pick_ik, controllers, bringup launch (mock / real / read-only / OctoMap) |
| `src/so_arm101_pgripper` | submodule: the SO-101 workspace |
| `agent/` | where Claude Code runs: `CLAUDE.md` and the `rua` wrapper |

## Known gaps

- **The real calibration is not yet good enough to pick with.** `calibrate_scene` has run once on
  the real ElRobot (24 views, 4.9 px). Afterwards the fingertip measured 2 to 3 cm below where the
  model put it. `calibrate_depth` and `calibrate_wrist` have not run on real hardware, and nothing
  here has run on a real SO-101.
- **Solved joint offsets move the real arm, and that is untested.** With a saved calibration
  (`~/.rua/calib/<robot>/robot.json`) every tool pose is now reached with the offsets taken out.
  The first real calibration's offsets (joint 3: +3.7 degrees, joint 5: -3.6 degrees) are
  suspect: recalibrate, or delete that file, before trusting a motion. MoveIt's collision checks
  still use the encoders' angles, and straight lines skip Pilz while any offset is not zero.
- **`ep.place` assumes a top-down grasp.** A pick at a tilted pitch followed by a place will be off.
- **The OctoMap camera pose is separate.** `camera_extrinsics.yaml` is still measured by hand and
  is not updated by `calibrate_scene`.
- **MoveIt Servo (live jogging) is not exposed to the agent.**

## Licences

The harness and ElRobot packages are Apache-2.0. The ElRobot URDF and meshes come from
rain-droid/norma-core-5 (Apache-2.0, see `src/elrobot/elrobot_description/LICENSE.elrobot-urdf`).
The SO-101 workspace carries its own attributions.
