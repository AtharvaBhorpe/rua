<div align="center">

# 🦾 RUA — Robot Use Agent

**Three real robot arms, one table, and a coding agent that drives them, with every motion collision-checked first.**

*Type it, say it, or call it as an MCP tool: "put the pink cube on the cyan one", and the arms do it.*

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Planner: FLASK](https://img.shields.io/badge/planner-FLASK%20on%20CPU-ff6a00)
![Python 3.12](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)
![MCP](https://img.shields.io/badge/MCP-8%20tools-7c3aed)
![Tests](https://img.shields.io/badge/tests-194%20passing-2ea44f)
![Licence](https://img.shields.io/badge/licence-Apache--2.0-blue)

### ▶️ [Watch the demo video](https://youtu.be/pnJNbEHFtN0)

[![RUA demo video](https://img.youtube.com/vi/pnJNbEHFtN0/maxresdefault.jpg)](https://youtu.be/pnJNbEHFtN0)

<img src="docs/images/web_ui_cell_live.jpg" width="900" alt="The web page: the cell's live twin, the cameras, joints, hold-to-talk and a STOP button">

</div>

---

## ✨ What it does

| | |
|---|---|
| 🤖 **Three arms, one cell** | Two 7-joint **ElRobots** (orange and black) and an **SO-101** share one table and one frame: the centre of a marker board. |
| 🧠 **An agent writes the code** | Claude Code writes Python against a small robot SDK in a persistent kernel, so one turn can do a whole pick, with loops, maths and checks. |
| 🛡️ **One safe door** | The agent's kernel can't reach the robot directly. Every motion goes through the harness, which plans it, checks collisions, the workspace box and the speed caps, and refuses stale plans. |
| ⚡ **FLASK on the CPU** | A SIMD sampling planner (VAMP) with our own IK: **IK median 2.3 ms**, plans in **0.1–0.6 ms**, start-up **0.01 s**. cuRobo took ~30 s and 2.4 GB of GPU. |
| 🤝 **Arms work at the same time** | Each running arm reserves the space its path sweeps, and the others plan around it. Two pick-and-places ran in **77.8 s instead of ~145 s**, and two arms built a **stack together**. |
| 👀 **Look before you move** | Perception draws boxes, labels and the planned jaws on a fresh camera picture, and the agent looks before it acts. |
| 📡 **Lidar guard** | An RPLIDAR C1 watches the edge of the table: **slows to 65 % → 35 % → stops**, including in the middle of a motion. 5 stops out of 5 on the real arm. |
| 🗣️ **Web, voice, MCP, wifi** | A live 3D twin in the browser with hold-to-talk tasks behind a **Run** button, an **MCP server** (`rua mcp`), and a **gate** that lets teammates drive from their own laptops. |

## 🎬 In pictures

All of these are frames from the real cell. They are the record of the hackathon, kept in [`docs/images/`](docs/images/) (114 pictures).

<table>
<tr>
<td width="50%"><img src="docs/images/thread_foam_handed_side.jpg" alt="Foam tube threaded through a ring"><br><sub><b>Threading.</b> The orange arm pushes a foam tube through a ring and hands it to the SO-101 in the air.</sub></td>
<td width="50%"><img src="docs/images/real_two_arm_stack_scene.jpg" alt="Two-arm stack"><br><sub><b>Two-arm assembly.</b> The orange lays the base while the SO-101 picks the top part at the same time, then stacks it.</sub></td>
</tr>
<tr>
<td><img src="docs/images/real_two_picks_at_once_done.jpg" alt="Two arms pick at once"><br><sub><b>Two picks at once.</b> Both placed, 1.8 mm and 2.2 mm from target, 29.7 s of overlap.</sub></td>
<td><img src="docs/images/stack_in_air_pink_held.jpg" alt="Stacking in the air"><br><sub><b>A cube held in the air</b>, ready for another to be put on it.</sub></td>
</tr>
<tr>
<td><img src="docs/images/flask_plan_around_wall.jpg" alt="FLASK plan around a wall"><br><sub><b>FLASK</b> plans around a 16 cm wall in the practice world.</sub></td>
<td><img src="docs/images/web_twin_lidar_zones.jpg" alt="Lidar zones in the twin"><br><sub><b>The lidar in the twin.</b> Three zones, the live scan, and the band a person is in lit up.</sub></td>
</tr>
<tr>
<td><img src="docs/images/annotate_zoom.jpg" alt="Grasp drawn on the camera picture"><br><sub><b>Look before you move.</b> The jaws drawn at hover and at grasp, in a 3× close-up.</sub></td>
<td><img src="docs/images/mcp_picture_tool.jpg" alt="MCP picture tool"><br><sub><b>The MCP <code>picture</code> tool.</b> What an MCP client sees: boxes, ids and the jaws "now".</sub></td>
</tr>
<tr>
<td><img src="docs/images/cell_seven_cameras.jpg" alt="Seven cameras"><br><sub><b>Every camera</b> for every arm: D435, D435f, UGREEN and the overhead.</sub></td>
<td><img src="docs/images/web_ui_task_chat.jpg" alt="Task chat"><br><sub><b>Typed and spoken tasks.</b> Nothing moves until the operator presses Run.</sub></td>
</tr>
<tr>
<td><img src="docs/images/rerun_viewer.jpg" alt="Rerun viewer"><br><sub><b>The Rerun viewer.</b> Cameras, 3D twin, obstacle map and live depth.</sub></td>
<td><img src="docs/images/so101_stack_scene.jpg" alt="SO-101 stack"><br><sub><b>The SO-101</b> stacks the cyan block on the pink cube.</sub></td>
</tr>
</table>

> 🎥 **Demo video:** <https://youtu.be/pnJNbEHFtN0>

## 🏗️ How it fits together

```
 you ── web page (type / hold-to-talk, Run) ──┐
 you ── Claude Code ── ./rua py '<code>' ─────┤        agent/  (persistent Python kernel: cell, np, show)
 you ── any MCP client ── rua mcp ────────────┤        8 tools: cell_state picture move gripper pick place stop lidar
 teammate ── rua gate (wifi, 5 min turns) ────┘
                         │ local RPC, authenticated
                 rua harness server ── policy: workspace box, speed caps, fresh plans only, protected table, STOP
                         │                         lidar: FAR 65 %, NEAR 35 %, CRITICAL stop (even in mid-motion)
                 FLASK planner (VAMP, SIMD on the CPU) + our DLS IK, one model per arm, other arms as spheres
                         │ path reservation: arms move at once without entering each other's swept space
                 ros2_control (FollowJointTrajectory) over NormaCore Station: three servo buses
                         │
                 Feetech ST3215 / STS3215 servos     cameras: D435, D435f, UGREEN, overhead (perception: SAM 3)
```

**Why it's built this way**

- **Code as policy.** The agent writes Python instead of calling one tool at a time, so loops, maths and checks stay out of the model's turns. This is the AMP1 idea, as in so101-amp.
- **The planner is the safety gate only if it is the only door.** The kernel runs with ROS discovery off and can't publish to the controllers. This guards against mistakes; it is not a security boundary.
- **A plan is a promise about one moment.** Every point is checked again just before it runs, against the scene and against the other arms as they stand or move *now*.
- **Spheres are cheap.** Each robot is compiled into VAMP as spheres, so a collision check costs microseconds and a base that moves needs no rebuild.

## 🚀 Quick start

```bash
curl -fsSL https://pixi.sh/install.sh | sh                 # once
git clone --recurse-submodules https://github.com/AtharvaBhorpe/rua.git && cd rua
pixi install && pixi run build && pixi run flask-build     # ROS 2 Jazzy, drivers, and the planner with our robots compiled in
```

**No arm? Use the practice world:**

```bash
pixi run sim-elrobot                                      # mock arm
pixi run practice-elrobot                                 # harness with boxes, a camera and jaws that hold
pixi run kernel
cd agent && ./rua py 'print(ep.observe()["tcp"]); ep.home(); show(ep.annotate("scene"))'
```

**The real cell:**

```bash
pixi run station                                          # owns the three servo buses
pixi run cell                                             # torque ON
pixi run cell-camera-d435 & pixi run cell-camera-d435f
pixi run rua serve --cell --world ros                     # harness + web page on http://127.0.0.1:8765
```

## 🎮 Four ways to drive it

| | how | for |
|---|---|---|
| **Claude Code + SDK** | `cd agent && claude`. `agent/CLAUDE.md` teaches it `cell`, `pick_verified`, `place_verified`, `annotate`… | whole tasks written as code |
| **MCP** | `.mcp.json` in the repo root runs `rua mcp`, so any MCP client gets `cell_state`, `picture`, `move`, `gripper`, `pick`, `place`, `stop`, `lidar` | tool-calling agents, Claude Desktop |
| **Web page** | <http://127.0.0.1:8765>: live twin, cameras, joints, hold-to-talk, Run/Drop, STOP | the operator and demos ([guide](docs/web-ui.md)) |
| **Gate** | `rua gate --host <wifi ip>`, then on a laptop: `rua remote take` | teammates on the wifi ([guide](docs/remote.md)) |

## 📊 Numbers

| measurement | result |
|---|---|
| Planner start-up (FLASK vs cuRobo) | **0.01 s** vs ~30 s + 2.4 GB GPU |
| IK, 36 random poses | 36/36, median **2.3 ms**, p90 6.9 ms |
| Practice-world pick and place, 10 layouts | placed 7/10 at **1.2 mm**, 33 s per trial (cuRobo: 7/10, 1.1 mm, 39 s) |
| Two real arms picking at once | **77.8 s** for both jobs vs ~145 s one after the other |
| Two-arm stack on the real cell | placed, 12.9 s with both arms moving |
| Lidar on the real arm | **5 / 5** stops on entering CRITICAL; slows in mid-motion |

Every number, with the method and what was *not* measured: [docs/benchmarks.md](docs/benchmarks.md).

## 📚 The docs

| | |
|---|---|
| 📖 [How it works](docs/how-it-works.md) | Every feature from first principles: calibration, the arm model, FLASK, arms at once, lidar, MCP, web UI |
| 🗓️ [Timeline](docs/timeline.md) | The hackathon, hour by hour: what broke, why, each decision and its alternatives |
| 📏 [Benchmarks](docs/benchmarks.md) | Practice-world and real-arm measurements, with dates |
| 🌐 [Web UI and voice](docs/web-ui.md) | Set up and run the page, voice and the lidar |
| 📶 [Remote / gate](docs/remote.md) | Teammates driving the cell over the wifi |
| 🔤 [Glossary](GLOSSARY.md) | The terms |

---

# Reference

### Install (Ubuntu 26.04, Omarchy/Arch, any linux-64)

```bash
curl -fsSL https://pixi.sh/install.sh | sh          # once
git clone --recurse-submodules <this repo> rua && cd rua
pixi install                                          # ROS 2 Jazzy, MoveIt 2, camera drivers, LeRobot
pixi run build                                        # about 4 minutes the first time
```

Serial port access on Arch: add yourself to the `uucp` group. On Ubuntu, the group is `dialout`.

### Try it in simulation (no arm)

Run each command in its own terminal:

```bash
pixi run sim-elrobot        # or: pixi run sim-so101
pixi run serve-elrobot      # or: pixi run serve-so101
pixi run kernel
cd agent && ./rua py 'print(ep.observe()["tcp"]); ep.home(); show(ep.annotate("scene"))'
pixi run sim-test           # 12 end-to-end checks: pick and place, refusals, stale plans, calibration, look before you move
```

Then start `claude` in `agent/`. `agent/CLAUDE.md` teaches it the SDK.

### ElRobot on real hardware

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

### SO-101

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

### Cameras and perception on the real arm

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

### The cell: three arms on one table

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

### Teammates on the wifi

`pixi run rua gate --host <wifi ip>` next to `rua serve` lets teammates drive the cell from their own laptops and
their own coding agents, one at a time, 5 minutes a turn (admins change it live). On a laptop:
`pip install -e src/rua_agent` in a venv, `RUA_HOST=<ip>:6030 RUA_TOKEN=<name>:<token>`, `rua remote take`, then
`rua kernel` and `rua py` as usual. The guide: [docs/remote.md](docs/remote.md); how it works:
`docs/how-it-works.md` section 14.

The web page (live arms, cameras, typed and spoken tasks behind a Run button) and the lidar:
[docs/web-ui.md](docs/web-ui.md).

### Look before you move

As in so101-amp, the agent draws what it is about to do on a fresh camera picture and looks at it
first. `ep.annotate(cam, plan=p)` draws the plan's path and the jaws at its end; `ep.grasps(id)`
proposes grasps checked with MoveIt for reach and collisions, and `ep.annotate(cam, grasp=g, zoom=True)`
draws the jaws at "hover" and "grasp" in a 3x close-up. Every picture also carries the object boxes
with id, label and height, the workspace, the base axes, and the jaws where the model thinks they
are "now": if those are not on the real jaws, the calibration is off by that much. `ep.pick(id)` uses
the best proposed grasp. `ep.place` still assumes a top-down grasp.

### The Rerun viewer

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

### Calibration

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

### Depth camera (OAK-D Lite now, RealSense D435 later)

1. Measure where the camera is and enter it in `src/rua_agent/config/camera_extrinsics.yaml`.
2. Start the camera with `pixi run camera-oak` or `pixi run camera-d435`.
3. Start the robot with the OctoMap on: `RUA_OCTOMAP=oak pixi run elrobot-real`, or the same
   launch with `octomap:=oak` in simulation.

To check the extrinsics, look in RViz: the table's points should lie at z = 0.

### Layout

| path | what |
|---|---|
| `src/rua_agent` | the harness: `harness.py` (policy + MoveIt calls), `arm.py` (where the tool is), `sdk.py` (what the agent sees), `kernel.py`, `cli.py`, `render.py`, robot configs in `config/` |
| `src/elrobot/elrobot_description` | ElRobot URDF (from norma-core-5), tool frame, ros2_control xacro, calibration script |
| `src/elrobot/elrobot_moveit_config` | SRDF + collision matrix, pick_ik, controllers, bringup launch (mock / real / read-only / OctoMap) |
| `src/so_arm101_pgripper` | submodule: the SO-101 workspace |
| `agent/` | where Claude Code runs: `CLAUDE.md` and the `rua` wrapper |

### Known gaps

- **The black arm's calibration is 12 mm off.** Use the orange and the SO-101 for picks.
- **Parts touching while both arms hold them** is built (`allow_contact`) but not done on the real arms.
- **A running arm reserves its whole path** until the motion ends. Freeing what is behind it as it goes is the upgrade.
- **FLASK needs x86 with AVX2.** The ARM/NEON build (Jetson) is untested. A held box is checked as inscribed spheres, so its corners go unchecked.
- **The lidar is a demonstration, not a rated safety function.** With no scan (unplugged or stale), nothing is slowed.
- **The MCP `gripper` call can hang** after the jaws have opened (seen once, 6 Dec, followed by the harness going down). Not yet diagnosed.
- **Zenoh is not in yet.** ROS 2 is still the transport; the branch name is the plan.

## Licences

The harness and ElRobot packages are Apache-2.0. The ElRobot URDF and meshes come from
rain-droid/norma-core-5 (Apache-2.0, see `src/elrobot/elrobot_description/LICENSE.elrobot-urdf`).
The SO-101 workspace carries its own attributions. FLASK (pairs-lab/flask_re) and cricket are fetched at
pinned commits by `pixi run flask-build`, under their own licences.
