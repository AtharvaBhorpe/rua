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
cd agent && ./rua py 'print(ep.observe()["tcp"]); ep.home(); show(ep.view())'
pixi run sim-test           # 9 end-to-end checks: pick and place, refusals, stale plans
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

## Depth camera (OAK-D Lite now, RealSense D435 later)

1. Measure where the camera is and enter it in `src/rua_agent/config/camera_extrinsics.yaml`.
2. Start the camera with `pixi run camera-oak` or `pixi run camera-d435`.
3. Start the robot with the OctoMap on: `RUA_OCTOMAP=oak pixi run elrobot-real`, or the same
   launch with `octomap:=oak` in simulation.

To check the extrinsics, look in RViz: the table's points should lie at z = 0.

## Layout

| path | what |
|---|---|
| `src/rua_agent` | the harness: `harness.py` (policy + MoveIt calls), `sdk.py` (what the agent sees), `kernel.py`, `cli.py`, `render.py`, robot configs in `config/` |
| `src/elrobot/elrobot_description` | ElRobot URDF (from norma-core-5), tool frame, ros2_control xacro, calibration script |
| `src/elrobot/elrobot_moveit_config` | SRDF + collision matrix, pick_ik, controllers, bringup launch (mock / real / read-only / OctoMap) |
| `src/so_arm101_pgripper` | submodule: the SO-101 workspace |
| `agent/` | where Claude Code runs: `CLAUDE.md` and the `rua` wrapper |

## Known gaps

- **Real hardware is untested.** The ElRobot driver path runs on the same Feetech STS plugin as
  the SO-101, but nothing has run on a real ElRobot yet. That plugin refuses servos that don't report
  as STS series. If your 12 V ST3215s report a different model number, that check is the first
  thing to look at.
- **No perception yet.** The agent registers objects itself. The depth camera only provides
  unlabeled obstacles. so101-amp's perception (SAM3, `segment`) is the next thing to port.
- **Previews are drawings of the plan, not camera overlays.** Overlays need the camera extrinsics
  first.
- **MoveIt Servo (live jogging) is not exposed to the agent.**

## Licences

The harness and ElRobot packages are Apache-2.0. The ElRobot URDF and meshes come from
rain-droid/norma-core-5 (Apache-2.0, see `src/elrobot/elrobot_description/LICENSE.elrobot-urdf`).
The SO-101 workspace carries its own attributions.
