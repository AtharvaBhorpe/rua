# The cell as one robot model: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** the three arms as one MoveIt robot in the cell frame, and one harness that drives any one arm,
or several arms together, from one kernel object `cell`. The agent can do a new task without new code,
and find an object it has never seen from its words.

**Architecture:** one URDF (`world` = the centre board, three prefixed arms at their calibrated base
poses), one SRDF (a group per arm, per gripper, per pair and for the whole cell), one move_group, one
ros2_control with a hardware block per arm (`mock` or `station`), and one Station bridge for all arms.
The harness server holds one `Harness` per arm. They share the MoveIt client, the scene model, the
cameras and the table. A `Cell` adds the rules between arms and the calls that span arms.

**Tech stack:** ROS 2 Jazzy, MoveIt 2.12.4, ros2_control 4.47, topic_based_ros2_control 0.3.0, xacro,
Python 3.12, pytest, rclpy. NormaCore Station 0.1.0-beta.11.

**Spec:** `docs/superpowers/specs/2026-12-05-cell-design.md` (sections "Robot model and MoveIt",
"The harness", "What the agent holds"; the order of work, stages 2 and 3). Decisions since the spec,
from the user on 5 December:
- the single model, not a thin layer over three stacks;
- one arm at a time when asked, several arms together when asked;
- an absent arm launches as `mock` and stays in the scene as an obstacle;
- the combined groups go in now;
- "zero shot" means two things: a new request is done by composing the harness's calls with no new
  code per task, and an object never seen before is found from words (SAM 3 text prompts).

## Global constraints

- Ponytail at level ultra: the smallest change that fully solves each task.
- The single-arm launches, configs and practice-world suite keep working unchanged. A prefix defaults
  to empty.
- Test stacks run on their own ROS domain and port, in their own process group, stopped by group or
  PID. Never `pkill -f`.
- No motion on a real arm unless the user asks for that run. Before any motion, a camera picture,
  looked at: no person within reach.
- Tests: `python -m pytest src/rua_agent/test` (offline). The cell tests marked `cell_mock` need
  `pixi run cell-mock` running on `ROS_DOMAIN_ID=31`, `RUA_SERVER_PORT=6051`, and are skipped
  without it.
- After each task: an entry in `docs/timeline.md`. A new feature also gets a section in
  `docs/how-it-works.md`.
- Commits end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Arm names: `orange`, `black`, `so101`. Prefixes: `orange_`, `black_`, `so101_`. Groups: `<arm>`,
  `<arm>_gripper`, `orange_so101`, `so101_black`, `orange_black`, `cell`. Controllers:
  `<arm>_arm_controller`, `<arm>_gripper_controller`.

## Review focus

1. **An arm launched as `mock` beside real ones.** Its model stays at its rest pose, and plans for the
   other arms go around it. Test in Task 4.
2. **A base pose file missing for an arm.** The cell refuses to launch and names the arm. It must
   never put the arm at the origin, on top of the board and the other arms. Test in Task 3.
3. **Calibration files written by single-arm runs (unprefixed joint names) loaded into the cell.**
   Offsets reach the right prefixed joints. Test in Task 6.
4. **`stop()` in the cell.** It halts all six controllers and cancels every goal, whichever arm was
   moving. Test in Task 7.
5. **Two calls for different arms arriving together.** The second motion is refused while the first
   executes, or the server runs them one at a time. Never two plans checked against each other's start
   positions. Test in Task 7.

---

### Task 1: the ElRobot arm as a macro with a prefix

**Files:**
- Modify: `src/elrobot/elrobot_description/urdf/elrobot_arm.xacro` (body into `<xacro:macro name="elrobot_arm" params="prefix:=''">`; every link, joint, parent, child and mimic name gets `${prefix}`; materials stay global, defined once outside the macro)
- Modify: `src/elrobot/elrobot_description/urdf/elrobot.urdf.xacro` (calls the macro with no prefix)
- Modify: `src/elrobot/elrobot_description/urdf/elrobot.ros2_control.xacro` (macro gains `prefix:=''`, plus `hardware` value `station` with `states_topic` and `commands_topic` params passed to TopicBasedSystem as `joint_states_topic` and `joint_commands_topic`; check these names against topic_based_ros2_control 0.3.0's source in `.pixi/envs/default`)
- Test: `src/rua_agent/test/test_cell_model.py`

**Interfaces:**
- Produces: `xacro:elrobot_arm prefix` and `xacro:elrobot_ros2_control prefix hardware states_topic commands_topic`.

- [ ] **Step 1:** write `test_elrobot_single_arm_model_unchanged`: xacro `elrobot.urdf.xacro` with its
  default arguments now gives the same set of link and joint names, and the same joint origins, as the
  URDF at HEAD before this task. Save HEAD's output once to `test/data/elrobot_urdf_before.xml`.
- [ ] **Step 2:** write `test_elrobot_macro_prefixes_every_name`: a two-arm xacro (in the test) with
  prefixes `a_` and `b_` parses with `urdf_parser_py`. No link or joint name is shared between the
  arms, and each has 45 links and joints between them, as one arm has today.
- [ ] **Step 3:** run them. Expected: the first passes and the second fails (no macro).
- [ ] **Step 4:** make the macro. Run both: PASS. Run the ElRobot mock launch (`pixi run elrobot-mock`
  or its equivalent) on domain 31: MoveIt comes up and plans `arm` to a named pose.
- [ ] **Step 5:** commit.

### Task 2: the cell's robot model and SRDF (new package `src/rua_cell`)

**Files:**
- Create: `src/rua_cell/package.xml`, `CMakeLists.txt` (ament_cmake, installs `urdf/`, `config/`, `launch/`)
- Create: `src/rua_cell/urdf/cell.urdf.xacro`: link `world`; for each arm a fixed joint `world` -> `<prefix>base_link` at the pose from `config/cell/bases.yaml` (Task 3); the arm's macro with its prefix; its ros2_control block with `hardware:=$(arg <arm>_hardware)` (`mock` or `station`) and topics `/<arm>/joint_states_hw` and `/<arm>/joint_commands_hw`
- Create: `scripts/gen_cell_srdf.py`: reads the two single-arm SRDFs and writes `src/rua_cell/config/cell.srdf`
- Create: `src/rua_cell/config/kinematics.yaml`, `joint_limits.yaml`, `ros2_controllers.yaml`, `moveit_controllers.yaml`, `pilz_cartesian_limits.yaml`, built from the single-arm files with prefixes
- Test: `src/rua_agent/test/test_cell_model.py`

**Interfaces:**
- Consumes: Task 1's macros; the SO-101's `so101_arm` and `pgripper` macros (they already take `prefix`).
- Produces: groups and controllers as named in Global constraints. Each arm's tool link is `<prefix>` plus its single-arm `tcp_link`.

`gen_cell_srdf.py` copies each arm's `disable_collisions` with prefixes (inside one arm, as today).
Pairs between arms are all left checked. It writes groups from the single-arm groups with prefixes,
the pair groups and `cell` as unions of arm groups, `end_effector` per arm, and each named
`group_state` with prefixed joints. The SO-101's temporary lower_arm–shoulder allowance
(`so101_station.launch.py`) goes in as a normal entry.

- [ ] **Step 1:** write `test_cell_srdf_groups`: the generated SRDF has the 6 per-arm groups, the 3
  pair groups and `cell`. `cell` holds 7+7+5 arm joints. Every joint named in it exists in the cell
  URDF.
- [ ] **Step 2:** write `test_cell_srdf_checks_between_arms`: no `disable_collisions` pairs links of
  two different arms. Each arm's inside pairs equal its single-arm SRDF's with the prefix.
- [ ] **Step 3:** write `test_cell_controllers_cover_every_joint`: across the six controllers in
  `ros2_controllers.yaml`, every movable joint of the URDF appears exactly once. Every controller has
  `set_last_command_interface_value_as_state_on_activation: false`, path tolerance 0.3 rad, and no
  goal tolerance.
- [ ] **Step 4:** run them: FAIL. Write the files and the script. Run: PASS.
- [ ] **Step 5:** commit, with the generated SRDF.

### Task 3: base poses from each arm's calibration

**Files:**
- Create: `scripts/cell_bases.py`: reads `~/.rua/calib/<calib>/robot.json` for each arm in `config/cell/cell.yaml` and writes `config/cell/bases.yaml` with `T_world_base = inverse(T_base_board)` as xyz plus rpy. The board is the cell origin.
- Create: `config/cell/cell.yaml`: `arms: {orange: {config: elrobot, prefix: orange_, calib: elrobot}, black: {config: elrobot_black, prefix: black_, calib: elrobot_black}, so101: {config: so101_pgripper, prefix: so101_, calib: so101_pgripper}}`, and the cell's perception cameras (the D435 and D435f first)
- Test: `src/rua_agent/test/test_cell_bases.py`

**Interfaces:**
- Produces: `bases.yaml` `{<arm>: {xyz: [x,y,z], rpy: [r,p,y]}}`, read by `cell.urdf.xacro` via `xacro.load_yaml`; `cell_bases.base_pose(T_base_board) -> 4x4`.

- [ ] **Step 1:** write `test_base_pose_is_inverse_of_board_pose`: a board 0.3 m ahead of the base,
  turned 90 degrees, gives a base 0.3 m behind the board, turned −90 degrees.
- [ ] **Step 2:** write `test_missing_calibration_names_the_arm`: an arm without `robot.json` raises
  an error naming it. No file is written.
- [ ] **Step 3:** write `test_bases_from_todays_calibrations_do_not_overlap` (skipped when the files
  are absent): the three bases are at least 0.25 m apart and within 1 m of the board.
- [ ] **Step 4:** run: FAIL. Implement. Run: PASS. Run the script on the real calibrations and commit
  `bases.yaml`.
- [ ] **Step 5:** commit.

### Task 4: the cell launch, on mock and on Station

**Files:**
- Create: `src/rua_cell/launch/cell.launch.py`: args `orange_hardware`, `black_hardware`, `so101_hardware` (`mock`|`station`, default `mock`), `confirm_hardware` (required as `MOVE_REAL_ARM` when any arm is `station`), `rviz`. Starts robot_state_publisher, ros2_control_node, one `station_bridge` for the arms on `station` (Station serials and joint files from `cell.yaml`, prefix per arm, topics as in Task 2), spawners after the first reading of each station arm (as `bringup.launch.py` does today), move_group with the Task 2 config and `trajectory_execution` scaling 2.0
- Modify: `pixi.toml`: `cell-mock` (all mock) and `cell` (all station, `confirm_hardware:=MOVE_REAL_ARM`)
- Test: `src/rua_agent/test/test_cell_mock.py` (marked `cell_mock`)

- [ ] **Step 1:** write `test_each_arm_group_plans` (mock stack): `plan_kinematic_path` for each of
  `orange`, `black`, `so101` to a named pose returns SUCCESS. The trajectory names only that arm's
  joints.
- [ ] **Step 2:** write `test_goal_inside_another_arm_is_refused`: a joint goal that puts the
  SO-101's tool inside the orange arm's links fails with a collision.
- [ ] **Step 3:** write `test_combined_group_plans_two_arms`: `orange_so101` to both arms' named
  poses at once returns SUCCESS. The trajectory has 12 joints.
- [ ] **Step 4:** write `test_mock_arm_is_an_obstacle` with `so101_hardware:=mock` (the default): a
  plan for `orange` whose straight path crosses the SO-101's rest pose goes around it or fails. It
  never passes through it.
- [ ] **Step 5:** run with `pixi run cell-mock` on domain 31: FAIL until the launch exists. Implement.
  Run: PASS.
- [ ] **Step 6:** commit.

### Task 5: the ROS client per arm

**Files:**
- Modify: `src/rua_agent/rua_agent/ros_client.py`
- Test: `src/rua_agent/test/test_ros_client_names.py`

**Interfaces:**
- Produces: `MoveItClient.arm(name, controllers=("arm_controller","gripper_controller"), gripper_joint="gripper") -> ArmLink`. `ArmLink` has `move_gripper`, `halt` and the readings age for its arm. `MoveItClient.stop()` halts every registered arm's controllers. The single-arm harness registers one arm with today's names, so its behaviour is unchanged.

- [ ] **Step 1:** write `test_gripper_goal_names_the_arms_joint` (no ROS: inject a fake action
  client): `arm("so101", ("so101_arm_controller","so101_gripper_controller"), "so101_gripper")`
  sends a goal naming `so101_gripper` to `/so101_gripper_controller/follow_joint_trajectory`.
- [ ] **Step 2:** write `test_stop_halts_every_arm`: with three arms registered, `stop()` publishes
  an empty trajectory on all six `/<c>/joint_trajectory` topics.
- [ ] **Step 3:** write `test_bridge_freshness_per_arm`: a status with `orange` stale and `black`
  fresh makes orange's readings age grow while black's stays fresh.
- [ ] **Step 4:** run: FAIL. Implement. Run, together with the whole offline suite: PASS.
- [ ] **Step 5:** commit.

### Task 6: one `Harness` per arm, sharing what is shared

**Files:**
- Modify: `src/rua_agent/rua_agent/harness.py`, `scene.py`, `calibration.py`, `calibration_store.py`, `geometry.py`, `assist.py`, `arm.py`
- Test: `src/rua_agent/test/test_cell_harness.py`

**Interfaces:**
- Produces: `Harness(cfg_path, ..., arm_name=None, prefix="", shared=None, T_world_base=None)`.
  - With `shared` (another Harness), it reuses `shared.ros`, `.scene`, `.cams`, `._table` and the
    perception, and makes none of its own.
  - Every name read from the arm's config (group, tcp, base link, capsule links, named-pose joints,
    the gripper joint) gets the prefix. The group name is `arm_name`.
  - Poses in and out are in the cell frame. The workspace box and the reach filter are checked in the
    arm's base frame through `T_world_base`.
  - Calibration files keep unprefixed joint names; the prefix is added on load and stripped on save.
  - `capsules()` of every arm join the picture mask.

- [ ] **Step 1:** write `test_workspace_checked_in_the_base_frame`: a ToyArm-backed Harness with a
  base at (0.4, 0, 0) turned 180 degrees refuses a cell point that lies outside its box in its own
  frame, and accepts the same box point given in cell coordinates.
- [ ] **Step 2:** write `test_unprefixed_offsets_reach_prefixed_joints`: a calibration with
  `shoulder_lift: 3.09` loads as `so101_shoulder_lift` for prefix `so101_`.
- [ ] **Step 3:** write `test_shared_harnesses_share_one_scene`: an object defined through one arm's
  harness appears in `objects()` of the other. One collision object reaches MoveIt, not two.
- [ ] **Step 4:** write `test_tool_heading_from_the_base`: `tool_orientation` for a point 0.2 m in
  front of a base turned 90 degrees points along the base's x, not the cell's.
- [ ] **Step 5:** run: FAIL. Implement. Run the whole offline suite, and the single-arm mock suite with
  `rua serve --robot elrobot --world sim --truth`: PASS, unchanged.
- [ ] **Step 6:** commit.

### Task 7: the `Cell`: rules between arms, the server and the kernel object

**Files:**
- Create: `src/rua_agent/rua_agent/cell.py`: `Cell(cell_yaml)` builds one Harness per arm (the first creates what is shared), holds `arms: dict[str, Harness]`
- Modify: `rpc.py` (calls named `"<arm>.<method>"` go to that arm, the rest to the Cell), `cli.py` (`rua serve --cell [config/cell/cell.yaml]`), `sdk.py` (an `Episode` per arm whose calls carry the arm's name; `connect()` returns a `cell` with `.orange`, `.black`, `.so101` and the shared calls), `kernel.py` (the kernel defines `cell` when the server is a cell; `ep` stays for one arm)
- Test: `src/rua_agent/test/test_cell_rules.py` (offline, ToyArm), `test_cell_mock.py`

**Interfaces:**
- Produces: `Cell.objects()`, `Cell.annotate(cam, ...)` (every arm's jaws drawn), `Cell.who_reaches(ref) -> [arm]`, `Cell.handover(a, b) -> {"pos": [x,y,z], "yaw_deg": float}` (a table point both reach, nearest the midpoint of the two bases, from each arm's `reach`), `Cell.stop()`.
- Rules:
  - every plan records the joint angles of the other arms; `execute` refuses it if any other arm has
    moved more than 0.5 degrees since;
  - while one arm executes or moves its gripper, motion calls for another arm are refused, with a
    message naming the arm that is moving.

- [ ] **Step 1:** write `test_plan_refused_after_another_arm_moved`.
- [ ] **Step 2:** write `test_second_arm_refused_while_one_moves`.
- [ ] **Step 3:** write `test_handover_point_reachable_by_both`: two toy arms 0.5 m apart give a point
  both `reach` with the jaws pointing down.
- [ ] **Step 4:** write `test_stop_stops_every_arm` (mock stack): during an `orange` execute,
  `cell.stop()` ends it, and all six controllers receive the halt.
- [ ] **Step 5:** write `test_one_kernel_drives_each_arm` (mock stack): from the kernel,
  `cell.black.home()` moves only black's joints, and `cell.so101.observe()["tcp"]` is in the cell
  frame (near the SO-101's base pose from `bases.yaml`).
- [ ] **Step 6:** run: FAIL. Implement. Run: PASS.
- [ ] **Step 7:** commit.

### Task 8: several arms together

**Files:**
- Modify: `src/rua_agent/rua_agent/cell.py`, `ros_client.py` (`plan_joints` already takes any group)
- Test: `test_cell_rules.py`, `test_cell_mock.py`

**Interfaces:**
- Produces: `Cell.plan_together(goals: dict[arm, goal], speed=None) -> Plan` and `Cell.execute(plan_id)`.
  - A goal is a named pose, `{"q": {...}}` or `{"pos": [...], "yaw_deg": ..., "pitch_deg": ...}`.
    Each pose goal is turned into that arm's joint angles by its own `reach` first.
  - The goals are then planned as one joint goal for the smallest SRDF group that holds the named
    arms (a pair group, or `cell`).
  - The plan carries the workspace and speed checks of every arm in it.
  - The interlock treats it as all its arms moving.

- [ ] **Step 1:** write `test_together_picks_the_pair_group` (offline): goals for `orange` and
  `so101` plan on `orange_so101`. All three plan on `cell`.
- [ ] **Step 2:** write `test_together_refused_when_one_goal_unreachable`: the message names the arm.
- [ ] **Step 3:** write `test_two_arms_move_at_once` (mock stack): `plan_together` for `orange` and
  `black` to points 0.1 m apart executes, and both arms end within 2 mm of their goals.
- [ ] **Step 4:** run: FAIL. Implement. Run: PASS.
- [ ] **Step 5:** commit.

### Task 9: skills, open-vocabulary finding, the viewer, the agent's guide

**Files:**
- Modify: `sdk.py`: `cell.pass_object(ref, src, dst)`, plain Python on top, for the agent to read and copy. It uses `who_reaches`, `handover`, `src.pick`, `src.place` at the handover point, then `dst.pick` and `dst.place` (put down and picked up: no handover in the air yet). Also `cell.find(words)`, which perceives with `words` as the SAM 3 text prompt for this look only and returns the matching objects.
- Modify: `scene.py` (a look can take extra prompts), `view.py` (the three twins come from the one URDF already; the border of the visible area is drawn where each perceiving camera's picture meets the table plane, labelled)
- Rewrite: `agent/CLAUDE.md` for the cell (the arms and where they stand, one arm vs together, the interlock and its messages, `pass_object` and `find` as examples to read and copy)
- Test: `test_cell_rules.py` (`test_visible_border_from_camera_pose`: a camera 0.7 m above the board looking down with a 60-degree field gives a quadrilateral on the table, centred under it), `test_cell_mock.py` (`test_pass_object_in_sim`: `--world sim` with one box in orange's reach; `pass_object` leaves it in black's reach)

**Added 5 December, from the user:** tasks vary, so hover, descend, grasp, ascend is one pattern among many. The
example given: two ElRobots screw a nut onto a bolt. One holds the bolt upside down, grasped firmly from the side,
its head resting on the table; the other picks the nut, sets it on the bolt and screws it. So `pick`, `place` and
`pass_object` are examples the agent reads, and it composes the primitives itself. What the primitives lack for
this, each with a test:
- `grasps(ref, side=True)`: proposals with a level approach (pitch 0 and 20) as well as from above
  (`test_side_grasps_approach_level`, ToyArm).
- `allow_contact(a, b, allowed=True)`: lets a held object rest on the table or on another object (a held object
  touching the table is a collision today) (`test_a_held_object_may_rest_on_the_table_when_allowed`, mock stack).
- `sdk.twist(arm, turns, direction)`: the screwing loop on the last joint: turn as far as its limits allow, open,
  turn back, close, until the turns are done; refused when the jaws are empty of the object
  (`test_twist_adds_up_to_the_turns_asked`, ToyArm with a fake gripper).
- `agent/CLAUDE.md`: a section "work out the steps", with the nut and bolt as the worked example: which arm
  holds, from which side, what must stay clear, what may touch what.

- [ ] **Step 1:** write the tests. Run: FAIL.
- [ ] **Step 2:** implement. Run the whole offline suite and the cell mock suite: PASS.
- [ ] **Step 3:** benchmark: `python scripts/bench.py --note "cell stage 2"` on the single-arm
  practice world. No worse than the last entry in `docs/benchmarks/results.jsonl`.
- [ ] **Step 4:** commit.

### Task 10: on the real arms (only when the user asks for this run)

- [ ] **Step 1:** stop the three single-arm stacks by PID or group. Start Station, then `pixi run cell`
  with `read_only:=true` first. The operator moves each arm by hand, and the readings follow.
- [ ] **Step 2:** torque on. Each arm: a camera picture with no person within reach, then `home` at
  speed 0.1, one arm at a time.
- [ ] **Step 3:** `cell.annotate("overhead")`: every arm's jaws on its real jaws. If an arm is off by
  more than 1 cm, run that arm's `calibrate_scene` inside the cell, then `cell_bases.py` and a
  restart.
- [ ] **Step 4:** one real pick per arm, then `pass_object` orange to SO-101, recorded with
  `scripts/record_view.sh`. Results go in `docs/benchmarks.md`, with the timeline entry and
  pictures.

## Not in this plan

- Handover in the air.
- Two arms holding one object.
- Merging detections from both RealSenses (the D435 and D435f perceive in turn).
- The lidars, voice and screen, assembly, the Jetson.
