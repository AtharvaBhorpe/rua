# Cell stage 1: the Station bridge, and the SO-101 under MoveIt through Station

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The SO-101 is planned by MoveIt and moved by NormaCore Station, with our own serial driver out of the path, and the harness refuses to move on stale servo readings.

**Architecture:** Station owns the serial bus. A Python node, the bridge, turns Station's servo registers into `JointState` messages and joint commands into register writes, and `ros2_control` talks to it through the `topic_based_ros2_control` hardware plugin. Everything above `ros2_control` (controllers, MoveIt, the harness) is unchanged.

**Tech Stack:** ROS 2 Jazzy, ros2_control 4.47, MoveIt 2.12, `topic_based_ros2_control` 0.3.0, NormaCore Station 0.1.0-beta.11 and its Python client, pytest, pixi.

**Spec:** `docs/superpowers/specs/2026-12-05-cell-design.md` (this plan is its stage 1; stages 2 to 5 get their own plans).

## Global Constraints

- Write code with the ponytail skill at level ultra (`.claude/skills/ponytail/`): the smallest change that solves the task.
- Test first: no production code without a test that failed first. Run the whole offline suite, `python -m pytest src/rua_agent/test`, before each commit, not only the new file.
- Work on branch `cell-stage1`, one commit per task. Commit messages end with `Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>`.
- Station's Auto Calibrate is never run, from code or from its page: it rewrites gains and sets the overload threshold to 25 %.
- Servo bus of the SO-101: serial `5B91029197`, 6 servos. Its joint file: `src/so_arm101_pgripper/config/hardware/so_arm101_pgripper_follower.control.yaml`.
- The C++ driver is the specification for the bridge: `src/so_arm101_pgripper/src/so_arm101_pgripper_hardware/src/so_arm101_pgripper_hardware.cpp` and `include/so_arm101_pgripper_hardware/tick_conversion.hpp`. Where this plan and that code disagree, the code is right: stop and say so.
- With a real arm powered: take a camera picture and look at it before any motion (no person within reach); run test stacks on their own ROS domain and port, in their own process group, and stop them by group or PID, never `pkill -f`. A real-arm motion only in the tasks marked **operator**.
- Readings older than 0.5 s are not passed on by the bridge; the harness refuses to execute when the bridge's last fresh report is older than 1.0 s.
- After the stage: `docs/timeline.md` (what changed, what went wrong, decisions with alternatives, measurements, what was not tested), a section in `docs/how-it-works.md`, real-arm measurements in `docs/benchmarks.md`, pictures in `docs/images/` (JPEG, at most 1280 wide), the clip named.

## Review Focus

1. The controllers start before the first servo reading arrives, so `ros2_control` commands 0.0 rad on every joint. Expected: the bridge writes nothing, and the arm does not jump. (Task 3, `test_command_far_from_present_is_not_written`.)
2. Station stops or the bus is unplugged while a trajectory runs. Expected: no further writes, the bridge reports the arm stale, the harness refuses the next motion with a message that says why. (Task 3, `test_stale_readings_are_withheld_and_nothing_is_written`; Task 5.)
3. A command holds `nan` for a joint (what `ros2_control` sends before a controller is active). Expected: that joint is not written. (Task 3, `test_nan_command_is_ignored`.)
4. The bus has fewer servos than the joint file names (a loose cable). Expected: the bridge refuses to start that arm and names the missing ids. (Task 3, `test_start_refuses_when_a_servo_is_missing`.)
5. The bridge is stopped with Ctrl-C mid-motion. Expected: torque off on every servo of the arm, as the C++ driver does on deactivate. (Task 3, `test_stop_switches_torque_off`; checked by hand in Task 6.)

---

### Task 1: Step and angle rules of one arm (`servo_map.py`)

**Files:**
- Create: `src/rua_agent/rua_agent/servo_map.py`
- Test: `src/rua_agent/test/test_servo_map.py`

**Interfaces:**
- Produces:
  - `load(path: str | Path, prefix: str = "") -> dict[str, Joint]`, keyed by `prefix + joint name`, in the file's order.
  - `Joint` (frozen dataclass): `id: int`, `center_tick: int = 2048`, `direction: int = 1`, `settings: dict[str, int]` (every other key of the file).
  - `Joint.rad(tick: int) -> float`, `Joint.tick(rad: float) -> int`.
  - `startup_writes(j: Joint) -> list[tuple[int, bytes]]`: `(register, value)` in the order they must be written, torque left off.
  - `goal(tick: int) -> bytes`: the 7 bytes written at register `GOAL = 41`.
  - Register constants: `TORQUE = 40`, `LOCK = 55`, `GOAL = 41`, `POSITION = 56`, `SPEED = 58`.

- [ ] **Step 1: Write the failing tests**

```python
import math
from pathlib import Path
import pytest
from rua_agent import servo_map as sm

SO101 = Path(__file__).parents[2] / "so_arm101_pgripper/config/hardware/so_arm101_pgripper_follower.control.yaml"

def test_centre_step_is_zero_and_a_quarter_turn_is_1024_steps():
    j = sm.Joint(id=1)
    assert j.rad(2048) == 0.0
    assert j.rad(3072) == pytest.approx(math.pi / 2)
    assert j.tick(math.pi / 2) == 3072

def test_reversed_joint_with_its_own_centre():       # the SO-101 gripper: 0 rad open at step 3484, closed at 2048
    j = sm.load(SO101)["gripper"]
    assert (j.id, j.center_tick, j.direction) == (6, 3484, -1)
    assert j.rad(3484) == 0.0
    assert j.rad(2048) == pytest.approx(2.2028, abs=1e-4)
    assert j.tick(2.2028) in (2048, 2049)

def test_angle_to_step_truncates_toward_zero():      # as the C++ driver's int() does
    j = sm.Joint(id=1)
    assert j.tick(0.9 * 2 * math.pi / 4096) == 2048
    assert j.tick(-0.9 * 2 * math.pi / 4096) == 2048

def test_direction_must_be_plus_or_minus_one():
    with pytest.raises(ValueError):
        sm.Joint(id=1, direction=0)

def test_load_keeps_file_order_and_applies_prefix():
    assert list(sm.load(SO101, prefix="so101_")) == ["so101_shoulder_pan", "so101_shoulder_lift", "so101_elbow_flex",
                                                      "so101_wrist_flex", "so101_wrist_roll", "so101_gripper"]

def test_startup_writes_of_the_gripper_in_the_drivers_order():
    le = lambda v: v.to_bytes(2, "little")
    assert sm.startup_writes(sm.load(SO101)["gripper"]) == [
        (40, b"\x00"), (55, b"\x01"),                       # torque off, lock: what follows stays in RAM
        (21, bytes([16])), (22, bytes([32])), (23, bytes([0])), (36, bytes([25])),   # P, D, I, overload
        (9, le(2048)), (11, le(3484)), (16, le(500)), (48, le(500)), (28, le(250)),  # limits, torque limit twice, protection current
        (31, le(779 | 0x800)),                              # homing offset -779: magnitude with the sign in bit 11
    ]

def test_goal_is_acceleration_50_position_time_0_speed_2400():
    assert sm.goal(2185) == bytes([50, 0x89, 0x08, 0, 0, 0x60, 0x09])
```

- [ ] **Step 2: Run them and see them fail**

Run: `python -m pytest src/rua_agent/test/test_servo_map.py -q`
Expected: every test fails with `ImportError: cannot import name 'servo_map'`.

- [ ] **Step 3: Implement `servo_map.py`**

The write order is the C++ driver's `on_init`: torque off (40), lock (55); then, each only if the key is present, one byte: `p_coefficient` 21, `d_coefficient` 22, `i_coefficient` 23, `overload_torque` 36, `return_delay_time` 7, `acceleration` 41; then two bytes little-endian: `range_min` 9, `range_max` 11, `max_torque_limit` 16 and 48, `protection_current` 28; then `homing_offset` 31 as magnitude with the sign in bit 11. Check each register against the `.cpp` before trusting this list.

- [ ] **Step 4: Run the file, then the whole offline suite**

Run: `python -m pytest src/rua_agent/test/test_servo_map.py -q` then `python -m pytest src/rua_agent/test -q`
Expected: 7 passed; the suite as before plus 7 (the ones that need a server are skipped).

- [ ] **Step 5: Commit** `git add src/rua_agent/rua_agent/servo_map.py src/rua_agent/test/test_servo_map.py && git commit -m "Servo map: one arm's step and angle rules, and what the driver writes at start"`

---

### Task 2: Station on this machine, and a link to it (`station_link.py`)

**Files:**
- Create: `src/rua_agent/rua_agent/vendor/norma_core/` (copied), `src/rua_agent/rua_agent/station_link.py`, `config/station/station.yaml`
- Modify: `pixi.toml` (tasks `station-fetch`, `station`), `.gitignore` (`bin/station*`, `station_data/`), `NOTICE`, `src/rua_agent/setup.py` (packages found with `find_packages()`)
- Test: `src/rua_agent/test/test_station_link.py`

**Interfaces:**
- Produces:
  - `decode(entry: bytes) -> dict[str, dict[int, bytes]]`: one `st3215/inference` entry to `{bus serial: {servo id: its register dump}}`; a servo with an empty dump is left out.
  - `class StationLink(host: str = "127.0.0.1:8888")` with `start()`, `stop()` (run the client on a background thread with its own asyncio loop);
    `latest() -> tuple[dict[str, dict[int, bytes]], float]` (newest state and its `time.monotonic()` stamp; `({}, 0.0)` before the first);
    `write(serial: str, servo: int, register: int, value: bytes) -> None`;
    `sync_write(serial: str, register: int, values: dict[int, bytes]) -> None`.

- [ ] **Step 1: Vendor the client.** Copy `vendor/norma_core/` (without `__pycache__`) from `https://github.com/rain-droid/norma-core-5` at `main` to `src/rua_agent/rua_agent/vendor/norma_core/`. It holds NormaCore's `station_py`, `gremlin_py` and the generated protobuf readers (MIT; keep its `LICENSE`, add a line to `NOTICE`). The code imports itself by absolute paths (`software.station...`, `target.gen_python...`, `shared.gremlin_py...`), so `station_link.py` puts that directory on `sys.path` before importing, as `src/elrobot/norma.py` does in that repository.

- [ ] **Step 2: Write the failing test**

```python
from rua_agent import station_link as sl

def test_decode_gives_each_bus_its_servo_dumps():
    st = sl.st3215                      # the vendored generated module
    dump = bytes(range(0x47))
    entry = st.InferenceState(buses=[st.InferenceState_BusState(
        bus=st.ST3215Bus(serial_number="5B91029197"),
        motors=[st.InferenceState_MotorState(id=1, state=dump), st.InferenceState_MotorState(id=2, state=b"")])]).encode()
    assert sl.decode(bytes(entry)) == {"5B91029197": {1: dump}}
```

(If a writer class takes other field names, they are the reader's getters without `get_`; read them in the vendored `st3215.py`.)

- [ ] **Step 3: Run it and see it fail**

Run: `python -m pytest src/rua_agent/test/test_station_link.py -q`
Expected: FAIL, `ImportError: cannot import name 'station_link'`.

- [ ] **Step 4: Implement `decode` and `StationLink`.** Follow `StationLink` in `norma-core-5` (`src/elrobot/link.py`, lines 129 to 262 and 338 to 361): follow the queue `st3215/inference`, keep only the newest entry (the upstream client applies backpressure when a reader is slow), reconnect after 3 s without state. A command is `st3215.Command(target_bus_serial=..., write=... | sync_write=...)` wrapped in `commands.DriverCommand(type=drivers.StationCommandType.STC_ST3215_COMMAND, body=cmd.encode())` and sent with `send_commands`, time-out 1 s.

- [ ] **Step 5: Run the file, then the suite.** Expected: 1 passed; suite green.

- [ ] **Step 6: Station itself.** `config/station/station.yaml`: the servo driver only.

```yaml
drivers:
  st3215: {enabled: true, current-threshold: 100, deadband: 20}
  vesc-trampa: {enabled: false, port-baud-rate: 115200}
  system-info: false
  usb-video: {enabled: false}        # the cameras stay with the kernel driver: the harness reads them
  hikmicro-thermal: {enabled: false}
  yahboom-dogzilla-lite: {enabled: false}
  arduino-nicla-sense-me: {enabled: false}
```

pixi tasks: `station-fetch` downloads `station-linux-amd64.tar.gz` of release `v0.1.0-beta.11` from `norma-core/norma-core` and unpacks `station` into `bin/`; `station` runs `bin/station --config config/station/station.yaml --tcp ${RUA_STATION:-127.0.0.1:8888} --web 127.0.0.1:8889 --normfs-base-folder ${RUA_WORKDIR:-$HOME/.rua}/station_data`.

- [ ] **Step 7: Check against the real Station, reading only (no motion; no operator needed, but look at a camera picture first).**

Run `pixi run station-fetch && pixi run station` in its own process group, then
`python -c "import time; from rua_agent.station_link import StationLink; l = StationLink(); l.start(); time.sleep(2); s, t = l.latest(); print({k: sorted(v) for k, v in s.items()}); l.stop()"`
Expected: three buses, `5B91029197` with servos 1 to 6, the two ElRobot buses with 1 to 8. Stop Station by PID.

- [ ] **Step 8: Commit** `Station: a pinned release, its client vendored, and a link that reads and writes servo registers`

---

### Task 3: The bridge's rules (`station_bridge.py`, no ROS)

**Files:**
- Create: `src/rua_agent/rua_agent/station_bridge.py`, `src/rua_agent/test/fake_station.py`
- Test: `src/rua_agent/test/test_station_bridge.py`

**Interfaces:**
- Consumes: `servo_map.load`, `Joint`, `startup_writes`, `goal`, the register constants; a link with `latest`, `write`, `sync_write` as in Task 2.
- Produces:
  - `class Bridge(link, arms: dict[str, Arm], clock=time.monotonic)` with `Arm = namedtuple("Arm", "serial joints read_only")`, `joints` from `servo_map.load`.
  - `start() -> None`: raises `RuntimeError` naming the missing servo ids when a bus lacks any servo of its joint file; otherwise per servo `startup_writes`, then (unless `read_only`) goal = present step and torque on.
  - `state(arm: str) -> tuple[list[str], list[float], list[float]] | None`: names, angles (rad), speeds (rad/s, sign-magnitude in bit 15 decoded, times `direction`); `None` when the newest reading is older than `STALE_S = 0.5`.
  - `command(arm: str, names: list[str], positions: list[float]) -> None`.
  - `stop() -> None`: torque off on every servo of every arm that is not `read_only`.
  - `status() -> dict`: `{"arms": {name: {"fresh": bool, "age_s": float}}}`.
  - `JUMP_RAD = 0.5`.
- `fake_station.py` (test utility, not shipped): `FakeLink(buses: dict[str, dict[int, int]])` holding one step per servo, with `latest()`, `write()`, `sync_write()` that record every call in `.calls` as `("write", serial, servo, register, value)` or `("sync", serial, register, values)`, `set_step(serial, servo, step)`, `set_age(seconds)`, and a `clock()` the bridge is given.

- [ ] **Step 1: Write the failing tests.** The helper in the test file is `so101(present: dict[int, int] | None = None, read_only: bool = False) -> tuple[Bridge, FakeLink]`: it builds `fake = FakeLink({"5B91029197": present or {i: 2048 for i in range(1, 7)}})` and `Bridge(fake, {"so101": Arm("5B91029197", servo_map.load(SO101), read_only)}, clock=fake.clock)`.

```python
def test_start_writes_each_servos_settings_then_holds_where_it_is_then_torque_on():
    b, fake = so101(); b.start()
    for_servo_6 = [c[3:] for c in fake.calls if c[0] == "write" and c[2] == 6]
    assert for_servo_6 == [(r, v) for r, v in servo_map.startup_writes(b.arms["so101"].joints["gripper"])] + [(41, servo_map.goal(2048)), (40, b"\x01")]

def test_read_only_arm_gets_no_torque_and_no_goal():
    b, fake = so101(read_only=True); b.start()
    assert not [c for c in fake.calls if c[0] == "write" and c[3] in (40, 41) and c[4] != b"\x00"]

def test_start_refuses_when_a_servo_is_missing():
    b, fake = so101(present={1: 2048, 2: 2048, 3: 2048})
    with pytest.raises(RuntimeError, match=r"4, 5, 6"):
        b.start()

def test_state_is_angles_in_file_order():
    b, fake = so101(); fake.set_step("5B91029197", 1, 3072)
    names, pos, vel = b.state("so101")
    assert names[0] == "shoulder_pan" and pos[0] == pytest.approx(math.pi / 2) and pos[5] == pytest.approx(2.2028, abs=1e-4)

def test_command_becomes_one_sync_write_of_goals():
    b, fake = so101(); b.start(); fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.1])
    assert fake.calls == [("sync", "5B91029197", 41, {1: servo_map.goal(2048 + 65)})]      # int(0.1 * 4096 / 2 pi) = 65

def test_command_far_from_present_is_not_written():      # controllers started before the first reading: 0.0 for a joint at 1 rad
    b, fake = so101(); fake.set_step("5B91029197", 2, 2048 + 652); b.start(); fake.calls.clear()
    b.command("so101", ["shoulder_lift"], [0.0])
    assert fake.calls == []

def test_nan_command_is_ignored():
    b, fake = so101(); b.start(); fake.calls.clear()
    b.command("so101", ["shoulder_pan", "elbow_flex"], [float("nan"), 0.05])
    assert list(fake.calls[0][3]) == [3]

def test_stale_readings_are_withheld_and_nothing_is_written():
    b, fake = so101(); b.start(); fake.calls.clear(); fake.set_age(0.6)
    assert b.state("so101") is None
    b.command("so101", ["shoulder_pan"], [0.1])
    assert fake.calls == [] and b.status()["arms"]["so101"]["fresh"] is False

def test_unknown_joint_in_a_command_is_ignored():
    b, fake = so101(); b.start(); fake.calls.clear()
    b.command("so101", ["no_such_joint"], [0.1])
    assert fake.calls == []

def test_stop_switches_torque_off():
    b, fake = so101(); b.start(); fake.calls.clear(); b.stop()
    assert fake.calls == [("sync", "5B91029197", 40, {i: b"\x00" for i in range(1, 7)})]
```

- [ ] **Step 2: Run and see them fail** (`ImportError: cannot import name 'station_bridge'`).
- [ ] **Step 3: Implement `fake_station.py`, then `Bridge`.** A command is refused as a whole joint (not clamped) when it is more than `JUMP_RAD` from that joint's present angle; log it once per second at most.
- [ ] **Step 4: Run the file, then the suite.** Expected: 10 passed; suite green.
- [ ] **Step 5: Commit** `Station bridge: the rules between servo registers and joint angles, tested against a fake Station`

---

### Task 4: The bridge as a ROS node, and a launch for the SO-101 through Station

**Files:**
- Modify: `pixi.toml` (dependency `ros-jazzy-topic-based-ros2-control`; tasks `so101-station`, `so101-station-rviz`), `src/rua_agent/setup.py` (console script `station_bridge = rua_agent.station_bridge:main`, the new config and launch files are already globbed), `src/rua_agent/package.xml` (exec depend `topic_based_ros2_control`)
- Modify: `src/rua_agent/rua_agent/station_bridge.py` (add `main()`)
- Create: `src/rua_agent/launch/so101_station.launch.py`, `src/rua_agent/config/so101_station_controllers.yaml`

**Interfaces:**
- Consumes: `Bridge`, `Arm`, `StationLink`, `servo_map.load`.
- Produces:
  - Node `station_bridge`, parameters `station` (default `127.0.0.1:8888`), `arms` (list of names), and per arm `<name>.serial`, `<name>.joint_file`, `<name>.prefix` (default empty), `<name>.read_only` (default false), `<name>.states_topic`, `<name>.commands_topic`.
  - At 50 Hz: publishes `sensor_msgs/JointState` on each arm's states topic (nothing while stale; QoS sensor data, which is what `TopicBasedSystem` subscribes with); every `JointState` on a commands topic goes to `Bridge.command`. At 5 Hz: `std_msgs/String` JSON of `Bridge.status()` on `/station_bridge/status`. On shutdown: `Bridge.stop()`.
  - `so101_station.launch.py`, arguments `read_only` (default `false`), `confirm_hardware` (must be `MOVE_REAL_ARM` unless `read_only`), `use_rviz`: the SO-101 MoveIt stack as `so_arm101_pgripper_moveit_config/launch/real.launch.py` builds it, but with `ros2_control_plugin` = `topic_based_ros2_control/TopicBasedSystem`, `so101_station_controllers.yaml`, and the bridge node. Single arm, so the plugin's default topics are used: states `/robot_joint_states`, commands `/robot_joint_commands`.
  - `so101_station_controllers.yaml`: the SO-101's `ros2_controllers.yaml` plus, on `arm_controller`, `constraints: {stopped_velocity_tolerance: 0.05, goal_time: 1.0, <each joint>: {trajectory: 0.3, goal: 0.05}}` (the ElRobot's stall abort).

- [ ] **Step 1: Add the dependency and build.** `pixi add ros-jazzy-topic-based-ros2-control && pixi run build`. Then confirm the plugin's name and parameters in `.pixi/envs/default/share/topic_based_ros2_control/` (`topic_based_ros2_control/TopicBasedSystem`; `joint_states_topic`, `joint_commands_topic`, `trigger_joint_command_threshold`). If they differ from this plan, stop and say so.
- [ ] **Step 2: Write `main()`, the controllers file and the launch file.** `main()` holds no rules: it only maps parameters and messages onto `Bridge`. The SO-101's ros2_control xacro exports a `current` state interface that `TopicBasedSystem` may not provide; if the controller manager refuses to start because of it, pass `use_ros2_control:=false` to the SO-101 xacro and add a `<ros2_control>` block with position command and position and velocity state interfaces in a new `src/rua_agent/config/so101_station.ros2_control.xacro`. Say which was needed.
- [ ] **Step 3 (operator at the arm; no torque, no motion commanded): read-only check.** Look at a camera picture. `pixi run station`, then `pixi run so101-station-rviz` (`read_only:=true`). Expected: `ros2 control list_hardware_components` shows the system active; `ros2 topic hz /joint_states` about 50; the operator moves each joint by hand and the model in RViz follows in the same direction and stops where the arm stops; `ros2 topic echo --once /station_bridge/status` shows `"fresh": true`. Save an RViz screenshot beside a camera frame to `docs/images/`.
- [ ] **Step 4: Stale check, by hand.** With the read-only stack up, stop Station (by PID). Expected within a second: status shows `"fresh": false`, `/robot_joint_states` falls silent. Start Station again: fresh within 5 s.
- [ ] **Step 5: Run the offline suite and commit** `Station bridge node, and the SO-101's MoveIt stack on Station instead of the serial driver`

---

### Task 5: The harness refuses to move on stale readings

**Files:**
- Modify: `src/rua_agent/rua_agent/ros_client.py` (subscribe to `/station_bridge/status`), `src/rua_agent/rua_agent/harness.py` (`execute`, `gripper`)
- Test: `src/rua_agent/test/test_plan.py` or a new `test_stale.py`, in the style of `test_arm.py` (a `SimpleNamespace` as `self`)

**Interfaces:**
- Consumes: the status message of Task 4.
- Produces:
  - `MoveItClient.readings_age() -> float | None`: seconds since the bridge last reported every arm fresh; `None` when no bridge has ever reported (mock hardware, the practice world, the C++ driver).
  - `Harness._fresh() -> None`: raises `HarnessError` when `readings_age()` is over `1.0`; called first in `execute` and `gripper`.

- [ ] **Step 1: Write the failing tests**

```python
def test_motion_is_refused_when_servo_readings_are_old():
    h = SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: 2.4))
    with pytest.raises(HarnessError, match=r"servo readings are 2\.4 s old"):
        Harness._fresh(h)

def test_no_bridge_means_no_refusal():                # mock hardware and the practice world have none
    Harness._fresh(SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: None)))

def test_fresh_readings_pass():
    Harness._fresh(SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: 0.2)))
```

- [ ] **Step 2: Run and see them fail** (`AttributeError: type object 'Harness' has no attribute '_fresh'`).
- [ ] **Step 3: Implement.** The message: `"the servo readings are {age:.1f} s old: Station or the bridge has stopped. Nothing was moved. Tell the operator."`
- [ ] **Step 4: Run the suite.** Then, if the mock stack can be run (own ROS domain and port; the practice world as in `CLAUDE.md`), the simulator suite too: it must pass unchanged, since there is no bridge there.
- [ ] **Step 5: Commit** `Harness: no motion on servo readings older than a second`

---

### Task 6 (operator): the SO-101 moves through Station, and the record

**Files:**
- Modify: `docs/timeline.md`, `docs/how-it-works.md` (new section "Station as the hardware layer"), `docs/benchmarks.md`, `README.md` (the new tasks), `agent/CLAUDE.md` only if a call's behaviour changed (the stale refusal: one line)

- [ ] **Step 1: Before anything moves.** Camera picture, looked at: no person within reach. Start a recording (`scripts/record_view.sh start station-so101` once `pixi run view` is up; else an overhead-camera clip into `recordings/`).
- [ ] **Step 2: Start the stack with torque.** `pixi run station`; `pixi run so101-station` (`confirm_hardware:=MOVE_REAL_ARM`); `rua serve --robot so101_pgripper --confirm`. Expected: the arm holds its pose when torque comes on and does not move (Review Focus 1).
- [ ] **Step 3: Three motions through the harness, each confirmed at the server's terminal:** one joint by 10 degrees and back (`ep.plan_joints`); `ep.plan_named("ready")`; `ep.gripper("close")` then `"open"`. For each, note the tracking: largest difference between commanded and reported angle (from `/arm_controller/controller_state`), and whether the trajectory finished without the 0.3 rad abort.
- [ ] **Step 4: Ctrl-C the stack mid-hold.** Expected: torque off, the arm goes limp (support it) (Review Focus 5).
- [ ] **Step 5: Write the record.** Timeline entry (what changed; what went wrong, cause, correction; the decision Station-with-bridge against our driver, and what was measured: state rate, tracking error, the stale check; what was not tested: the ElRobots, a long trajectory). How-it-works section: the problem (one program per serial port, and the sponsor's layer), the idea (registers in, registers out, the C++ driver as the specification, the jump guard and why), where the code is. Benchmarks: the tracking numbers, dated. Pictures.
- [ ] **Step 6: Commit** `Record: the SO-101 on Station`
