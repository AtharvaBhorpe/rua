"""The Station bridge: NormaCore Station's servo registers on one side, joint angles for ros2_control on the other.

Station owns the serial buses. This does what the C++ driver (so_arm101_pgripper_hardware) did on the port itself:
the same start-up writes, the same step and angle rules (servo_map.py), torque off when it stops. Two rules are its own:
readings older than STALE_S are not passed on, and a joint takes no command until one arrives within ARM_RAD of
where the joint is (or its servo already drives to it, the joint near: a held load sags under its goal); after that each command must be within JUMP_RAD of the one before. ros2_control commands 0.0 on
every joint until a controller takes it over, and a controller's first command is the joint's present angle: on
5 December a looser rule let the real SO-101's wrist go to zero at start-up, and a rule that compared every command
with the joint's present angle stopped the gripper, which lags its commands, a third of the way closed.
"""

import logging
import math
import time
import traceback
from collections import namedtuple

from . import servo_map as sm

log = logging.getLogger("rua.bridge")
STALE_S = 0.5
ARM_RAD = 0.05   # a joint takes its first command only this close to where it is
OUTSIDE_STEPS = 100   # a joint may rest this far outside its range (the SO-101's shoulder, under its own weight); torque on moves it in
JUMP_RAD = 0.2   # and a later one only this close to the command before (the fastest trajectory steps 0.05 rad in a cycle)
Arm = namedtuple("Arm", "serial joints read_only")   # joints: servo_map.load(...)


DUMP_LEN = 0x47   # a whole register dump: Station once sent one cut short (5 Dec), and reading past its end killed the bridge


def _word(dump, register):
    return dump[register] | dump[register + 1] << 8


class Bridge:
    def __init__(self, link, arms, clock=time.monotonic):
        self.link, self.arms, self.clock = link, arms, clock
        self._warned = -math.inf
        self._last = {}   # (arm, joint) -> the last command written; absent until a command has met the joint where it is
        self._gripper_armed = set()   # (arm, joint) of grippers met once: they take every command after (a closed gripper never meets its command)

    def _read(self, arm):
        """{servo id: register dump} of the arm's bus, and how old its oldest servo's reading is: Station sends a message
        whether or not it has read every servo again (5 Dec: some of the orange's servos went 10 s unread)."""
        state, stamp = self.link.latest()
        a = self.arms[arm]
        dumps = {i: d for i, d in state.get(a.serial, {}).items() if len(d) >= DUMP_LEN}   # a short dump is no reading
        return dumps, self.clock() - stamp + self.link.lag(a.serial, [j.id for j in a.joints.values()])

    def start(self):
        """The driver's start-up writes on every servo; then, on an arm that may move, hold where it is and torque on."""
        for name, arm in self.arms.items():   # every arm is checked before any servo is written
            dumps, age = self._read(name)
            if age > STALE_S:
                raise RuntimeError(f"{name}: Station's newest readings are {age:.1f} s old. Is Station running, and the arm powered?")
            missing = [str(j.id) for j in arm.joints.values() if j.id not in dumps]
            if missing:
                raise RuntimeError(f"{name}: bus {arm.serial} has no servo {', '.join(missing)}. Check its cable.")
            for n, j in arm.joints.items():   # with torque on, a servo outside its limits drives to the nearest one
                pos, lo, hi = _word(dumps[j.id], sm.POSITION), j.settings.get("range_min", 0), j.settings.get("range_max", sm.STEPS - 1)
                if not arm.read_only and not lo - OUTSIDE_STEPS <= pos <= hi + OUTSIDE_STEPS:
                    raise RuntimeError(f"{name}: {n} reads {pos}, outside its range {lo}..{hi}: torque on would drive it there. "
                                       "Move it inside by hand, with torque off, first.")
            for j in arm.joints.values():   # a different offset would move every reading: compare the register itself, as stored
                stored, want = _word(dumps[j.id], 31), dict(sm.startup_writes(j)).get(31)
                if want is not None and stored != int.from_bytes(want, "little"):
                    raise RuntimeError(f"{name}: servo {j.id}'s offset register holds 0x{stored:04X}, its joint file would write "
                                       f"0x{int.from_bytes(want, 'little'):04X}. Is this the joint file of this arm? A calibration made "
                                       "elsewhere (Station's) stores it differently: leave homing_offset out of the joint file.")
        written = self.clock()
        for arm in self.arms.values():
            for j in arm.joints.values():
                for register, value in sm.startup_writes(j):
                    self.link.write(arm.serial, j.id, register, value)
        deadline = time.monotonic() + 2.0
        while self.link.latest()[1] <= written:   # the goal at torque-on comes from a reading taken after the writes
            if time.monotonic() > deadline:
                raise RuntimeError("no reading from Station after the start-up writes: torque left off")
            time.sleep(0.02)
        for name, arm in self.arms.items():
            dumps, _ = self._read(name)
            for j in arm.joints.values():
                if not arm.read_only:
                    self.link.write(arm.serial, j.id, sm.GOAL, sm.goal(_word(dumps[j.id], sm.POSITION)))   # torque on must not jump
                    self.link.write(arm.serial, j.id, sm.TORQUE, b"\x01")

    def state(self, arm):
        """(names, angles in rad, speeds in rad/s) in the joint file's order, or None while the readings are stale."""
        dumps, age = self._read(arm)
        joints = self.arms[arm].joints
        if age > STALE_S or any(j.id not in dumps for j in joints.values()):
            self._disarm(arm)   # after a gap every joint must be met again, whether or not a command came during it
            return None
        speed = [_word(dumps[j.id], sm.SPEED) for j in joints.values()]   # magnitude, sign in bit 15
        return (list(joints), [j.rad(_word(dumps[j.id], sm.POSITION)) for j in joints.values()],
                [j.direction * (-(s & 0x7FFF) if s & 0x8000 else s) * 2 * math.pi / sm.STEPS for j, s in zip(joints.values(), speed)])

    def command(self, arm, names, positions):
        a, now = self.arms[arm], self.state(arm)
        if a.read_only:
            return
        if now is None:
            return
        if not self._torque(arm):   # a servo lost power: it is limp, and the settings written at start are gone
            self._disarm(arm)
            self._warn("%s: a servo's torque is off. No command is written: start the stack again.", arm)
            return
        present, goals, dumps = dict(zip(now[0], now[1])), {}, self._read(arm)[0]
        for n, p in zip(names, positions):
            if n not in a.joints or math.isnan(p):
                continue
            last = self._last.get((arm, n))
            # written if it meets the joint where it is, or carries on from the command before (the joint may lag far behind that);
            # a gripper met once takes every command: held shut on an object it never meets its command again, and must still open
            # or the servo already drives to it, near where it is (re-met after a gap while it sags under a load: it changes nothing)
            held = a.joints[n].rad(_word(dumps[a.joints[n].id], sm.GOAL + 1))
            if ((arm, n) not in self._gripper_armed and abs(p - present[n]) > ARM_RAD and (last is None or abs(p - last) > JUMP_RAD)
                    and not (abs(p - held) <= ARM_RAD and abs(present[n] - held) <= JUMP_RAD)):
                self._warn("%s %s: a command of %.2f rad, with the joint at %.2f and the last command %s. Not written.",
                           arm, n, p, present[n], "none" if last is None else f"{last:.2f}")
                continue
            self._last[arm, n] = p
            if n.endswith("gripper"):
                self._gripper_armed.add((arm, n))
            goals[a.joints[n].id] = sm.goal(a.joints[n].tick(p))
        if goals:
            try:
                self.link.sync_write(a.serial, sm.GOAL, goals)
            except Exception as e:   # Station gone mid-motion: the node must live to say so and to come back
                self._disarm(arm)
                self._warn("%s: a command could not be written (%r).", arm, e)

    def stop(self):
        for name, a in self.arms.items():
            if not a.read_only:
                try:
                    self.link.sync_write(a.serial, sm.TORQUE, {j.id: b"\x00" for j in a.joints.values()})
                except Exception as e:   # the other arms still get theirs
                    log.error("%s: torque could not be switched off (%r)", name, e)

    def status(self):
        return {"arms": {n: {"fresh": self.state(n) is not None, "age_s": self._read(n)[1], "torque": self._torque(n)} for n in self.arms}}

    def _torque(self, arm):
        """Every servo of the arm reads torque on (or the arm is read-only and has none)."""
        dumps, a = self._read(arm)[0], self.arms[arm]
        return a.read_only or all(dumps.get(j.id, b"")[sm.TORQUE:sm.TORQUE + 1] == b"\x01" for j in a.joints.values())

    def _disarm(self, arm):
        for n in self.arms[arm].joints:
            self._last.pop((arm, n), None)

    def _warn(self, *msg):
        if self.clock() - self._warned > 1.0:   # at most one a second
            self._warned = self.clock()
            log.warning(*msg)


def end(bridge, started, deliberate, say):
    """How the bridge leaves the arms. A deliberate stop, or a start that did not finish: torque off, as the driver does.
    An end by an error: torque stays on and every servo holds its last goal (the arms freeze, with nothing driving them),
    the operator's choice after all three arms dropped on 5 Dec."""
    if deliberate or not started:
        bridge.stop()
    else:
        say("the station bridge ended by an error: torque left on, every servo holding its last goal. Start the stack again.")


def main():
    """The ROS node. It holds no rules: parameters and messages onto a Bridge."""
    import json

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    from .station_link import StationLink

    rclpy.init()
    node = rclpy.create_node("station_bridge")
    logging.basicConfig(level=logging.INFO)

    def param(name, default):
        return node.declare_parameter(name, default).value

    link = StationLink(param("station", "127.0.0.1:8888"))
    link.start()
    arms, states = {}, {}
    for a in param("arms", ["arm"]):
        arms[a] = Arm(param(f"{a}.serial", ""), sm.load(param(f"{a}.joint_file", ""), param(f"{a}.prefix", "")), param(f"{a}.read_only", False))
        states[a] = node.create_publisher(JointState, param(f"{a}.states_topic", "/robot_joint_states"), qos_profile_sensor_data)
        node.create_subscription(JointState, param(f"{a}.commands_topic", "/robot_joint_commands"),
                                 lambda m, a=a: guarded(a, bridge.command, a, m.name, m.position), 1)
    bridge = Bridge(link, arms)

    def guarded(a, f, *args):
        """A command that fails is not written, and the arm's joints must be met again: the bridge lives on (its end is torque off)."""
        try:
            f(*args)
        except Exception:
            node.get_logger().error(f"{a}: a command failed, not written:\n{traceback.format_exc(limit=3)}")
            bridge._disarm(a)

    deadline = time.monotonic() + 15.0
    while link.latest()[1] == 0.0 and time.monotonic() < deadline:   # Station's first state
        time.sleep(0.1)
    started = deliberate = False
    try:
        bridge.start()
        started = True
        node.get_logger().info(f"station bridge: {', '.join(f'{a} on {arm.serial}' + (' (read only)' if arm.read_only else '') for a, arm in arms.items())}")

        def publish():
            for a, pub in states.items():
                try:
                    s = bridge.state(a)
                except Exception:   # one bad message from Station must not end the bridge: its end switches every arm's torque off
                    node.get_logger().error(f"{a}: reading Station's state failed, withheld:\n{traceback.format_exc(limit=3)}")
                    bridge._disarm(a)
                    continue
                if s is not None:
                    m = JointState(name=s[0], position=s[1], velocity=s[2])
                    m.header.stamp = node.get_clock().now().to_msg()
                    pub.publish(m)

        status = node.create_publisher(String, "/station_bridge/status", 1)
        node.create_timer(0.02, publish)
        def report():
            try:
                status.publish(String(data=json.dumps(bridge.status())))
            except Exception:   # no report is read as stale by the harness: nothing moves
                node.get_logger().error(f"the status report failed:\n{traceback.format_exc(limit=3)}")

        node.create_timer(0.2, report)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        deliberate = True
    finally:
        end(bridge, started, deliberate, node.get_logger().error)
