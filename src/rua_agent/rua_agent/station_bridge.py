"""The Station bridge: NormaCore Station's servo registers on one side, joint angles for ros2_control on the other.

Station owns the serial buses. This does what the C++ driver (so_arm101_pgripper_hardware) did on the port itself:
the same start-up writes, the same step and angle rules (servo_map.py), torque off when it stops. Two rules are its own:
readings older than STALE_S are not passed on, and a joint takes no command until one arrives within ARM_RAD of
where the joint is. ros2_control commands 0.0 on every joint until a controller takes it over, and a controller's first
command is the joint's present angle: on 5 December a looser rule let the real SO-101's wrist go to zero at start-up.
"""

import logging
import math
import time
from collections import namedtuple

from . import servo_map as sm

log = logging.getLogger("rua.bridge")
STALE_S = 0.5
ARM_RAD = 0.05   # a joint takes its first command only this close to where it is
JUMP_RAD = 0.5   # and no later command farther than this
Arm = namedtuple("Arm", "serial joints read_only")   # joints: servo_map.load(...)


def _word(dump, register):
    return dump[register] | dump[register + 1] << 8


class Bridge:
    def __init__(self, link, arms, clock=time.monotonic):
        self.link, self.arms, self.clock = link, arms, clock
        self._warned = -math.inf
        self._armed = set()   # (arm, joint) that a command has met where the joint is

    def _read(self, arm):
        """{servo id: register dump} of the arm's bus, and how old that reading is."""
        state, stamp = self.link.latest()
        return state.get(self.arms[arm].serial, {}), self.clock() - stamp

    def start(self):
        """The driver's start-up writes on every servo; then, on an arm that may move, hold where it is and torque on."""
        for name, arm in self.arms.items():   # every arm is checked before any servo is written
            dumps, age = self._read(name)
            if age > STALE_S:
                raise RuntimeError(f"{name}: Station's newest readings are {age:.1f} s old. Is Station running, and the arm powered?")
            missing = [str(j.id) for j in arm.joints.values() if j.id not in dumps]
            if missing:
                raise RuntimeError(f"{name}: bus {arm.serial} has no servo {', '.join(missing)}. Check its cable.")
        for name, arm in self.arms.items():
            dumps, _ = self._read(name)
            for j in arm.joints.values():
                for register, value in sm.startup_writes(j):
                    self.link.write(arm.serial, j.id, register, value)
                if not arm.read_only:
                    self.link.write(arm.serial, j.id, sm.GOAL, sm.goal(_word(dumps[j.id], sm.POSITION)))   # torque on must not jump
                    self.link.write(arm.serial, j.id, sm.TORQUE, b"\x01")

    def state(self, arm):
        """(names, angles in rad, speeds in rad/s) in the joint file's order, or None while the readings are stale."""
        dumps, age = self._read(arm)
        joints = self.arms[arm].joints
        if age > STALE_S or any(j.id not in dumps for j in joints.values()):
            return None
        speed = [_word(dumps[j.id], sm.SPEED) for j in joints.values()]   # magnitude, sign in bit 15
        return (list(joints), [j.rad(_word(dumps[j.id], sm.POSITION)) for j in joints.values()],
                [j.direction * (-(s & 0x7FFF) if s & 0x8000 else s) * 2 * math.pi / sm.STEPS for j, s in zip(joints.values(), speed)])

    def command(self, arm, names, positions):
        a, now = self.arms[arm], self.state(arm)
        if a.read_only:
            return
        if now is None:
            self._armed -= {(arm, n) for n in a.joints}   # after a gap every joint must be met again
            return
        present, goals = dict(zip(now[0], now[1])), {}
        for n, p in zip(names, positions):
            if n not in a.joints or math.isnan(p):
                continue
            away = abs(p - present[n])
            if away > (JUMP_RAD if (arm, n) in self._armed else ARM_RAD):
                if self.clock() - self._warned > 1.0:
                    self._warned = self.clock()
                    log.warning("%s %s: a command of %.2f rad is %.2f rad from the joint. Not written.", arm, n, p, away)
                continue
            self._armed.add((arm, n))
            goals[a.joints[n].id] = sm.goal(a.joints[n].tick(p))
        if goals:
            self.link.sync_write(a.serial, sm.GOAL, goals)

    def stop(self):
        for a in self.arms.values():
            if not a.read_only:
                self.link.sync_write(a.serial, sm.TORQUE, {j.id: b"\x00" for j in a.joints.values()})

    def status(self):
        return {"arms": {n: {"fresh": self.state(n) is not None, "age_s": self._read(n)[1]} for n in self.arms}}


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
                                 lambda m, a=a: bridge.command(a, m.name, m.position), 1)
    bridge = Bridge(link, arms)
    deadline = time.monotonic() + 15.0
    while link.latest()[1] == 0.0 and time.monotonic() < deadline:   # Station's first state
        time.sleep(0.1)
    bridge.start()
    node.get_logger().info(f"station bridge: {', '.join(f'{a} on {arm.serial}' + (' (read only)' if arm.read_only else '') for a, arm in arms.items())}")

    def publish():
        for a, pub in states.items():
            s = bridge.state(a)
            if s is not None:
                m = JointState(name=s[0], position=s[1], velocity=s[2])
                m.header.stamp = node.get_clock().now().to_msg()
                pub.publish(m)

    status = node.create_publisher(String, "/station_bridge/status", 1)
    node.create_timer(0.02, publish)
    node.create_timer(0.2, lambda: status.publish(String(data=json.dumps(bridge.status()))))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        bridge.stop()   # torque off, as the driver does when it is deactivated
