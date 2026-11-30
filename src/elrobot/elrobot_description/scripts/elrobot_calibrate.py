#!/usr/bin/env python3
"""Calibrate the ElRobot's 8 ST3215 servos straight on the Feetech bus (no NormaCore Station)
and write the files the ros2_control driver reads.

  pixi run elrobot-calibrate --port /dev/ttyACM0

Steps (torque stays OFF the whole time; support the arm):
  1. Put the arm in its ZERO pose: the pose RViz shows with every joint at 0 (`pixi run elrobot-display`):
     arm straight out and level, jaws closed. Press Enter. Each servo's homing offset is written
     so that this pose reads tick 2048, which the driver maps to 0 rad.
  2. Move every joint slowly through its whole range, end stop to end stop, and open and close
     the jaws fully. Press Enter. The ranges are recorded.
  3. The script writes config/elrobot/elrobot.control.yaml (with the EEPROM values the driver
     writes at start-up) and elrobot.state.yaml (read-only use).

Then check it before any motion: `pixi run elrobot-real-rviz` (torque off) and move each joint by
hand; RViz must follow in the same direction. If one goes the wrong way, set its `direction` to -1
in elrobot.control.yaml and elrobot.state.yaml.

Note: this rewrites the servos' EEPROM homing offsets and angle limits. A calibration made with
the NormaCore Station is replaced.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import tempfile
from pathlib import Path

JOINTS = {f"joint_{i}": i for i in range(1, 8)}
GRIPPER = ("gripper", 8)
CENTER = 2048
LEROBOT_CENTER = 2047      # LeRobot's set_half_turn_homings puts the current pose at 2047
RAD_PER_TICK = 2 * math.pi / 4096
# URDF limits (rad) from elrobot_follower.urdf; the servo's angle limits are never set wider.
URDF_LIMITS = {
    "joint_1": (-1.5509, 1.5509), "joint_2": (-1.6122, 1.6122), "joint_3": (-1.7610, 1.7610),
    "joint_4": (-1.7533, 1.7533), "joint_5": (-2.62, 3.252), "joint_6": (-1.3775, 1.7641),
    "joint_7": (-3.2014, 2.7336), "gripper": (0.0, 2.2028),
}
MARGIN_TICKS = 8


def to_driver(homing: dict[str, int], mins: dict[str, int], maxes: dict[str, int]) -> dict:
    """LeRobot readings (zero pose at 2047) -> driver entries (zero pose at 2048).

    Arm joints: centre 2048 is 0 rad, direction +1; the angle limits are the measured stops,
    clipped to the URDF limits. Gripper: the closed end is 0 rad and the joint grows as the
    jaws open, whichever way the servo turns."""
    out = {}
    for name, sid in list(JOINTS.items()) + [GRIPPER]:
        off = homing[name] - (CENTER - LEROBOT_CENTER)
        lo, hi = mins[name] + 1, min(4095, maxes[name] + 1)
        if not lo < hi:
            raise ValueError(f"{name}: no range recorded (move it end to end)")
        ulo, uhi = URDF_LIMITS[name]
        if name == "gripper":
            # the jaws were closed at the zero pose, so one end of the sweep is near 2048
            if min(abs(lo - CENTER), abs(hi - CENTER)) > 64:
                raise ValueError("gripper: close the jaws in the zero pose, then sweep them fully open")
            opens_up = abs(lo - CENTER) <= abs(hi - CENTER)
            span = min(abs((hi if opens_up else lo) - CENTER), int(uhi / RAD_PER_TICK))
            direction = 1 if opens_up else -1
            rmin, rmax = (CENTER, CENTER + span) if opens_up else (CENTER - span, CENTER)
            out[name] = dict(id=sid, center_tick=CENTER, direction=direction, homing_offset=off,
                             range_min=rmin, range_max=rmax)
            continue
        if not lo < CENTER < hi:
            raise ValueError(f"{name}: the zero pose is outside the recorded range; redo step 1")
        rmin = max(lo, CENTER + math.ceil(ulo / RAD_PER_TICK)) + MARGIN_TICKS
        rmax = min(hi, CENTER + math.floor(uhi / RAD_PER_TICK)) - MARGIN_TICKS
        out[name] = dict(id=sid, center_tick=CENTER, direction=1, homing_offset=off, range_min=rmin, range_max=rmax)
    return out


def yaml_text(driver: dict, eeprom: bool) -> str:
    lines = ["# Written by elrobot_calibrate. direction: flip to -1 if RViz moves the other way.", "joints:"]
    for name, d in driver.items():
        lines += [f"  {name}:", f"    id: {d['id']}", f"    center_tick: {d['center_tick']}", f"    direction: {d['direction']}"]
        if eeprom:
            lines += [f"    homing_offset: {d['homing_offset']}", f"    range_min: {d['range_min']}", f"    range_max: {d['range_max']}",
                      "    p_coefficient: 16", "    i_coefficient: 0", "    d_coefficient: 32"]
            if name == "gripper":
                lines += ["    max_torque_limit: 500", "    protection_current: 250", "    overload_torque: 25"]
    return "\n".join(lines) + "\n"


def _write(path: Path, text: str):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent)
    with os.fdopen(fd, "w") as f:
        f.write(text)
    os.replace(tmp, path)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--out", type=Path, default=Path("config/elrobot"))
    a = ap.parse_args()
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    motors = {n: Motor(i, "sts3215", MotorNormMode.DEGREES) for n, i in JOINTS.items()}
    motors[GRIPPER[0]] = Motor(GRIPPER[1], "sts3215", MotorNormMode.RANGE_0_100)
    bus = FeetechMotorsBus(port=a.port, motors=motors)
    bus.connect()
    try:
        bus.disable_torque()
        for n in motors:
            bus.write("Operating_Mode", n, 0)  # position mode
        input("1/2  Put the arm in the ZERO pose (straight out, level, jaws closed), then press Enter: ")
        homing = bus.set_half_turn_homings()
        print("2/2  Move every joint end stop to end stop, open and close the jaws. Press Enter when done.")
        mins, maxes = bus.record_ranges_of_motion()
    finally:
        bus.disconnect(disable_torque=True) if bus.is_connected else None
    driver = to_driver(homing, mins, maxes)
    _write(a.out / "elrobot.control.yaml", yaml_text(driver, eeprom=True))
    _write(a.out / "elrobot.state.yaml", yaml_text(driver, eeprom=False))
    for n, d in driver.items():
        lo = (d["range_min"] - CENTER) * RAD_PER_TICK * d["direction"]
        hi = (d["range_max"] - CENTER) * RAD_PER_TICK * d["direction"]
        print(f"  {n:8s} id {d['id']}  {math.degrees(min(lo, hi)):7.1f} .. {math.degrees(max(lo, hi)):6.1f} deg")
    print(f"wrote {a.out}/elrobot.control.yaml and elrobot.state.yaml. Next: pixi run elrobot-real-rviz")
    return 0


if __name__ == "__main__":
    sys.exit(main())
