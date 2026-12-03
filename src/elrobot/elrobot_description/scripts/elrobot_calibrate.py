#!/usr/bin/env python3
"""Calibrate the ElRobot's 8 ST3215 servos straight on the Feetech bus (no NormaCore Station)
and write the files the ros2_control driver reads.

  pixi run elrobot-calibrate --port /dev/ttyACM0

Steps (torque stays OFF the whole time; support the arm):
  0. Every servo's EEPROM is saved to config/elrobot/eeprom_backup_<time>.yaml before anything is
     written. `--restore <that file>` writes it back.
  1. Put every joint roughly in the middle of its travel (by eye is enough) and half-close the jaws.
     Press Enter. This only keeps the encoder from wrapping during step 2.
  2. Move every joint except 5 and 7 slowly through its whole range, end stop to end stop, and open
     and close the jaws fully. Press Enter. The ranges are recorded. Then turn joints 5 and 7 (~340 deg
     each, so a sweep would wrap the encoder) to one stop and the other, pressing Enter at each.
  3. Close the jaws fully. Press Enter.
  Each joint's zero is then set from the MIDPOINT of its two end stops (repeatable, unlike a pose
  set by eye): the midpoint reads tick 2048, and the URDF's limits say which angle that is. The
  homing offsets and angle limits are written to the servos, and config/elrobot/elrobot.control.yaml
  (driver, with torque) and elrobot.state.yaml (read-only) are written.

Then check it before any motion: `pixi run elrobot-real-rviz` (torque off) and move each joint by
hand; RViz must follow in the same direction and stop where the arm stops. If a joint goes the
wrong way, use the values in the comment under it in both yaml files.

Note: this rewrites the servos' EEPROM homing offsets and angle limits. A calibration made with
the NormaCore Station is replaced (the backup of step 0 has it).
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
RAD_PER_TICK = 2 * math.pi / 4096
# URDF limits (rad) from elrobot_follower.urdf; the servo's angle limits are never set wider.
URDF_LIMITS = {
    "joint_1": (-1.5509, 1.5509), "joint_2": (-1.6122, 1.6122), "joint_3": (-1.7610, 1.7610),
    "joint_4": (-1.7533, 1.7533), "joint_5": (-2.62, 3.252), "joint_6": (-1.3775, 1.7641),
    "joint_7": (-3.2014, 2.7336), "gripper": (0.0, 2.2028),
}
MARGIN_TICKS = 8
ROLL = ("joint_5", "joint_7")  # ~340 deg of travel: their two stops are read one at a time
GRAVITY = ("joint_2", "joint_3", "joint_4")  # lift the arm: 70 % torque (they came capped at 50 %; at 100 % a lift lost the bus, likely supply sag), P 32 and I 4 hold it on target


def roll_range(a: int, b: int) -> tuple[int, int]:
    """Two stop readings (ticks, either order) -> unwrapped (min, max) of the long arc between them,
    which is the travel: the short arc is the gap between the stops."""
    d = (b - a) % 4096
    lo, span = (a, d) if d >= 2048 else (b, 4096 - d)
    return lo, lo + span


def to_driver(homing: dict[str, int], mins: dict[str, int], maxes: dict[str, int], grip_closed: int) -> dict:
    """Recorded end stops (ticks, with LeRobot's half-turn homing in place) -> driver entries.

    Arm joints: the midpoint of the stops is moved to tick 2048, which is the angle halfway between
    the URDF limits; `center_tick` is where 0 rad then falls. The angle limits are the measured stops,
    clipped to the URDF limits. Gripper: the closed end is 0 rad and the joint grows as the jaws
    open, whichever way the servo turns."""
    out = {}
    for name, sid in list(JOINTS.items()) + [GRIPPER]:
        if maxes[name] - mins[name] < 100:
            raise ValueError(f"{name}: no range recorded (move it end to end)")
        shift = (mins[name] + maxes[name]) // 2 - CENTER
        off = (homing[name] + shift + 2048) % 4096 - 2048  # Present_Position = Actual_Position - Homing_Offset; whole turns are the same angle
        lo, hi = mins[name] - shift, maxes[name] - shift
        ulo, uhi = URDF_LIMITS[name]
        if name == "gripper":
            opens_up = abs(grip_closed - shift - lo) < abs(grip_closed - shift - hi)
            span = min(hi - lo, int(uhi / RAD_PER_TICK))
            out[name] = dict(id=sid, center_tick=lo if opens_up else hi, direction=1 if opens_up else -1, homing_offset=off,
                             range_min=lo if opens_up else hi - span, range_max=lo + span if opens_up else hi)
            continue
        center = CENTER - round((ulo + uhi) / 2 / RAD_PER_TICK)
        out[name] = dict(id=sid, center_tick=center, direction=1, homing_offset=off,
                         range_min=max(lo, center + math.ceil(ulo / RAD_PER_TICK)) + MARGIN_TICKS,
                         range_max=min(hi, center + math.floor(uhi / RAD_PER_TICK)) - MARGIN_TICKS,
                         span_deg=round((hi - lo) * 360 / 4096, 1), urdf_span_deg=round(math.degrees(uhi - ulo), 1))
    return out


def yaml_text(driver: dict, eeprom: bool) -> str:
    lines = ["# Written by elrobot_calibrate.", "joints:"]
    for name, d in driver.items():
        lines += [f"  {name}:", f"    id: {d['id']}", f"    center_tick: {d['center_tick']}", f"    direction: {d['direction']}"]
        if eeprom:
            lines += [f"    homing_offset: {d['homing_offset']}", f"    range_min: {d['range_min']}", f"    range_max: {d['range_max']}",
                      f"    p_coefficient: {32 if name in GRAVITY else 16}", f"    i_coefficient: {4 if name in GRAVITY else 0}", "    d_coefficient: 32"]
            if name in GRAVITY:
                # overload 60 %: at the shipped 25 % a lift of the outstretched arm (about 33 %) put the shoulder into
                # protection (20 % torque) after 2 s and it stalled; under the 70 % cap, so a real jam still trips it
                lines += ["    max_torque_limit: 700", "    overload_torque: 60"]
            if name == "gripper":
                lines += ["    max_torque_limit: 500", "    protection_current: 250", "    overload_torque: 25"]
        if name != "gripper":  # the same stops seen with the servo turning the other way
            lines += [f"    # if RViz moves the other way: direction: -1, center_tick: {4096 - d['center_tick']}"
                      + (f", range_min: {4096 - d['range_max']}, range_max: {4096 - d['range_min']}" if eeprom else "")]
    return "\n".join(lines) + "\n"


def eeprom(bus) -> dict:
    """Every EEPROM register (addresses below 40, where the RAM area starts) of every servo."""
    table = bus.model_ctrl_table["sts3215"]
    return {n: {reg: int(bus.read(reg, n, normalize=False)) for reg, (addr, _) in table.items() if addr < 40} for n in bus.motors}


READ_ONLY = ("Firmware_Major_Version", "Firmware_Minor_Version", "Model_Number")


def restore(bus, saved: dict):
    for n, regs in saved.items():
        for reg, v in regs.items():
            if reg not in READ_ONLY and reg not in ("ID", "Baud_Rate"):  # never change how the servo is reached
                bus.write(reg, n, v, normalize=False)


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
    ap.add_argument("--restore", type=Path, help="write an eeprom_backup_*.yaml back to the servos and stop")
    a = ap.parse_args()
    import time

    import yaml
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    motors = {n: Motor(i, "sts3215", MotorNormMode.DEGREES) for n, i in JOINTS.items()}
    motors[GRIPPER[0]] = Motor(GRIPPER[1], "sts3215", MotorNormMode.RANGE_0_100)
    bus = FeetechMotorsBus(port=a.port, motors=motors)
    bus.connect()
    try:
        bus.disable_torque()  # also unlocks the EEPROM
        if a.restore:
            restore(bus, yaml.safe_load(a.restore.read_text()))
            print(f"restored {a.restore}")
            return 0
        backup = a.out / f"eeprom_backup_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
        _write(backup, yaml.safe_dump(eeprom(bus)))
        print(f"0/3  saved every servo's EEPROM to {backup}")
        for n in motors:
            bus.write("Operating_Mode", n, 0)  # position mode
        input("1/3  Put every joint roughly mid-travel, jaws half closed, then press Enter: ")
        homing = bus.set_half_turn_homings()
        print("2/3  Move every joint except 5 and 7 end stop to end stop, open and close the jaws. Press Enter when done.")
        mins, maxes = bus.record_ranges_of_motion([n for n in motors if n not in ROLL])
        for n in ROLL:
            stops = []
            for side in ("one", "the other"):
                input(f"     Turn {n} to {side} stop, then press Enter: ")
                stops.append(int(bus.read("Present_Position", n, normalize=False)))
            mins[n], maxes[n] = roll_range(*stops)
        input("3/3  Close the jaws fully, then press Enter: ")
        driver = to_driver(homing, mins, maxes, int(bus.read("Present_Position", GRIPPER[0], normalize=False)))
        for n, d in driver.items():
            bus.write("Homing_Offset", n, d["homing_offset"], normalize=False)
            bus.write("Min_Position_Limit", n, d["range_min"], normalize=False)
            bus.write("Max_Position_Limit", n, d["range_max"], normalize=False)
    finally:
        bus.disconnect(disable_torque=True) if bus.is_connected else None
    _write(a.out / "elrobot.control.yaml", yaml_text(driver, eeprom=True))
    _write(a.out / "elrobot.state.yaml", yaml_text(driver, eeprom=False))
    for n, d in driver.items():
        lo = (d["range_min"] - CENTER) * RAD_PER_TICK * d["direction"]
        hi = (d["range_max"] - CENTER) * RAD_PER_TICK * d["direction"]
        odd = "span_deg" in d and abs(d["span_deg"] - d["urdf_span_deg"]) > 15
        print(f"  {n:8s} id {d['id']}  {math.degrees(min(lo, hi)):7.1f} .. {math.degrees(max(lo, hi)):6.1f} deg"
              + (f"   stops are {d['span_deg']} deg apart, the URDF says {d['urdf_span_deg']}: was a stop missed?" if odd else ""))
    print(f"wrote {a.out}/elrobot.control.yaml and elrobot.state.yaml. Next: pixi run elrobot-real-rviz")
    return 0


if __name__ == "__main__":
    sys.exit(main())
