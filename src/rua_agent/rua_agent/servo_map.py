"""One arm's servos: what a step means as an angle, and what the driver writes to a servo when it starts.

The C++ driver (so_arm101_pgripper_hardware.cpp, tick_conversion.hpp) is the specification: the Station bridge
must treat a joint file (`*.control.yaml`) exactly as that driver does.
"""

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

TORQUE, GOAL, LOCK, POSITION, SPEED = 40, 41, 55, 56, 58   # registers of an STS servo
STEPS = 4096                                              # per turn
_BYTE = {"p_coefficient": 21, "d_coefficient": 22, "i_coefficient": 23, "overload_torque": 36, "return_delay_time": 7, "acceleration": 41}
_WORD = [("range_min", 9), ("range_max", 11), ("max_torque_limit", 16), ("max_torque_limit", 48),   # 48: the live limit, copied from 16 only at power-on
         ("protection_current", 28)]


def _le(v):
    return int(v).to_bytes(2, "little")


@dataclass(frozen=True)
class Joint:
    id: int
    center_tick: int = 2048
    direction: int = 1
    settings: dict = field(default_factory=dict)   # every other key of the joint file

    def __post_init__(self):
        if self.direction not in (-1, 1) or not 0 <= self.center_tick < STEPS:
            raise ValueError(f"servo {self.id}: center_tick must be 0..4095 and direction -1 or 1")

    def rad(self, tick):
        return self.direction * (tick - self.center_tick) * 2 * math.pi / STEPS

    def tick(self, rad):
        return self.center_tick + self.direction * int(rad * STEPS / (2 * math.pi))   # int(): toward zero, as the driver


def load(path, prefix=""):
    """The joints of a joint file, in its order, keyed by prefix + name."""
    return {prefix + name: Joint(c["id"], c.get("center_tick", 2048), c.get("direction", 1),
                                 {k: v for k, v in c.items() if k not in ("id", "center_tick", "direction")})
            for name, c in yaml.safe_load(Path(path).read_text())["joints"].items()}


def startup_writes(j):
    """(register, value) in the driver's order. Torque is left off; the lock keeps what follows in RAM."""
    s = j.settings
    out = [(TORQUE, b"\x00"), (LOCK, b"\x01")]
    out += [(reg, bytes([s[k]])) for k, reg in _BYTE.items() if k in s]
    out += [(reg, _le(s[k])) for k, reg in _WORD if k in s]
    if "homing_offset" in s:
        h = s["homing_offset"]
        out.append((31, _le(abs(h) | (0x800 if h < 0 else 0))))   # magnitude, sign in bit 11
    return out


def goal(tick, acceleration=50, speed=2400):
    """The 7 bytes at GOAL that move a servo: acceleration, position, time (0), speed. The driver's values."""
    return bytes([acceleration]) + _le(tick) + _le(0) + _le(speed)
