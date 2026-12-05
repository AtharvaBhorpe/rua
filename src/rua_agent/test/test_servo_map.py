"""One arm's step and angle rules. The C++ driver (so_arm101_pgripper_hardware) is the specification."""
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
