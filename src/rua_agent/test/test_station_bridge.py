"""The bridge between Station's servo registers and joint angles, against a fake Station."""
import math
from pathlib import Path

import pytest

from fake_station import FakeLink
from rua_agent import servo_map
from rua_agent.station_bridge import Arm, Bridge

SO101 = Path(__file__).parents[2] / "so_arm101_pgripper/config/hardware/so_arm101_pgripper_follower.control.yaml"
BUS = "5B91029197"
RAD = 2 * math.pi / 4096


def so101(present=None, read_only=False):
    joints = servo_map.load(SO101)
    fake = FakeLink({BUS: present or {i: 2048 for i in range(1, 7)}},
                    offsets={(BUS, j.id): j.settings["homing_offset"] for j in joints.values()})   # the servos hold this file's calibration
    return Bridge(fake, {"so101": Arm(BUS, joints, read_only)}, clock=fake.clock), fake


def test_start_writes_each_servos_settings_then_holds_where_it_is_then_torque_on():
    b, fake = so101(); b.start()
    for_servo_6 = [c[3:] for c in fake.calls if c[0] == "write" and c[2] == 6]
    assert for_servo_6 == servo_map.startup_writes(b.arms["so101"].joints["gripper"]) + [(41, servo_map.goal(2048)), (40, b"\x01")]


def test_read_only_arm_gets_no_torque_and_no_goal():
    b, fake = so101(read_only=True); b.start()
    assert fake.calls and not [c for c in fake.calls if c[0] == "write" and c[3] in (40, 41) and c[4] != b"\x00"]


def test_start_refuses_when_a_servo_is_missing():
    b, fake = so101(present={1: 2048, 2: 2048, 3: 2048})
    with pytest.raises(RuntimeError, match=r"4, 5, 6"):
        b.start()
    assert fake.calls == []


def test_state_is_angles_in_file_order():
    b, fake = so101(); fake.set_step(BUS, 1, 3072)
    names, pos, vel = b.state("so101")
    assert names[0] == "shoulder_pan" and pos[0] == pytest.approx(math.pi / 2) and pos[5] == pytest.approx(2.2028, abs=1e-4)


def test_speed_is_sign_magnitude_times_direction():
    b, fake = so101(); fake.set_speed(BUS, 1, 0x8000 | 100); fake.set_speed(BUS, 6, 100)   # the gripper's direction is -1
    vel = b.state("so101")[2]
    assert vel[0] == pytest.approx(-100 * RAD) and vel[5] == pytest.approx(-100 * RAD)


def test_command_becomes_one_sync_write_of_goals():
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0]); fake.calls.clear()   # armed: a first command where the joint is
    b.command("so101", ["shoulder_pan"], [0.1])
    assert fake.calls == [("sync", BUS, 41, {1: servo_map.goal(2048 + 65)})]      # int(0.1 * 4096 / 2 pi) = 65


def test_first_command_must_be_where_the_joint_is():
    # 5 Dec, the real SO-101: ros2_control sent 0.0 before its controllers were up, and the wrist, 0.47 rad from zero, went there
    b, fake = so101(); fake.set_step(BUS, 4, 2048 + 306); b.start(); fake.calls.clear()
    b.command("so101", ["wrist_flex"], [0.0])
    assert fake.calls == []


def test_a_joint_follows_once_a_command_has_met_it():
    b, fake = so101(); fake.set_step(BUS, 4, 2048 + 306); b.start(); fake.calls.clear()
    b.command("so101", ["wrist_flex"], [306 * RAD])     # what a controller sends when it starts: the present angle
    b.command("so101", ["wrist_flex"], [0.3])           # 0.17 rad on: a trajectory under way
    assert [list(c[3]) for c in fake.calls] == [[4], [4]]


def test_stale_readings_disarm_the_joints():
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0])
    fake.set_age(0.6); b.command("so101", ["shoulder_pan"], [0.0]); fake.set_age(0.0); fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.2])
    assert fake.calls == []


def test_a_gap_while_holding_a_load_rearms_on_the_held_goal():
    # 5 Dec: the orange's wrist roll, holding a cube, sagged 0.08 rad under its goal; after a stale gap the controller's
    # next command (the held goal) never met it, and every place stopped with CONTROL_FAILED
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0])
    fake.set_step(BUS, 1, 2048 - 52); fake.set_age(0.6); b.command("so101", ["shoulder_pan"], [0.0]); fake.set_age(0.0); fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.01])
    assert list(fake.calls[0][3]) == [1]


def test_command_far_from_present_is_not_written():      # controllers started before the first reading: 0.0 for a joint at 1 rad
    b, fake = so101(); fake.set_step(BUS, 2, 2048 + 652); b.start(); fake.calls.clear()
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


def test_fresh_readings_are_reported_fresh():
    b, fake = so101(); fake.set_age(0.1)
    assert b.status() == {"arms": {"so101": {"fresh": True, "age_s": pytest.approx(0.1), "torque": False}}}   # not started: torque is off


def test_unknown_joint_in_a_command_is_ignored():
    b, fake = so101(); b.start(); fake.calls.clear()
    b.command("so101", ["no_such_joint"], [0.1])
    assert fake.calls == []


def test_read_only_arm_takes_no_commands():
    b, fake = so101(read_only=True); b.start(); fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.1]); b.stop()
    assert fake.calls == []


def test_stop_switches_torque_off():
    b, fake = so101(); b.start(); fake.calls.clear(); b.stop()
    assert fake.calls == [("sync", BUS, 40, {i: b"\x00" for i in range(1, 7)})]


def test_start_refuses_on_stale_readings():
    b, fake = so101(); fake.set_age(0.6)
    with pytest.raises(RuntimeError, match=r"0\.6 s old"):
        b.start()
    assert fake.calls == []


def test_a_joint_that_lags_its_commands_still_gets_them():
    # 5 Dec, the real SO-101: the jaws lagged a one-second close by 0.51 rad, the command was refused as "far from the joint",
    # and so was every command after it: the gripper stopped at 70 % open and reported an object that was not there
    b, fake = so101(); b.start(); b.command("so101", ["gripper"], [2.2028]); fake.calls.clear()   # armed, jaws closed at step 2048
    for i in range(1, 9):
        b.command("so101", ["gripper"], [2.2028 - 0.1 * i])                                         # opening; the servo has not moved yet
    assert len(fake.calls) == 8


def test_a_command_that_jumps_from_the_one_before_is_not_written():
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0]); fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.3])
    assert fake.calls == []


# ---- from the review of the branch

def test_a_gap_in_the_readings_disarms_even_when_no_command_came_during_it():
    # power lost while a controller holds, the limp arm moved by hand, power back: the old pose must not be commanded
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0])
    fake.set_age(5.0); assert b.state("so101") is None          # the 50 Hz publisher asks; no command arrives
    fake.set_step(BUS, 1, 2048 + 1100); fake.set_age(0.0); fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.0])
    assert fake.calls == []


def test_a_write_that_fails_does_not_raise_and_the_joint_must_be_met_again():
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0]); fake.calls.clear()
    fake.fail = {BUS}; b.command("so101", ["shoulder_pan"], [0.1]); fake.fail = set()   # Station gone for one command
    b.command("so101", ["shoulder_pan"], [0.15])                                          # carries on from a command that was never written
    assert fake.calls == []


def test_stop_goes_on_to_the_next_arm_when_one_cannot_be_reached():
    joints = servo_map.load(SO101)
    fake = FakeLink({"A": {i: 2048 for i in range(1, 7)}, "B": {i: 2048 for i in range(1, 7)}})
    b = Bridge(fake, {"a": Arm("A", joints, False), "b": Arm("B", joints, False)}, clock=fake.clock)
    fake.fail = {"A"}; b.stop()
    assert fake.calls == [("sync", "B", 40, {i: b"\x00" for i in range(1, 7)})]


def test_start_refuses_a_joint_file_that_is_not_this_arms_calibration():
    # the goal at torque-on is read before the start-up writes; a different homing offset would shift it, and the arm would jump
    b, fake = so101(); fake.offsets[BUS, 6] = 5                  # the file says -779
    with pytest.raises(RuntimeError, match=r"servo 6.s offset register holds 0x0005, its joint file would write 0x0B0B"):
        b.start()
    assert fake.calls == []


def test_an_arm_whose_servo_has_lost_torque_takes_no_commands():
    # a servo that lost power comes back limp and without the settings written at start: the stack must be started again
    b, fake = so101(); b.start(); b.command("so101", ["shoulder_pan"], [0.0])
    fake.torque[BUS, 3] = 0; fake.calls.clear()
    b.command("so101", ["shoulder_pan"], [0.01])
    assert fake.calls == [] and b.status()["arms"]["so101"]["torque"] is False



def test_start_refuses_an_offset_register_stored_in_another_encoding():
    # 5 Dec, the black ElRobot: Station had stored -279 as 0xF917; the bridge decoded it as equal to the file's -279, wrote
    # 0x917, every reading shifted by up to 1500 steps, and the arm drove to its old numbers on the new scale
    b, fake = so101(); fake.raw_offsets[BUS, 1] = 0xF000 | (242 & 0x7FF)   # the file says +242 for servo 1
    with pytest.raises(RuntimeError, match=r"servo 1.s offset register holds 0xF0F2"):
        b.start()
    assert fake.calls == []


def test_torque_goes_on_where_the_servo_reads_after_the_start_up_writes():
    b, fake = so101(); fake.shift_on_offset[BUS, 2] = 300   # writing the offset moves servo 2's reading by 300 steps
    b.start()
    goal2 = [c[4] for c in fake.calls if c[0] == "write" and c[2] == 2 and c[3] == 41][0]
    assert goal2 == servo_map.goal(2048 + 300)


def test_start_refuses_a_joint_far_outside_its_range():
    # with torque on, a servo outside its limits drives to the nearest one: the black ElRobot's joint 2 sat 1000 steps out
    b, fake = so101(); fake.set_step(BUS, 2, 911 - 150)    # shoulder_lift's range starts at 911
    with pytest.raises(RuntimeError, match=r"shoulder_lift .*761.* range 911"):
        b.start()
    assert fake.calls == []


def test_a_joint_resting_just_below_its_range_is_allowed():   # the SO-101's shoulder rests about 50 steps under its range
    b, fake = so101(); fake.set_step(BUS, 2, 911 - 50); b.start()
    assert [c for c in fake.calls if c[3] == 40 and c[4] == b"\x01"]


def test_a_servo_not_read_for_a_while_makes_the_arm_stale():
    """5 Dec, the cell: Station's messages kept coming, but some of the orange's servos had not been read for 10 s. The
    bridge passed their old positions on as fresh, and the controller saw a joint that did not move. Each servo's own read
    time counts, not the message's."""
    b, fake = so101(); b.start(); fake.calls.clear()
    fake.lags[BUS, 4] = 0.6                              # servo 4's newest reading is 0.6 s older than the rest
    assert b.state("so101") is None
    assert b.status()["arms"]["so101"] == {"fresh": False, "age_s": pytest.approx(0.6), "torque": True}
    b.command("so101", ["shoulder_pan"], [0.0])
    assert fake.calls == []
    fake.lags[BUS, 4] = 0.05                             # read again: fresh, and the joints must be met again before a command is written
    assert b.state("so101") is not None
    b.command("so101", ["shoulder_pan"], [0.1])
    assert fake.calls == []


def test_a_short_register_dump_is_a_missing_reading_not_a_crash():
    """5 Dec, 13:41: Station sent one servo's dump cut short, the bridge read past its end, died, and the stack switched
    every arm's torque off: three arms dropped, one holding a cube."""
    b, fake = so101(); b.start(); fake.calls.clear()
    full = fake._dump
    fake._dump = lambda s, i, t: full(s, i, t)[:40] if i == 3 else full(s, i, t)   # servo 3's dump ends before its position
    assert b.state("so101") is None                      # stale for that moment: nothing moves on it
    b.command("so101", ["shoulder_pan"], [0.0])
    assert fake.calls == [] and b.status()["arms"]["so101"]["fresh"] is False
    fake._dump = full                                    # the next full reading: fresh again
    assert b.state("so101") is not None


def test_an_unexpected_end_leaves_the_arms_holding():
    """The operator's choice after the drop of 5 Dec: if the bridge ends by an error, the servos keep torque and hold their
    last goal (the arms freeze); a deliberate stop, or a start that did not finish, switches torque off as before."""
    from rua_agent.station_bridge import end
    for started, deliberate, off in ((True, True, True), (False, False, True), (True, False, False)):
        b, fake = so101(); b.start(); fake.calls.clear()
        said = []
        end(b, started, deliberate, said.append)
        assert bool(fake.calls) == off, (started, deliberate)
        assert off or "holding" in said[0]


def test_a_gripper_closed_on_an_object_can_still_be_opened():
    """5 Dec, the cell: the orange's gripper, closed on a cube, was disarmed by a moment of stale readings; a closed gripper
    never meets its command (the cube stops it), so every 'open' was refused as a jump and the cube could not be let go.
    A gripper armed once takes every command after; it keeps the meeting rule at start-up only."""
    b, fake = so101(); b.start(); fake.calls.clear()
    j = b.arms["so101"].joints["gripper"]
    at = j.rad(fake.steps[BUS][6])
    b.command("so101", ["gripper"], [at])                  # met where it is: armed
    fake.set_age(0.6); assert b.state("so101") is None     # a stale moment disarms the arm
    fake.set_age(0.0); fake.calls.clear()
    b.command("so101", ["gripper", "shoulder_pan"], [at - 1.0, 0.5])
    written = {i for c in fake.calls if c[0] == "sync" for i in c[3]}
    assert 6 in written                                    # the gripper opens
    assert 1 not in written                                # an arm joint still has to be met again
    b2, fake2 = so101(); b2.start(); fake2.calls.clear()
    b2.command("so101", ["gripper"], [0.0])                # never armed: the first command must meet it
    assert not [c for c in fake2.calls if c[0] == "sync"]
