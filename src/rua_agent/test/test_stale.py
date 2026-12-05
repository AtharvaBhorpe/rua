"""No motion on old servo readings: the station bridge reports how fresh they are, the harness refuses when they are not."""
import json
import time
from types import SimpleNamespace

import pytest

from rua_agent.harness import Harness
from rua_agent.ros_client import MoveItClient
from rua_agent.rpc import HarnessError


def status(**fresh):
    return SimpleNamespace(data=json.dumps({"arms": {a: {"fresh": f, "age_s": 0.0} for a, f in fresh.items()}}))


def test_motion_is_refused_when_servo_readings_are_old():
    h = SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: 2.4))
    with pytest.raises(HarnessError, match=r"servo readings are 2\.4 s old"):
        Harness._fresh(h)


def test_no_bridge_means_no_refusal():                # mock hardware and the practice world have none
    Harness._fresh(SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: None)))


def test_fresh_readings_pass():
    Harness._fresh(SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: 0.2)))


def test_without_a_bridge_there_is_no_age():
    assert MoveItClient.readings_age(SimpleNamespace(_fresh_at=None)) is None


def test_age_counts_from_the_last_report_that_every_arm_was_fresh():
    c = SimpleNamespace(_fresh_at=None)
    MoveItClient._on_bridge(c, status(so101=True, orange=True))
    assert MoveItClient.readings_age(c) < 0.1
    c._fresh_at -= 5.0                                  # five seconds pass, and one arm goes stale
    MoveItClient._on_bridge(c, status(so101=True, orange=False))
    assert MoveItClient.readings_age(c) == pytest.approx(5.0, abs=0.1)


def test_a_bridge_that_was_never_fresh_is_old():
    c = SimpleNamespace(_fresh_at=None)
    MoveItClient._on_bridge(c, status(so101=False))
    assert MoveItClient.readings_age(c) > 1.0


def test_execute_and_gripper_ask_before_anything_else():
    h = SimpleNamespace(ros=SimpleNamespace(readings_age=lambda: 2.4))
    h._fresh = lambda: Harness._fresh(h)
    for motion in (lambda: Harness.execute(h, "p1"), lambda: Harness.gripper(h, "open")):
        with pytest.raises(HarnessError, match="servo readings"):
            motion()
