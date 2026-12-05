"""No motion on old servo readings: the station bridge reports how fresh they are, the harness refuses when they are not."""
from types import SimpleNamespace

import pytest

from rua_agent.harness import Harness
from rua_agent.rpc import HarnessError


def test_motion_is_refused_when_servo_readings_are_old():
    h = SimpleNamespace(link=SimpleNamespace(readings_age=lambda: 2.4))
    with pytest.raises(HarnessError, match=r"servo readings are 2\.4 s old"):
        Harness._fresh(h)


def test_no_bridge_means_no_refusal():                # mock hardware and the practice world have none
    Harness._fresh(SimpleNamespace(link=SimpleNamespace(readings_age=lambda: None)))


def test_fresh_readings_pass():
    Harness._fresh(SimpleNamespace(link=SimpleNamespace(readings_age=lambda: 0.2)))


def test_execute_and_gripper_ask_before_anything_else():
    h = SimpleNamespace(link=SimpleNamespace(readings_age=lambda: 2.4))
    h._fresh = lambda: Harness._fresh(h)
    for motion in (lambda: Harness.execute(h, "p1"), lambda: Harness.gripper(h, "open")):
        with pytest.raises(HarnessError, match="servo readings"):
            motion()
