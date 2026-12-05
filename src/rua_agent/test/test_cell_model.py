"""The cell's robot model: the ElRobot macro with a prefix, the combined URDF, SRDF and controllers."""
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).parents[3]
DATA = Path(__file__).parent / "data"
ELROBOT = ROOT / "src/elrobot/elrobot_description/urdf/elrobot.urdf.xacro"


def xacro(path, *args):
    return ET.fromstring(subprocess.run(["xacro", str(path), *args], check=True, capture_output=True, text=True).stdout)


def names(robot):
    return {e.tag + ":" + e.get("name") for e in robot if e.tag in ("link", "joint")}


def origins(robot):
    return {j.get("name"): (j.find("origin").attrib if j.find("origin") is not None else None) for j in robot.iter("joint") if j.get("type")}


def test_elrobot_single_arm_model_unchanged():
    before = ET.parse(DATA / "elrobot_urdf_before.xml").getroot()
    now = xacro(ELROBOT)
    assert names(now) == names(before)
    assert origins(now) == origins(before)


def test_elrobot_macro_prefixes_every_name(tmp_path):
    two = tmp_path / "two.urdf.xacro"
    two.write_text("""<?xml version="1.0"?>
<robot name="two" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:include filename="$(find elrobot_description)/urdf/elrobot_arm.xacro"/>
  <link name="world"/>
  <xacro:elrobot_arm prefix="a_"/>
  <xacro:elrobot_arm prefix="b_"/>
  <joint name="a_w" type="fixed"><parent link="world"/><child link="a_base_link"/></joint>
  <joint name="b_w" type="fixed"><parent link="world"/><child link="b_base_link"/></joint>
</robot>""")
    robot = xacro(two)
    one = names(xacro(ELROBOT)) - {"link:world", "joint:world_to_base"}
    a = {n for n in names(robot) if n.split(":", 1)[1].startswith("a_")} - {"joint:a_w"}
    b = {n for n in names(robot) if n.split(":", 1)[1].startswith("b_")} - {"joint:b_w"}
    assert len(a) == len(b) == len(one)
    assert {n.replace("a_", "", 1) for n in a} == one
    for j in robot.iter("joint"):   # every parent, child and mimic refers to a link or joint of its own arm
        for ref in [j.find("parent"), j.find("child")]:
            if ref is not None and ref.get("link") != "world":
                assert ref.get("link")[:2] == j.get("name")[:2], (j.get("name"), ref.get("link"))
        m = j.find("mimic")
        if m is not None:
            assert m.get("joint")[:2] == j.get("name")[:2]
