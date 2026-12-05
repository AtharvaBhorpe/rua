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


# ---------------------------------------------------------------- the cell: three arms in one model (src/rua_cell)
CELL = ROOT / "src/rua_cell"
ARMS = {"orange": "orange_", "black": "black_", "so101": "so101_"}
SINGLE = {"orange": ROOT / "src/elrobot/elrobot_moveit_config/config/elrobot.srdf", "black": ROOT / "src/elrobot/elrobot_moveit_config/config/elrobot.srdf",
          "so101": ROOT / "src/so_arm101_pgripper/src/so_arm101_pgripper_moveit_config/config/so_arm101_pgripper.srdf"}


@pytest.fixture(scope="module")
def cell_urdf():
    return xacro(CELL / "urdf/cell.urdf.xacro", f"bases_file:={ROOT / 'config/cell/bases_mock.yaml'}",
                 f"so101_joint_limits_file:={ROOT / 'config/so101/so101.joint_limits.yaml'}")


@pytest.fixture(scope="module")
def cell_srdf():
    return ET.parse(CELL / "config/cell.srdf").getroot()


def movable(urdf):
    return {j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed" and j.find("mimic") is None}


def group_joints(srdf, urdf, name):
    """The movable joints of an SRDF group: its chains, its joints and its sub-groups."""
    g = next(g for g in srdf.findall("group") if g.get("name") == name)
    parent = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    out = {j.get("name") for j in g.findall("joint")}
    for c in g.findall("chain"):
        link = c.get("tip_link")
        while link != c.get("base_link"):
            j = parent[link]
            out.add(j.get("name"))
            link = j.find("parent").get("link")
    for sub in g.findall("group"):
        out |= group_joints(srdf, urdf, sub.get("name"))
    return out & movable(urdf)


def test_cell_srdf_groups(cell_srdf, cell_urdf):
    groups = {g.get("name") for g in cell_srdf.findall("group")}
    assert groups == {"orange", "black", "so101", "orange_gripper", "black_gripper", "so101_gripper",
                      "orange_so101", "so101_black", "orange_black", "cell"}
    assert len(group_joints(cell_srdf, cell_urdf, "orange")) == 7
    assert len(group_joints(cell_srdf, cell_urdf, "so101")) == 5
    assert len(group_joints(cell_srdf, cell_urdf, "orange_so101")) == 12
    assert len(group_joints(cell_srdf, cell_urdf, "cell")) == 7 + 7 + 5
    for name in ARMS:   # the tool frame each group ends on exists
        assert cell_urdf.find(f"link[@name='{ARMS[name]}gripper_frame_link']") is not None


def test_cell_srdf_checks_between_arms(cell_srdf):
    arm_of = lambda link: next(a for a, p in ARMS.items() if link.startswith(p))
    pairs = {a: set() for a in ARMS}
    for d in cell_srdf.findall("disable_collisions"):
        a, b = arm_of(d.get("link1")), arm_of(d.get("link2"))
        assert a == b, f"{d.get('link1')} and {d.get('link2')} are on different arms: that pair must stay checked"
        pairs[a].add(frozenset((d.get("link1"), d.get("link2"))))
    for a, p in ARMS.items():
        single = {frozenset((p + d.get("link1"), p + d.get("link2"))) for d in ET.parse(SINGLE[a]).getroot().findall("disable_collisions")}
        extra = {frozenset(("so101_lower_arm_link", "so101_shoulder_link"))} if a == "so101" else set()   # folded at rest they touch
        assert pairs[a] == single | extra


def test_cell_controllers_cover_every_joint(cell_urdf):
    import yaml
    c = yaml.safe_load((CELL / "config/ros2_controllers.yaml").read_text())
    names = [f"{a}_{k}_controller" for a in ARMS for k in ("arm", "gripper")]
    assert set(c["controller_manager"]["ros__parameters"]) >= set(names)
    joints = [j for n in names for j in c[n]["ros__parameters"]["joints"]]
    assert sorted(joints) == sorted(movable(cell_urdf))
    for n in names:
        p = c[n]["ros__parameters"]
        assert p["set_last_command_interface_value_as_state_on_activation"] is False
        for j in p["joints"]:
            if "_arm_" in n:     # a stalled arm joint aborts the motion; the end of a move is never failed for a few mrad of sag
                assert p["constraints"][j] == {"trajectory": 0.3}
            else:                # the jaws stop on the object: neither path nor goal fails for that
                assert p["constraints"][j] == {"goal": 0.0} and p["constraints"]["goal_time"] == 0.0
