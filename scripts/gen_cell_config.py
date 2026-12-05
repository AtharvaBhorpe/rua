#!/usr/bin/env python3
"""Write the cell's MoveIt and ros2_control config (src/rua_cell/config) from the single-arm files, with each arm's prefix.

    python scripts/gen_cell_config.py

Run it again after a single-arm SRDF, controller, kinematics or limits file changes. Nothing is edited by hand
in src/rua_cell/config except pilz_cartesian_limits.yaml.
"""
import copy
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
EL = ROOT / "src/elrobot/elrobot_moveit_config/config"
SO = ROOT / "src/so_arm101_pgripper/src/so_arm101_pgripper_moveit_config/config"
OUT = ROOT / "src/rua_cell/config"
ARMS = {   # arm: (prefix, SRDF, controllers, kinematics, MoveIt joint limits)
    "orange": ("orange_", EL / "elrobot.srdf", EL / "ros2_controllers.yaml", EL / "kinematics.yaml", EL / "joint_limits.yaml"),
    "black": ("black_", EL / "elrobot.srdf", EL / "ros2_controllers.yaml", EL / "kinematics.yaml", EL / "joint_limits.yaml"),
    "so101": ("so101_", SO / "so_arm101_pgripper.srdf", ROOT / "src/rua_agent/config/so101_station_controllers.yaml", SO / "kinematics.yaml", SO / "joint_limits.yaml"),
}
PAIRS = {"orange_so101": ("orange", "so101"), "so101_black": ("so101", "black"), "orange_black": ("orange", "black"),
         "cell": ("orange", "black", "so101")}   # groups that move several arms in one plan
# pairs inside one arm that the single-arm SRDF checks but the real arm needs allowed
EXTRA = {"so101": [("lower_arm_link", "shoulder_link", "Rest on each other when folded")]}
HEADER = "# Written by scripts/gen_cell_config.py from the single-arm files. Do not edit: change those and run it again.\n"


def srdf():
    """Each arm's groups, states and disabled pairs with its prefix. No pair between two arms is disabled: all are checked."""
    out = ET.Element("robot", name="cell")
    for arm, (p, path, *_) in ARMS.items():
        group = {"arm": arm, "gripper": f"{arm}_gripper"}
        for e in ET.parse(path).getroot():
            e = copy.deepcopy(e)
            if e.tag == "group":
                e.set("name", group[e.get("name")])
                for c in e:
                    for k in ("base_link", "tip_link", "name"):
                        if c.get(k):
                            c.set(k, p + c.get(k))
            elif e.tag == "group_state":
                e.set("group", group[e.get("group")])
                for j in e:
                    j.set("name", p + j.get("name"))
            elif e.tag == "end_effector":
                e.attrib.update(name=f"{arm}_pgripper", parent_link=p + e.get("parent_link"), group=group[e.get("group")], parent_group=group[e.get("parent_group")])
            elif e.tag == "passive_joint":
                e.set("name", p + e.get("name"))
            elif e.tag == "disable_collisions":
                e.attrib.update(link1=p + e.get("link1"), link2=p + e.get("link2"))
            else:
                raise SystemExit(f"{path.name}: a <{e.tag}> element, which this script does not know how to prefix")
            out.append(e)
        for a, b, why in EXTRA.get(arm, []):
            ET.SubElement(out, "disable_collisions", link1=p + a, link2=p + b, reason=why)
    for name, arms in PAIRS.items():
        g = ET.SubElement(out, "group", name=name)
        for a in arms:
            ET.SubElement(g, "group", name=a)
    ET.indent(out)
    return "<?xml version=\"1.0\"?>\n<!-- " + HEADER[2:].strip() + " -->\n" + ET.tostring(out, encoding="unicode") + "\n"


def controllers():
    cm = {"update_rate": 50, "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"}}
    out, moveit = {"controller_manager": {"ros__parameters": cm}}, {}
    for arm, (p, _, path, *_) in ARMS.items():
        src = yaml.safe_load(path.read_text())
        for kind in ("arm", "gripper"):
            par = copy.deepcopy(src[f"{kind}_controller"]["ros__parameters"])
            joints = par["joints"]
            par["joints"] = [p + j for j in joints]
            par["constraints"] = {(p + k if k in joints else k): v for k, v in par["constraints"].items()}
            name = f"{arm}_{kind}_controller"
            cm[name] = {"type": "joint_trajectory_controller/JointTrajectoryController"}
            out[name] = {"ros__parameters": par}
            moveit[name] = {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory", "default": True, "joints": par["joints"]}
    mc = {"moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager", "moveit_manage_controllers": False,
          "moveit_simple_controller_manager": {"controller_names": list(moveit), **moveit}}
    return out, mc


def kinematics():
    return {arm: yaml.safe_load(path.read_text())["arm"] for arm, (_, _, _, path, _) in ARMS.items()}


def joint_limits():
    out = {"default_velocity_scaling_factor": 0.2, "default_acceleration_scaling_factor": 0.2, "joint_limits": {}}
    for p, *_, path in ARMS.values():
        out["joint_limits"].update({p + j: v for j, v in yaml.safe_load(path.read_text())["joint_limits"].items()})
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "cell.srdf").write_text(srdf())
    ros2, moveit = controllers()
    for name, data in (("ros2_controllers.yaml", ros2), ("moveit_controllers.yaml", moveit), ("kinematics.yaml", kinematics()), ("joint_limits.yaml", joint_limits())):
        (OUT / name).write_text(HEADER + yaml.safe_dump(data, sort_keys=False, default_flow_style=None, width=200))
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
