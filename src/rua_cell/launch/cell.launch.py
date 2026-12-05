"""The cell: three arms as one robot under one MoveIt, each on mock hardware or on NormaCore Station.

  ros2 launch rua_cell cell.launch.py cell_file:=$PWD/config/cell/cell.yaml bases_file:=$PWD/config/cell/bases_mock.yaml \\
      so101_joint_limits_file:=$PWD/config/so101/so101.joint_limits.yaml                       # all mock: no arm moves
  ... orange_hardware:=station black_hardware:=station so101_hardware:=station \\
      confirm_hardware:=MOVE_REAL_ARM                                                          # the real arms: torque ON
  ... <arm>_hardware:=station read_only:=true                                                  # torque off: move them by hand

An arm left on mock is not driven: its model stays at rest in the scene, as an obstacle for the others.
Start Station first (pixi run station). Base poses are part of the model: after scripts/cell_bases.py, start this again.
"""
import os
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

ARMS = ("orange", "black", "so101")


def check_bases(bases_file, arms):
    """Every arm needs its base pose: one without would sit at the origin, inside the board and the others."""
    if not os.path.isfile(bases_file):
        raise RuntimeError(f"bases_file '{bases_file}' does not exist: python scripts/cell_bases.py writes it from the arms' calibrations")
    bases = yaml.safe_load(Path(bases_file).read_text()) or {}
    missing = [a for a in arms if not {"xyz", "rpy"} <= set(bases.get(a) or {})]
    if missing:
        raise RuntimeError(f"{bases_file} has no base pose for: {', '.join(missing)}. Calibrate that arm, then python scripts/cell_bases.py")


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    hw = {a: arg(f"{a}_hardware") for a in ARMS}
    real = [a for a in ARMS if hw[a] == "station"]
    read_only = arg("read_only") == "true"
    check_bases(arg("bases_file"), ARMS)
    if real and not read_only and arg("confirm_hardware") != "MOVE_REAL_ARM":
        raise RuntimeError("Real arms need confirm_hardware:=MOVE_REAL_ARM (it switches torque on), or read_only:=true")
    cell = yaml.safe_load(Path(arg("cell_file")).read_text())
    root = Path(arg("cell_file")).resolve().parents[2]   # joint files in cell.yaml are relative to the repository
    mc = (
        MoveItConfigsBuilder("cell", package_name="rua_cell")
        .robot_description(file_path="urdf/cell.urdf.xacro", mappings={
            **{f"{a}_hardware": hw[a] for a in ARMS}, "bases_file": arg("bases_file"),
            "so101_joint_limits_file": arg("so101_joint_limits_file"), "read_only": "true" if read_only else "false"})
        .robot_description_semantic(file_path="config/cell.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml", moveit_manage_controllers=False)
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    share = Path(mc.package_path)
    out = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[mc.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[mc.robot_description, str(share / "config" / "ros2_controllers.yaml")]),
    ]
    spawn = lambda c: Node(package="controller_manager", executable="spawner", arguments=[c, "--controller-manager", "/controller_manager"])  # noqa: E731
    spawners = [spawn("joint_state_broadcaster")]
    if not read_only:
        spawners += [spawn(f"{a}_{k}_controller") for a in ARMS for k in ("arm", "gripper")]
    if real:
        params = {"station": arg("station"), "arms": real}
        for a in real:
            params.update({f"{a}.serial": str(cell["arms"][a]["serial"]), f"{a}.joint_file": str(root / cell["arms"][a]["joint_file"]),
                           f"{a}.prefix": cell["arms"][a]["prefix"], f"{a}.read_only": read_only,
                           f"{a}.states_topic": f"/{a}/joint_states_hw", f"{a}.commands_topic": f"/{a}/joint_commands_hw"})
        out.append(Node(package="rua_agent", executable="station_bridge", output="screen", on_exit=Shutdown(reason="the station bridge stopped"), parameters=[params]))
        # a controller takes the joints' angles as it finds them when it starts, and the topic-based hardware reports 0.0 until
        # the bridge's first message: the controllers start after the first reading of every real arm (one after the other)
        nxt = spawners
        for a in reversed(real):
            first = ExecuteProcess(cmd=["ros2", "topic", "echo", "--once", f"/{a}/joint_states_hw", "sensor_msgs/msg/JointState"], output="log")
            nxt = [first, RegisterEventHandler(OnProcessExit(target_action=first, on_exit=nxt))]
        spawners = nxt
    out += spawners
    if not read_only:   # torque off is for moving the arms by hand and watching the readings: no planner
        out.append(Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[mc.to_dict(), {
            # the real arms settle slowly at the end of a move (5 Dec): give MoveIt twice the planned time before it gives up
            "trajectory_execution.allowed_execution_duration_scaling": 2.0, "trajectory_execution.allowed_goal_duration_margin": 2.0}]))
    out.append(Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
                    parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics, mc.planning_pipelines, mc.joint_limits]))
    return out


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(f"{a}_hardware", default_value="mock", choices=["mock", "station"]) for a in ARMS],
        DeclareLaunchArgument("cell_file", description="config/cell/cell.yaml: each arm's Station serial and joint file"),
        DeclareLaunchArgument("bases_file", description="each arm's base pose in the cell frame (scripts/cell_bases.py)"),
        DeclareLaunchArgument("so101_joint_limits_file"),
        DeclareLaunchArgument("station", default_value="127.0.0.1:8888"),
        DeclareLaunchArgument("confirm_hardware", default_value=""),
        DeclareLaunchArgument("read_only", default_value="false", description="real arms with torque off, joint states only"),
        DeclareLaunchArgument("rviz", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
