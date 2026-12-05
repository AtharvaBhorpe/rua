"""The SO-101 under MoveIt with NormaCore Station driving the servos (start Station first: pixi run station).

  ros2 launch rua_agent so101_station.launch.py joint_config_file:=... joint_limits_file:=... confirm_hardware:=MOVE_REAL_ARM
  ros2 launch rua_agent so101_station.launch.py joint_config_file:=... joint_limits_file:=... read_only:=true   # torque off: move it by hand

As so_arm101_pgripper_moveit_config's real.launch.py, but ros2_control talks to the station bridge over two JointState
topics (topic_based_ros2_control) instead of opening the serial port itself.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

MOVEIT = "so_arm101_pgripper_moveit_config"


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    read_only = arg("read_only") == "true"
    for name in ("joint_config_file", "joint_limits_file"):
        if not Path(arg(name)).is_file():
            raise RuntimeError(f"{name} '{arg(name)}' does not exist")
    if not read_only and arg("confirm_hardware") != "MOVE_REAL_ARM":
        raise RuntimeError("This switches the arm's torque on: confirm_hardware:=MOVE_REAL_ARM (or read_only:=true)")
    share = Path(get_package_share_directory("rua_agent"))
    cfg = (MoveItConfigsBuilder("so_arm101_pgripper", package_name=MOVEIT)
           .robot_description(file_path=str(share / "config" / "so101_station.urdf.xacro"), mappings={
               "joint_limits_file": arg("joint_limits_file"), "command_hardware": "false" if read_only else "true"})
           .robot_description_semantic(file_path="config/so_arm101_pgripper.srdf")
           .robot_description_kinematics(file_path="config/kinematics.yaml")
           .joint_limits(file_path="config/joint_limits.yaml")
           .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
           .trajectory_execution(file_path="config/moveit_controllers.yaml", moveit_manage_controllers=False)
           .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
           .to_moveit_configs())
    controllers = str(share / "config" / "so101_station_controllers.yaml")
    spawn = lambda name: Node(package="controller_manager", executable="spawner", arguments=[name, "--controller-manager", "/controller_manager"], output="screen")
    return [
        Node(package="rua_agent", executable="station_bridge", output="screen", parameters=[{
            "station": arg("station"), "arms": ["so101"], "so101.serial": arg("serial"),
            "so101.joint_file": arg("joint_config_file"), "so101.read_only": read_only}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[cfg.robot_description], output="screen"),
        Node(package="controller_manager", executable="ros2_control_node", parameters=[cfg.robot_description, controllers], output="screen"),
        spawn("joint_state_broadcaster"),
        *([] if read_only else [spawn("arm_controller"), spawn("gripper_controller")]),
        Node(package="moveit_ros_move_group", executable="move_group", parameters=[cfg.to_dict()], output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(Path(get_package_share_directory(MOVEIT)) / "config" / "moveit.rviz")],
             parameters=[cfg.robot_description, cfg.robot_description_semantic, cfg.robot_description_kinematics, cfg.planning_pipelines, cfg.joint_limits],
             condition=IfCondition(LaunchConfiguration("use_rviz")), output="log"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial", default_value="5B91029197", description="the SO-101's servo bus, as Station names it"),
        DeclareLaunchArgument("station", default_value="127.0.0.1:8888"),
        DeclareLaunchArgument("joint_config_file", default_value=""),
        DeclareLaunchArgument("joint_limits_file", default_value=""),
        DeclareLaunchArgument("read_only", default_value="false"),
        DeclareLaunchArgument("confirm_hardware", default_value=""),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
