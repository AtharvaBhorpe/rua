"""The SO-101 under MoveIt with NormaCore Station driving the servos (start Station first: pixi run station).

  ros2 launch rua_agent so101_station.launch.py joint_config_file:=... joint_limits_file:=... confirm_hardware:=MOVE_REAL_ARM
  ros2 launch rua_agent so101_station.launch.py joint_config_file:=... joint_limits_file:=... read_only:=true   # torque off: move it by hand

As so_arm101_pgripper_moveit_config's real.launch.py, but ros2_control talks to the station bridge over two JointState
topics (topic_based_ros2_control) instead of opening the serial port itself.
"""
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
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
    # Folded at rest, the real arm's forearm lies on its shoulder: MoveIt must not call the pose it starts from a collision.
    srdf = Path(tempfile.mkdtemp()) / "so101.srdf"
    srdf.write_text((Path(get_package_share_directory(MOVEIT)) / "config" / "so_arm101_pgripper.srdf").read_text().replace(
        "</robot>", '  <disable_collisions link1="lower_arm_link" link2="shoulder_link" reason="Rest on each other when folded"/>\n</robot>'))
    cfg = (MoveItConfigsBuilder("so_arm101_pgripper", package_name=MOVEIT)
           .robot_description(file_path=str(share / "config" / "so101_station.urdf.xacro"), mappings={
               "joint_limits_file": arg("joint_limits_file"), "command_hardware": "false" if read_only else "true"})
           .robot_description_semantic(file_path=str(srdf))
           .robot_description_kinematics(file_path="config/kinematics.yaml")
           .joint_limits(file_path="config/joint_limits.yaml")
           .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
           .trajectory_execution(file_path="config/moveit_controllers.yaml", moveit_manage_controllers=False)
           .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
           .to_moveit_configs())
    controllers = str(share / "config" / "so101_station_controllers.yaml")
    spawn = lambda name: Node(package="controller_manager", executable="spawner", arguments=[name, "--controller-manager", "/controller_manager"], output="screen")
    # A controller takes the arm's angles as it finds them when it starts, and the topic-based hardware reports 0.0 until
    # the bridge's first message: controllers started 55 ms too early held the arm's reference at zero (5 Dec).
    # (with the type given, echo waits for the topic; without it, it gives up when the topic is not there yet)
    first_reading = ExecuteProcess(cmd=["ros2", "topic", "echo", "--once", "/robot_joint_states", "sensor_msgs/msg/JointState"], output="log")
    return [
        Node(package="rua_agent", executable="station_bridge", output="screen", on_exit=Shutdown(reason="the station bridge stopped"), parameters=[{
            "station": arg("station"), "arms": ["so101"], "so101.serial": arg("serial"),
            "so101.joint_file": arg("joint_config_file"), "so101.read_only": read_only}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[cfg.robot_description], output="screen"),
        Node(package="controller_manager", executable="ros2_control_node", parameters=[cfg.robot_description, controllers], output="screen"),
        first_reading,
        RegisterEventHandler(OnProcessExit(target_action=first_reading, on_exit=[
            spawn("joint_state_broadcaster"), *([] if read_only else [spawn("arm_controller"), spawn("gripper_controller")])])),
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
