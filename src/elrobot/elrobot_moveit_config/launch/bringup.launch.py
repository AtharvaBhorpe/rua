"""ElRobot with ros2_control + MoveIt 2.

  ros2 launch elrobot_moveit_config bringup.launch.py                       # mock hardware, no arm
  ros2 launch elrobot_moveit_config bringup.launch.py hardware:=real \\
      usb_port:=/dev/ttyACM0 joint_config_file:=$PWD/config/elrobot/elrobot.control.yaml \\
      confirm_hardware:=MOVE_REAL_ARM                                       # the real arm: torque ON
  ros2 launch elrobot_moveit_config bringup.launch.py hardware:=real read_only:=true rviz:=true \
      joint_config_file:=$PWD/config/elrobot/elrobot.state.yaml                # check calibration, torque OFF
  ... rviz:=true            open RViz
  ... octomap:=oak|d435     put that depth camera's point cloud into the planning scene
                            (start it with: ros2 launch rua_agent camera.launch.py camera:=oak)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    hw = arg("hardware")
    read_only = arg("read_only") == "true"
    if hw == "real":
        if not read_only and arg("confirm_hardware") != "MOVE_REAL_ARM":
            raise RuntimeError("The real arm needs confirm_hardware:=MOVE_REAL_ARM (it switches torque on)")
        if not os.path.isfile(arg("joint_config_file")):
            raise RuntimeError("hardware:=real needs joint_config_file:=<path to elrobot.control.yaml> (run elrobot_calibrate first)")
    desc = get_package_share_directory("elrobot_description")
    cfg = get_package_share_directory("elrobot_moveit_config")
    b = (
        MoveItConfigsBuilder("elrobot", package_name="elrobot_moveit_config")
        .robot_description(file_path=os.path.join(desc, "urdf", "elrobot.urdf.xacro"),
                           mappings={"hardware": hw, "usb_port": arg("usb_port"), "joint_config_file": arg("joint_config_file"),
                                     "read_only": "true" if read_only else "false"})
        .robot_description_semantic(file_path="config/elrobot.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml", moveit_manage_controllers=False)
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
    )
    octomap = arg("octomap") in ("oak", "d435")
    if octomap:
        b = b.sensors_3d(file_path=f"config/octomap_{arg('octomap')}.yaml")
    mc = b.to_moveit_configs()
    extra = {"octomap_frame": "world", "octomap_resolution": 0.01, "max_range": 1.2} if octomap else {}
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[mc.robot_description])
    cm = Node(package="controller_manager", executable="ros2_control_node", output="screen",
              parameters=[mc.robot_description, os.path.join(cfg, "config", "ros2_controllers.yaml")])
    rviz = Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=["-d", os.path.join(cfg, "config", "moveit.rviz")],
                parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                            mc.planning_pipelines, mc.joint_limits])
    if read_only:  # torque off: watch the real joints in RViz to check calibration
        return [rsp, cm, rviz, Node(package="controller_manager", executable="spawner",
                                    arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"])]
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[mc.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[mc.robot_description, os.path.join(cfg, "config", "ros2_controllers.yaml")]),
        *[Node(package="controller_manager", executable="spawner", arguments=[c, "--controller-manager", "/controller_manager"])
          for c in ("joint_state_broadcaster", "arm_controller", "gripper_controller")],
        Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[mc.to_dict(), extra]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(cfg, "config", "moveit.rviz")],
             parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics,
                         mc.planning_pipelines, mc.joint_limits]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hardware", default_value="mock", choices=["mock", "real"]),
        DeclareLaunchArgument("usb_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("joint_config_file", default_value=""),
        DeclareLaunchArgument("confirm_hardware", default_value=""),
        DeclareLaunchArgument("read_only", default_value="false", description="real arm with torque off, joint states only"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("octomap", default_value="false", choices=["false", "oak", "d435"]),
        OpaqueFunction(function=_setup),
    ])
