"""Depth camera for the planning scene, swappable:

  ros2 launch rua_agent camera.launch.py camera:=oak     # Luxonis OAK-D Lite  -> /oak/points
  ros2 launch rua_agent camera.launch.py camera:=d435    # Intel RealSense D435 -> /camera/camera/depth/color/points

The camera is placed in the robot's world frame from config/camera_extrinsics.yaml (or extrinsics:=path).
Start the robot with octomap:=oak or octomap:=d435 so MoveIt turns the cloud into obstacles.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _setup(context):
    cam = LaunchConfiguration("camera").perform(context)
    ext_path = LaunchConfiguration("extrinsics").perform(context) or os.path.join(
        get_package_share_directory("rua_agent"), "config", "camera_extrinsics.yaml")
    e = {k: str(v) for k, v in yaml.safe_load(open(ext_path)).items()}
    if cam == "oak":
        launch = os.path.join(get_package_share_directory("depthai_ros_driver"), "launch", "rgbd_pcl.launch.py")
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(launch), launch_arguments={
            "name": "oak", "camera_model": "OAK-D-LITE", "parent_frame": "world",
            "cam_pos_x": e["x"], "cam_pos_y": e["y"], "cam_pos_z": e["z"],
            "cam_roll": e["roll"], "cam_pitch": e["pitch"], "cam_yaw": e["yaw"]}.items())]
    if cam == "d435":
        launch = os.path.join(get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py")
        return [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch), launch_arguments={
                "camera_namespace": "camera", "camera_name": "camera", "pointcloud.enable": "true",
                "align_depth.enable": "true", "tf_prefix": "d435_"}.items()),  # the arm's URDF has its own camera_link
            Node(package="tf2_ros", executable="static_transform_publisher",
                 arguments=["--x", e["x"], "--y", e["y"], "--z", e["z"], "--roll", e["roll"], "--pitch", e["pitch"],
                            "--yaw", e["yaw"], "--frame-id", "world", "--child-frame-id", "d435_camera_link"]),
        ]
    raise RuntimeError("camera must be oak or d435")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="oak", choices=["oak", "d435"]),
        DeclareLaunchArgument("extrinsics", default_value=""),
        OpaqueFunction(function=_setup),
    ])
