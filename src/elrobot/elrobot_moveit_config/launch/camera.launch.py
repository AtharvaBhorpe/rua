"""The ElRobot's own cameras (usb_cam), each with its own lens calibration in config/elrobot/:

  ros2 launch elrobot_moveit_config camera.launch.py camera:=scene calibration_file:=$PWD/config/elrobot/scene_camera_calibration.yaml
  ros2 launch elrobot_moveit_config camera.launch.py camera:=wrist calibration_file:=$PWD/config/elrobot/wrist_camera_calibration.yaml

Topics: /elrobot/<camera>_camera/image_raw and camera_info. A missing calibration file is fine for
calibrating the lens (pixi run elrobot-wrist-intrinsics): its COMMIT writes the file. Nothing here
reads the SO-101 workspace.
"""
import subprocess
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERAS = {  # the tripod webcam (UGREEN) and the camera on the gripper (FHD C3)
    "scene": dict(device="usb-UGREEN_Camera_UGREEN_Camera_SN0001-video-index0", image_width=1920, image_height=1080, framerate=15.0,
                  frame_id="scene_camera_optical_frame"),
    "wrist": dict(device="usb-FHD_C3_Camera_FHD_C3_Camera_2025090142113-video-index0", image_width=1280, image_height=720, framerate=30.0,
                  frame_id="camera_optical_frame"),
}


def _setup(context):
    cam = LaunchConfiguration("camera").perform(context)
    c = dict(CAMERAS[cam])
    device = str(Path(LaunchConfiguration("video_device").perform(context) or f"/dev/v4l/by-id/{c.pop('device')}").resolve(strict=True))
    c.pop("device", None)
    subprocess.run(["v4l2-ctl", f"--device={device}", "--set-ctrl=exposure_dynamic_framerate=0"], check=True, timeout=10)  # a steady frame rate
    return [Node(package="usb_cam", executable="usb_cam_node_exe", name="usb_cam", namespace=f"elrobot/{cam}_camera", output="screen",
                 parameters=[{**c, "video_device": device, "pixel_format": "mjpeg2rgb", "io_method": "mmap", "camera_name": f"elrobot_{cam}_camera",
                              "camera_info_url": Path(LaunchConfiguration("calibration_file").perform(context)).resolve().as_uri()}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera", choices=["scene", "wrist"]),
        DeclareLaunchArgument("calibration_file", description="this camera's lens calibration (config/elrobot/<camera>_camera_calibration.yaml)"),
        DeclareLaunchArgument("video_device", default_value="", description="default: the camera's /dev/v4l/by-id path"),
        OpaqueFunction(function=_setup),
    ])
