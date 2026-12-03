`pixi run elrobot-calibrate` writes `elrobot.control.yaml` and `elrobot.state.yaml` here.
They describe your servos (homing offsets, ranges, directions), so commit them for your arm.

`scene_camera_calibration.yaml` and `wrist_camera_calibration.yaml` are the lens calibrations of
the ElRobot's cameras (`pixi run elrobot-camera-scene` / `elrobot-camera-wrist`). The scene one
starts as a copy of the SO-101 workspace's UGREEN webcam calibration (same webcam); the wrist one
is written by `pixi run elrobot-wrist-intrinsics`.
