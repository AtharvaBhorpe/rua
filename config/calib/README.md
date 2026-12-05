# Calibrations of the cell's arms (5 Dec 2026)

A copy of `~/.rua/calib/` at the end of the session, for a new machine. The harness reads them from
`~/.rua/calib/<arm>/`, so restore them there:

```bash
mkdir -p ~/.rua/calib && cp -r config/calib/elrobot config/calib/elrobot_black config/calib/so101_pgripper ~/.rua/calib/
```

Per arm, in that arm's own frame: `robot.json` (joint offsets, the gripper tag's mount), `table.json` (the
centre board's pose: the cell places the arm from it), `scene_camera.json` and `overhead_camera.json` (the
fixed cameras), `wrist_camera.json`. Known state when copied: the D435's pose (`elrobot` and `elrobot_black`
`scene_camera.json`) is out of date, as the camera was moved after it; place it again with
`scripts/place_cam.py`. A copy, not the live files: after a new calibration, copy them again.
