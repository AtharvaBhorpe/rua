# Calibrations of the cell's arms (5 Dec 2026)

A copy of `~/.rua/calib/` at the end of the session, for a new machine. The harness reads them from
`~/.rua/calib/<arm>/`, so restore them there:

```bash
mkdir -p ~/.rua/calib && cp -r config/calib/elrobot config/calib/elrobot_black config/calib/so101_pgripper ~/.rua/calib/
```

Per arm, in that arm's own frame: `robot.json` (joint offsets, the gripper tag's mount), `table.json` (the
centre board's pose: the cell places the arm from it), `scene_camera.json` and `overhead_camera.json` (the
fixed cameras), `wrist_camera.json`. Known state when copied (5 Dec, 17:30): the black and the SO-101 calibrated again
(`calibrate_scene`); the D435 placed again from the board; the orange's joint offsets from before the move, checked
at 0.9 mm (`check_calibration`). A copy, not the live files: after a new calibration, copy them again.
