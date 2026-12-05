# Calibrations of the cell's arms (5 Dec 2026)

A copy of `~/.rua/calib/` at the end of the session, for a new machine. The harness reads them from
`~/.rua/calib/<arm>/`, so restore them there:

```bash
mkdir -p ~/.rua/calib && cp -r config/calib/elrobot config/calib/elrobot_black config/calib/so101_pgripper ~/.rua/calib/
```

Per arm, in that arm's own frame: `robot.json` (joint offsets, the gripper tag's mount), `table.json` (the
centre board's pose: the cell places the arm from it), `scene_camera.json` and `overhead_camera.json` (the
fixed cameras), `wrist_camera.json`. Known state when copied (5 Dec, 16:40): all three fixed cameras placed again
from the board on Ubuntu (the D435 and D435f `scene_camera.json`, the UGREEN `overhead_camera.json` with
`scripts/place_cam.py --overhead`); the joint offsets (`robot.json`) and the board poses (`table.json`) are from
before the move and not checked since. A copy, not the live files: after a new calibration, copy them again.
