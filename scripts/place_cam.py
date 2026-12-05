#!/usr/bin/env python3
"""Place a fixed camera from the centre board, straight from its ROS topics, with no harness and no motion:

    ROS_DOMAIN_ID=12 python scripts/place_cam.py /camera/camera/color elrobot elrobot_black   # the D435, for both ElRobots
    ROS_DOMAIN_ID=12 python scripts/place_cam.py /d435f/camera/color so101_pgripper          # the D435f, for the SO-101
    python scripts/place_cam.py --overhead /elrobot/scene_camera elrobot elrobot_black       # the UGREEN, for both ElRobots

Only looks with 8 or more board markers count (fewer let the tilt run away); 4 such looks are needed. Writes each
arm's ~/.rua/calib/<arm>/scene_camera.json (overhead_camera.json with --overhead) in that arm's own frame. Restart the harness server afterwards."""
import json, sys, time
from pathlib import Path
import numpy as np, rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from rua_agent.perception.markers import detect, Board
from rua_agent.perception import solve
from rua_agent.perception.camera import CameraModel
args = sys.argv[1:]
file = "scene_camera.json"
if args[0] == "--overhead":
    file, args = "overhead_camera.json", args[1:]
prefix, calibs = args[0], args[1:]
rclpy.init(); n = rclpy.create_node("place_cam"); got = {"img": []}
n.create_subscription(CameraInfo, prefix + "/camera_info", lambda m: got.__setitem__("info", m), 1)
n.create_subscription(Image, prefix + "/image_raw", lambda m: got["img"].append(m), 1)
t0 = time.time()
while (len(got["img"]) < 12 or "info" not in got) and time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.1)
i = got["info"]; model = CameraModel(np.array(i.k).reshape(3, 3), np.array(i.d), (i.width, i.height))
b = Board(charuco=[9, 6], size=0.0289, marker=0.021, thickness=0.0); br = CvBridge()
looks = [solve.board_pose(model, b, detect(br.imgmsg_to_cv2(m, "bgr8"), b)) for m in got["img"][-12:]]
good = [(T, r) for T, r, k in looks if T is not None and k >= 8]
print(prefix, (i.width, i.height), "markers per look", [k for _, _, k in looks], "-> using", len(good))
if len(good) < 4:
    sys.exit("not placed")
T_cam_board = solve.average_T([T for T, _ in good])
for c in calibs:
    d = Path.home() / ".rua/calib" / c
    T_base_board = np.array(json.loads((d / "table.json").read_text())["T_base_board"])
    old = np.array(json.loads((d / file).read_text())["T_base_cam"])
    new = T_base_board @ np.linalg.inv(T_cam_board)
    ang = np.degrees(np.arccos(np.clip((np.trace(old[:3, :3].T @ new[:3, :3]) - 1) / 2, -1, 1)))
    (d / file).write_text(json.dumps({"T_base_cam": new.tolist(), "relocalized": True, "rms_px": float(np.mean([r for _, r in good])),
                                                    "from": f"the centre board at {i.width}x{i.height}, looks with 8+ markers, {time.strftime('%d %b %H:%M')}"}, indent=1))
    print(" ", c, "placed, rms", round(float(np.mean([r for _, r in good])), 2), "px; moved", (1000 * (new[:3, 3] - old[:3, 3])).round(0).tolist(), "mm, turned", round(ang, 1), "deg")
