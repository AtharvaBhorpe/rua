#!/usr/bin/env python3
"""Live check of the cell's fixed cameras while you aim them, with no harness and no motion:

    python scripts/cam_check.py

One window per camera, the board markers it reads drawn on it. Top line: green when every look reads 8 or more
markers (what scripts/place_cam.py needs). Second line: how far the camera is from its saved placement
(~/.rua/calib/<arm>/scene_camera.json): green when it still matches, orange when it moved (place it again)."""
import json, time
from pathlib import Path
import cv2, numpy as np, rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from rua_agent.perception.markers import detect, Board
from rua_agent.perception import solve
from rua_agent.perception.camera import CameraModel

CAMS = {"D435": ("/camera/camera/color", "elrobot"), "D435f": ("/d435f/camera/color", "so101_pgripper")}
MIN_MARKERS, MOVED_MM, MOVED_DEG = 8, 10.0, 1.0   # ponytail: knobs; MOVED_* is how far counts as "knocked"
GREEN, RED, ORANGE = (0, 200, 0), (0, 0, 230), (0, 140, 255)
board, br = Board(charuco=[9, 6], size=0.0289, marker=0.021, thickness=0.0), CvBridge()

def saved(arm):
    d = Path.home() / ".rua/calib" / arm
    return (np.array(json.loads((d / "table.json").read_text())["T_base_board"]),
            np.array(json.loads((d / "scene_camera.json").read_text())["T_base_cam"]))

rclpy.init(); n = rclpy.create_node("cam_check"); latest, info = {}, {}
for name, (prefix, _) in CAMS.items():
    n.create_subscription(CameraInfo, prefix + "/camera_info", lambda m, k=name: info.__setitem__(k, m), 1)
    n.create_subscription(Image, prefix + "/image_raw", lambda m, k=name: latest.__setitem__(k, m), 1)
calib = {name: saved(arm) for name, (_, arm) in CAMS.items()}

def text(img, y, s, color):
    cv2.putText(img, s, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
    cv2.putText(img, s, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

while cv2.waitKey(1) != 27:   # Esc quits
    rclpy.spin_once(n, timeout_sec=0.02)
    for name in [k for k in latest if k in info]:
        img, i = br.imgmsg_to_cv2(latest.pop(name), "bgr8"), info[name]
        model = CameraModel(np.array(i.k).reshape(3, 3), np.array(i.d), (i.width, i.height))
        dets = detect(img, board)
        for c in dets.values():
            for p in c.reshape(-1, 2):
                cv2.circle(img, tuple(int(v) for v in p), 3, GREEN, -1)
        T, rms, k = solve.board_pose(model, board, dets)
        text(img, 25, f"{name}: {k} markers" + (f", {rms:.2f} px" if T is not None else ""), GREEN if k >= MIN_MARKERS else RED)
        if T is not None:
            T_base_board, old = calib[name]
            new = T_base_board @ np.linalg.inv(T)
            mm = 1000 * np.linalg.norm(new[:3, 3] - old[:3, 3])
            deg = np.degrees(np.arccos(np.clip((np.trace(old[:3, :3].T @ new[:3, :3]) - 1) / 2, -1, 1)))
            ok = mm < MOVED_MM and deg < MOVED_DEG
            text(img, 50, f"vs saved: {mm:.0f} mm, {deg:.1f} deg" + ("" if ok else "  MOVED: place again"), GREEN if ok else ORANGE)
        cv2.imshow(name, img)
