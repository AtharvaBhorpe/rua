"""Calibration maths on made-up views (no ROS, no camera): a toy arm, the practice world's camera and markers."""

import cv2
import numpy as np

from rua_agent.arm import Arm, ToyArm
from rua_agent.perception import geom, solve
from rua_agent.perception.markers import Board, TagField, detect, print_sheets, square_corners
from rua_agent.simworld import SimWorld

fk = Arm(ToyArm()).pose  # the arm as solve.py takes it, fk(q, offsets): the same seam calibration.py hands it


def test_scene_camera_and_joint_offsets_are_found():
    rng = np.random.default_rng(1)
    w = SimWorld(camera_deg=0, camera_m=0)
    T_cw = geom.inv(w.T_world_cam)
    true_off = np.radians([0, 1.5, -2.0, 0])
    size, samples = 0.03, []
    while len(samples) < 24:
        q = rng.uniform([-0.8, -1.0, 0.2, -1.0], [0.8, -0.2, 1.4, 1.0])
        T_m = fk(q, true_off) @ w.T_tcp_marker
        uv, z = w.model.project(T_cw, geom.apply(T_m, square_corners(size)))
        if T_m[:3, 2] @ geom.unit(w.T_world_cam[:3, 3] - T_m[:3, 3]) > 0.4 and np.all(z > 0) and np.all((uv > 20) & (uv < np.array(w.model.size) - 20)):
            samples.append({"q": q, "corners": uv + rng.normal(0, 0.2, uv.shape)})
    out = solve.eye_to_hand(w.model, fk, samples, size, np.zeros(4), free=[1, 2])
    assert out["rms_px"] < 1.0, out["rms_px"]
    assert np.linalg.norm(out["T_base_cam"][:3, 3] - w.T_world_cam[:3, 3]) < 0.004
    assert np.abs(np.degrees(out["joint_offsets"] - true_off)).max() < 0.5, np.degrees(out["joint_offsets"])
    fixed = solve.eye_to_hand(w.model, fk, samples, size, np.zeros(4))
    assert fixed["rms_px"] > 2 * out["rms_px"]  # without the offsets the same views do not fit


def test_board_is_read_from_the_picture_and_places_the_camera():
    w = SimWorld(camera_deg=0, camera_m=0)
    w.targets = True
    board = Board(**w.calibration["board"])
    dets = detect(w.rgb())
    assert sum(i in dets for i in board.ids) >= 10
    T, rms, n = solve.relocalize(w.model, board, dets, w.T_world_board)
    assert rms < 1.0 and np.linalg.norm(T[:3, 3] - w.T_world_cam[:3, 3]) < 0.005
    table = solve.table_from_board(w.T_world_board)
    assert abs(table["table_z"]) < 0.001 and table["tilt_deg"] < 0.1


def test_checkerboard_corners_are_numbered_the_same_from_either_side():
    sq, pat = 40, (9, 6)
    img = np.full((sq * 9, sq * 12), 255, np.uint8)
    for r in range(7):
        for c in range(10):
            if (r + c) % 2 == 0:
                img[sq + r * sq:sq + (r + 1) * sq, sq + c * sq:sq + (c + 1) * sq] = 0
    a, b = detect(img, Board(chess=pat)), detect(cv2.rotate(img, cv2.ROTATE_180), Board(chess=pat))
    assert len(a) == len(b) == 54
    back = lambda p: np.array([img.shape[1] - 1, img.shape[0] - 1]) - p
    assert all(np.allclose(a[k], back(b[k]), atol=1.0) for k in a)


def test_wrist_camera_mount_is_found_from_tags_on_the_table():
    rng = np.random.default_rng(2)
    w = SimWorld()
    T_tcp_cam = geom.make_T(geom.rpy(0.3, 0, 0.1), [0.0, -0.04, -0.05])
    field = TagField({100 + i: geom.apply(geom.make_T(geom.rpy(0, 0, rng.uniform(0, 3)), [rng.uniform(0.1, 0.3), rng.uniform(-0.1, 0.1), 0]), square_corners(0.019)) for i in range(10)})
    samples = []
    while len(samples) < 15:
        q = rng.uniform([-0.8, -1.0, 0.2, -1.0], [0.8, -0.2, 1.4, 1.0])
        T_cb = geom.inv(fk(q, np.zeros(4)) @ T_tcp_cam)
        dets = {}
        for k, c in field.tags.items():
            uv, z = w.model.project(T_cb, c)
            if np.all(z > 0.05) and np.all((uv > 0) & (uv < np.array(w.model.size))):
                dets[k] = uv + rng.normal(0, 0.3, uv.shape)
        if len(dets) >= 2:
            samples.append({"q": q, "dets": dets})
    out = solve.eye_in_hand(w.model, fk, np.zeros(4), field, samples)
    assert out["rms_px"] < 1.0 and np.linalg.norm(out["T_tcp_cam"][:3, 3] - T_tcp_cam[:3, 3]) < 0.002


def test_charuco_board_is_read_when_half_covered_and_places_the_camera():
    w = SimWorld(camera_deg=0, camera_m=0)
    board = Board(charuco=(9, 6), size=0.030, marker=0.022)
    tex = board.cv()[0].generateImage((1800, 1200))
    T_wb = geom.make_T(geom.rpy(np.pi, 0, 0.3), [0.10, 0.12, 0.0])  # face up: OpenCV's board frame has z into the table
    uv, _ = w.model.project(geom.inv(w.T_world_cam), geom.apply(T_wb, [[0, 0, 0], [0.27, 0, 0], [0.27, 0.18, 0], [0, 0.18, 0]]))
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [1800, 0], [1800, 1200], [0, 1200]]), uv.astype(np.float32))
    img = cv2.warpPerspective(tex, H, w.model.size, borderValue=200)
    img[:, : int(uv[:, 0].mean())] = 90  # the arm covers the left half
    dets = detect(img, board)
    assert 12 <= len(dets) < 40
    T, rms, _ = solve.relocalize(w.model, board, dets, T_wb)
    assert rms < 1.0 and np.linalg.norm(T[:3, 3] - w.T_world_cam[:3, 3]) < 0.005


def test_printed_sheets_are_true_size():
    cal = {"board": dict(charuco=[9, 6], size=0.030, marker=0.022), "gripper_marker": {"id": 102, "size": 0.0191}}
    pages = print_sheets(cal, dpi=300)
    board = Board(**cal["board"])
    dets = detect(pages["board"], board)
    assert len(dets) == 40
    px = np.linalg.norm(dets[2000][0] - dets[2001][0])  # neighbouring corners: one square apart
    assert abs(px / 300 * 25.4 - 30.0) < 0.1
    tag = detect(pages["gripper_tag"])[102]
    assert abs(np.linalg.norm(tag[0] - tag[1]) / 300 * 25.4 - 19.1) < 0.15


def test_grasp_poses_and_the_jaws_drawn_on_a_picture():
    from rua_agent import assist, render
    T = assist.tool_pose([0.2, 0.05, 0.03], 90, [0, 1, 0])
    assert np.allclose(T[:3, 2], [0, 0, -1]) and np.allclose(T[:3, 0], [0, 1, 0]) and np.allclose(T[:3, 3], [0.2, 0.05, 0.03])
    out, back = assist.tool_pose([0.2, 0.0, 0.03], 60, [0, 1, 0]), assist.tool_pose([0.2, 0.0, 0.03], -60, [0, 1, 0])
    assert out[0, 2] > 0.4 and back[0, 2] < -0.4 and out[2, 2] < -0.8 and abs(np.linalg.det(out[:3, :3]) - 1) < 1e-9   # leaning out, leaning back, both downwards
    w = SimWorld(camera_deg=0, camera_m=0)
    img = w.rgb()
    d = render.Drawer(img, w.model, w.T_world_cam)
    d.gripper(T, 0.04, render.ORANGE, "grasp z=30mm")
    d.path([[0.1, 0, 0], [0.3, 0, 0]], render.BLUE)
    changed = cv2.absdiff(img, d.img).max(axis=2) > 60
    uv = w.model.project(geom.inv(w.T_world_cam), [T[:3, 3]])[0][0]
    assert changed.sum() > 300 and changed[int(uv[1]) - 40:int(uv[1]) + 40, int(uv[0]) - 40:int(uv[0]) + 40].sum() > 100   # drawn, and at the tool point
    z = render.closeup(d.img, uv)
    assert z.shape[0] == z.shape[1] >= 780


def test_the_next_calibration_pose_turns_the_gripper_marker_to_the_camera():
    from rua_agent.calibration import next_view
    w = SimWorld(camera_deg=0, camera_m=0)
    T_cw, fk0, gm = geom.inv(w.T_world_cam), lambda q: fk(q, np.zeros(4)), w.calibration["gripper_marker"]

    def seen(q):  # the marker's corners in the picture, or None when the camera cannot see it
        T_m = fk0(q) @ w.T_tcp_marker
        uv, z = w.model.project(T_cw, geom.apply(T_m, square_corners(gm["size"])))
        ok = T_m[:3, 2] @ geom.unit(w.T_world_cam[:3, 3] - T_m[:3, 3]) > 0.4 and np.all(z > 0) and np.all((uv > 20) & (uv < np.array(w.model.size) - 20))
        return uv if ok else None

    rng = np.random.default_rng(3)
    cands = [rng.uniform(-np.pi, np.pi, 4) for _ in range(3000)]
    assert np.mean([seen(q) is not None for q in cands]) < 0.25           # random poses: the camera sees the marker in one of five
    assert next_view(iter(cands), [], fk0, w.model, {"size": 0.03}) is cands[0]
    faces_up = lambda q: (fk0(q)[:3, :3] @ gm["normal_tcp"])[2] >= 0.5      # fewer than four sightings: the marker must face up
    down = [q for q in cands if not faces_up(q)][:3]
    assert next_view(iter(down + cands), [], fk0, w.model, gm) is next(q for q in cands if faces_up(q))
    samples = [{"q": q, "corners": c} for q in cands if (c := seen(q)) is not None][:4]
    it = iter(cands)
    picks = [next_view(it, samples, fk0, w.model, gm) for _ in range(20)]   # four sightings: aimed at the rough camera
    assert sum(seen(q) is not None for q in picks) >= 18
    assert next_view(iter([]), samples, fk0, w.model, gm) is None


def test_calibrate_scenes_advice():
    from rua_agent.calibration import CalibMixin
    r = {"views_used": 20, "joint_offsets_deg": {"joint_2": 0.4, "joint_3": -0.2}}
    assert CalibMixin._advice_scene(r) == "good"
    assert CalibMixin._advice_scene({**r, "views_used": 11}).startswith("few usable views")
    assert CalibMixin._advice_scene({**r, "table": {"tilt_deg": -3.5}}).startswith("the board looks tilted")
    a = CalibMixin._advice_scene({**r, "joint_offsets_deg": {"joint_2": 0.4, "joint_3": 3.7}})
    assert "{'joint_3': 3.7}" in a and "direction x {'joint_3': 42}" in a  # 3.7 deg of 4096 ticks a turn


def test_a_second_fixed_camera_is_placed_from_the_board_in_one_picture():
    # 5 Dec: the SO-101's overhead webcam had no pose, so the viewer could draw nothing on its picture
    from types import SimpleNamespace
    from rua_agent.calibration import CalibMixin
    w = SimWorld(camera_deg=0, camera_m=0)
    board = Board(charuco=(9, 6), size=0.030, marker=0.022)
    tex = board.cv()[0].generateImage((1800, 1200))
    T_wb = geom.make_T(geom.rpy(np.pi, 0, 0.3), [0.10, 0.12, 0.0])
    uv, _ = w.model.project(geom.inv(w.T_world_cam), geom.apply(T_wb, [[0, 0, 0], [0.27, 0, 0], [0.27, 0.18, 0], [0, 0.18, 0]]))
    img = cv2.warpPerspective(tex, cv2.getPerspectiveTransform(np.float32([[0, 0], [1800, 0], [1800, 1200], [0, 1200]]), uv.astype(np.float32)), w.model.size, borderValue=200)
    saved, scene_cam = {}, SimpleNamespace(model=w.model, T="the scene camera's pose")
    over = SimpleNamespace(model=w.model, T=None)
    h = SimpleNamespace(T_wb=np.eye(4), T_base_board=T_wb, _board=lambda: board, cams={"scene": scene_cam, "overhead": over}, _own_stack=lambda what: None,
                        _cam=lambda name, posed=True: {"scene": scene_cam, "overhead": over}[name], rgb=lambda cam="scene": img,
                        calib=SimpleNamespace(save=lambda name, d: saved.update({name: d})))
    r = CalibMixin.relocalize_camera(h, "overhead")
    assert np.linalg.norm(over.T[:3, 3] - w.T_world_cam[:3, 3]) < 0.005 and "overhead_camera" in saved
    assert scene_cam.T == "the scene camera's pose" and r["moved_mm"] is None


def _views(rng, model, T_world_cam, T_tcp_marker, true_off, size, n):
    """Synthetic sightings of the gripper marker by one camera: joint angles and the marker's corner pixels."""
    T_cw, out = geom.inv(T_world_cam), []
    while len(out) < n:
        q = rng.uniform([-0.8, -1.0, 0.2, -1.0], [0.8, -0.2, 1.4, 1.0])
        T_m = fk(q, true_off) @ T_tcp_marker
        uv, z = model.project(T_cw, geom.apply(T_m, square_corners(size)))
        if T_m[:3, 2] @ geom.unit(T_world_cam[:3, 3] - T_m[:3, 3]) > 0.4 and np.all(z > 0) and np.all((uv > 20) & (uv < np.array(model.size) - 20)):
            out.append({"q": q, "corners": uv + rng.normal(0, 0.2, uv.shape)})
    return out


def test_two_cameras_watching_the_marker_are_solved_together():
    # 5 Dec: the black ElRobot at the corner of the UGREEN's picture fitted to 6.1 px alone; the D435 saw the same tag
    rng = np.random.default_rng(2)
    w = SimWorld(camera_deg=0, camera_m=0)
    true_off, size = np.radians([0, 1.5, -2.0, 0]), 0.03
    T_second = geom.look_at([0.55, 0.35, 0.50], [0.20, 0.0, 0.05])
    a = _views(rng, w.model, w.T_world_cam, w.T_tcp_marker, true_off, size, 16)
    b = _views(rng, w.model, T_second, w.T_tcp_marker, true_off, size, 16)
    out = solve.eye_to_hand_multi([(w.model, a), (w.model, b)], fk, size, np.zeros(4), free=[1, 2])
    assert out["rms_px"] < 1.0 and out["views_used"] == [16, 16]
    assert np.linalg.norm(out["T_base_cam"][0][:3, 3] - w.T_world_cam[:3, 3]) < 0.004
    assert np.linalg.norm(out["T_base_cam"][1][:3, 3] - T_second[:3, 3]) < 0.004
    assert np.abs(np.degrees(out["joint_offsets"] - true_off)).max() < 0.5


def test_a_second_camera_with_too_few_views_is_left_out():
    rng = np.random.default_rng(3)
    w = SimWorld(camera_deg=0, camera_m=0)
    a = _views(rng, w.model, w.T_world_cam, w.T_tcp_marker, np.zeros(4), 0.03, 16)
    out = solve.eye_to_hand_multi([(w.model, a), (w.model, a[:3])], fk, 0.03, np.zeros(4))
    assert out["views_used"] == [16, 0] and out["T_base_cam"][1] is None
