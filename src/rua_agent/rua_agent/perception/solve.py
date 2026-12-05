# Ported from so101-amp (amp101/calib/solve.py, github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""The calibration maths, separate from collecting the data (calibration.py), so it can be tested
on made-up data.

1. scene camera to robot (eye-to-hand) and joint offsets: a marker on the gripper seen at many
   arm poses. Unknowns: where the camera is in the base frame, where the marker sits on the
   gripper, and the zero offsets of the joints in between (the first joint's offset only turns
   the whole base frame, and the last roll's only turns the marker, so neither can be seen from
   outside: they are held at 0). Started by a closed-form AX = XB solve (Park & Martin), refined
   by bundle adjustment of the marker corners.
2. table: the board's pose in the base frame, from the same pictures.
3. wrist camera (eye-in-hand): tags on the table seen by the wrist camera at many poses.

`fk(q, offsets)` is the arm: the tool's 4x4 pose for encoder angles q with `offsets` added.
"""

import math

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from . import geom
from .markers import board_points, square_corners


def T_from_vec(v) -> np.ndarray:
    """6-vector (rotvec, translation) -> 4x4."""
    return geom.make_T(Rotation.from_rotvec(v[:3]).as_matrix(), v[3:6])


def vec_from_T(T) -> np.ndarray:
    return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


def pnp(model, obj, img):
    """T_cam_obj from matched points, and its reprojection RMS in pixels."""
    if len(obj) < 4:
        return None, math.inf
    obj, img = np.asarray(obj, np.float64), np.asarray(img, np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img, model.K, model.dist, flags=cv2.SOLVEPNP_IPPE if len(obj) == 4 else cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None, math.inf
    if len(obj) > 4:
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, model.K, model.dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, model.K, model.dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    return geom.make_T(cv2.Rodrigues(rvec)[0], np.ravel(tvec)), rms


def solve_ax_xb(As, Bs) -> np.ndarray:
    """X with A X = X B for motion pairs (Park & Martin)."""
    M = np.zeros((3, 3))
    for A, B in zip(As, Bs):
        M += np.outer(Rotation.from_matrix(B[:3, :3]).as_rotvec(), Rotation.from_matrix(A[:3, :3]).as_rotvec())
    w, V = np.linalg.eigh(M.T @ M)
    R = V @ np.diag(1 / np.sqrt(np.maximum(w, 1e-12))) @ V.T @ M.T
    U, _, Vt = np.linalg.svd(R)
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    C = np.vstack([A[:3, :3] - np.eye(3) for A in As])
    d = np.concatenate([R @ B[:3, 3] - A[:3, 3] for A, B in zip(As, Bs)])
    return geom.make_T(R, np.linalg.lstsq(C, d, rcond=None)[0])


def _pairs(n: int):
    """Every pair of views: wide motions make the rotation well conditioned."""
    return [(i, j) for i in range(n) for j in range(i + 1, n)]


def average_T(Ts) -> np.ndarray:
    return geom.make_T(Rotation.from_matrix([T[:3, :3] for T in Ts]).mean().as_matrix(), np.median([T[:3, 3] for T in Ts], axis=0))


# --------------------------------------------------------------------------- 1. scene camera <-> robot


def eye_to_hand(model, fk, samples, marker_size: float, offsets, free=()) -> dict:
    """samples: [{"q": encoder angles, "corners": (4, 2) pixels of the gripper marker}]. `offsets`:
    the joint offsets to start from; `free`: indices of the ones to solve (none: keep them all).
    Returns T_base_cam, T_tcp_marker, joint offsets, and per-view residuals."""
    sq = square_corners(marker_size)
    base = np.asarray(offsets, float).copy()
    free = list(free)
    G, C, used = [], [], []
    for s in samples:
        T, rms = pnp(model, sq, s["corners"])
        if T is not None and rms < 3.0 * max(1.0, model.size[0] / 1280):
            C.append(T)
            G.append(fk(s["q"], base))
            used.append(s)
    if len(used) < 6:
        raise ValueError(f"only {len(used)} usable views of the gripper marker; need at least 6 (aim for 20+)")
    # G_i Z = Y C_i (G tool pose, Z marker on the tool, Y camera in base, C marker in camera):
    # G_j^-1 G_i Z = Z C_j^-1 C_i, an AX = XB in Z
    prs = _pairs(len(G))
    T_tcp_marker = solve_ax_xb([geom.inv(G[j]) @ G[i] for i, j in prs], [geom.inv(C[j]) @ C[i] for i, j in prs])
    T_base_cam = average_T([g @ T_tcp_marker @ geom.inv(c) for g, c in zip(G, C)])
    uv = np.vstack([s["corners"] for s in used])

    def unpack(x):
        off = base.copy()
        off[free] += x[12:]
        return T_from_vec(x[:6]), T_from_vec(x[6:12]), off

    def residual(x):
        T_bc, T_tm, off = unpack(x)
        T_cb = geom.inv(T_bc)
        pts = np.vstack([geom.apply(T_cb @ fk(s["q"], off) @ T_tm, sq) for s in used])
        proj, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), model.K, model.dist)
        r = (proj.reshape(-1, 2) - uv).ravel()
        return np.concatenate([r, (x[12:] / math.radians(5)) * 0.5])  # a weak pull towards the nominal zero

    x0 = np.concatenate([vec_from_T(T_base_cam), vec_from_T(T_tcp_marker), np.zeros(len(free))])
    res = least_squares(residual, x0, loss="soft_l1", f_scale=2.0)
    T_bc, T_tm, off = unpack(res.x)
    r = residual(res.x)[: len(uv) * 2].reshape(-1, 2)
    per = np.sqrt(np.mean(np.sum(r.reshape(len(used), 4, 2) ** 2, axis=2), axis=1))
    return {"T_base_cam": T_bc, "T_tcp_marker": T_tm, "joint_offsets": off, "rms_px": float(np.sqrt(np.mean(np.sum(r**2, axis=1)))),
            "per_view_rms_px": per.tolist(), "views_used": len(used), "views_given": len(samples)}


def eye_to_hand_multi(cams, fk, marker_size: float, offsets, free=()) -> dict:
    """Several fixed cameras watching the same gripper marker: cams = [(model, samples)], samples as eye_to_hand's.
    One marker mount and one set of joint offsets for all; each camera its own pose. A camera with fewer than 6 usable
    views is left out (its pose None). The first camera must have enough: it starts the solve."""
    first = eye_to_hand(cams[0][0], fk, cams[0][1], marker_size, offsets, free)
    sq, base, free = square_corners(marker_size), np.asarray(offsets, float).copy(), list(free)
    used, starts = [], []
    for model, samples in cams:
        ok = [(s, T) for s in samples for T, rms in [pnp(model, sq, s["corners"])] if T is not None and rms < 3.0 * max(1.0, model.size[0] / 1280)]
        if len(ok) < 6:
            used.append([]); starts.append(None)
            continue
        used.append([s for s, _ in ok])
        starts.append(average_T([fk(s["q"], first["joint_offsets"]) @ first["T_tcp_marker"] @ geom.inv(T) for s, T in ok]))
    live = [k for k, u in enumerate(used) if u]

    def unpack(x):
        off = base.copy()
        off[free] += x[6 + 6 * len(live):]
        return T_from_vec(x[:6]), {k: T_from_vec(x[6 + 6 * i: 12 + 6 * i]) for i, k in enumerate(live)}, off

    def residual(x):
        T_tm, T_bc, off = unpack(x)
        r = []
        for k in live:
            model, T_cb = cams[k][0], geom.inv(T_bc[k])
            pts = np.vstack([geom.apply(T_cb @ fk(s["q"], off) @ T_tm, sq) for s in used[k]])
            proj, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), model.K, model.dist)
            r.append((proj.reshape(-1, 2) - np.vstack([s["corners"] for s in used[k]])).ravel())
        return np.concatenate(r + [(x[6 + 6 * len(live):] / math.radians(5)) * 0.5])

    x0 = np.concatenate([vec_from_T(first["T_tcp_marker"])] + [vec_from_T(starts[k]) for k in live] + [(first["joint_offsets"] - base)[free]])
    res = least_squares(residual, x0, loss="soft_l1", f_scale=2.0)
    T_tm, T_bc, off = unpack(res.x)
    n = sum(len(used[k]) for k in live) * 8
    r, per, i = residual(res.x)[:n].reshape(-1, 2), [], 0
    for k in range(len(cams)):
        m = len(used[k]) * 4
        per.append(float(np.sqrt(np.mean(np.sum(r[i:i + m] ** 2, axis=1)))) if m else None)
        i += m
    return {"T_base_cam": [T_bc.get(k) for k in range(len(cams))], "T_tcp_marker": T_tm, "joint_offsets": off,
            "rms_px": float(np.sqrt(np.mean(np.sum(r**2, axis=1)))), "rms_px_per_camera": per, "views_used": [len(u) for u in used]}


def rough_camera(model, Ts_tcp, corners, marker_size: float):
    """A first guess from a few views, good enough to aim the next poses at the camera: (T_base_cam,
    the marker's normal in the tool frame). The marker is taken to sit at the tool point (it is a
    few cm off), so the camera lands a few cm off too."""
    C = [pnp(model, square_corners(marker_size), c)[0] for c in corners]
    A, B = np.array([T[:3, 3] for T in C]), np.array([T[:3, 3] for T in Ts_tcp])  # marker in camera, tool in base
    U, _, Vt = np.linalg.svd((B - B.mean(0)).T @ (A - A.mean(0)))  # Kabsch: the rotation that lays A on B
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    normal = geom.unit(np.mean([G[:3, :3].T @ R @ T[:3, 2] for G, T in zip(Ts_tcp, C)], axis=0))
    return geom.make_T(R, B.mean(0) - R @ A.mean(0)), normal


# --------------------------------------------------------------------------- 2. the table


def board_pose(model, board, dets: dict, min_markers: int = 2):
    """T_cam_board from one picture's detections; (None, inf, n) when too few markers are seen."""
    obj, img = board_points(board, dets)
    n = len(obj) // 4
    if n < min_markers:
        return None, math.inf, n
    T, rms = pnp(model, obj, img)
    return T, rms, n


def table_from_board(T_base_board, thickness: float = 0.0) -> dict:
    """The table plane in the base frame: its height and its tilt."""
    n = T_base_board[:3, 2]
    return {"table_z": float(T_base_board[2, 3]) - thickness, "tilt_deg": math.degrees(math.acos(min(1.0, abs(n[2])))), "normal": n.tolist()}


def relocalize(model, board, dets: dict, T_base_board):
    """The scene camera's pose from the table board alone (the tripod moved; the robot and board did not)."""
    T_cam_board, rms, n = board_pose(model, board, dets, min_markers=3)
    if T_cam_board is None:
        return None, rms, n
    return T_base_board @ geom.inv(T_cam_board), rms, n


# --------------------------------------------------------------------------- 3. wrist camera


def eye_in_hand(model, fk, offsets, board, samples) -> dict:
    """samples: [{"q": encoder angles, "dets": {id: corners}}] from the wrist camera; `board`: the
    targets, already in the base frame. Returns T_tcp_cam, refined by reprojection."""
    Tf, Tcb, used = [], [], []
    for s in samples:
        T, rms, n = board_pose(model, board, s["dets"], min_markers=2)
        if T is not None and rms < 3 * max(1.0, model.size[0] / 640):
            Tf.append(fk(s["q"], offsets))
            Tcb.append(T)
            used.append(s)
    if len(used) < 6:
        raise ValueError(f"the wrist camera saw the targets well in only {len(used)} poses; need 6+ (aim for 15+)")
    # G_i X C_i = I (targets fixed in the base frame): G_j^-1 G_i X = X C_j C_i^-1
    prs = _pairs(len(Tf))
    X = solve_ax_xb([geom.inv(Tf[j]) @ Tf[i] for i, j in prs], [Tcb[j] @ geom.inv(Tcb[i]) for i, j in prs])
    obs = [board_points(board, s["dets"]) for s in used]

    def residual(x):
        X_ = T_from_vec(x)
        r = []
        for F, (obj, img) in zip(Tf, obs):
            proj, _ = cv2.projectPoints(geom.apply(geom.inv(F @ X_), obj).reshape(-1, 1, 3), np.zeros(3), np.zeros(3), model.K, model.dist)
            r.append((proj.reshape(-1, 2) - img).ravel())
        return np.concatenate(r)

    res = least_squares(residual, vec_from_T(X), loss="soft_l1", f_scale=2.0)
    r = residual(res.x).reshape(-1, 2)
    return {"T_tcp_cam": T_from_vec(res.x), "rms_px": float(np.sqrt(np.mean(np.sum(r**2, axis=1)))), "views_used": len(used)}
