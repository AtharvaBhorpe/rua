# Ported from so101-amp (github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""Small rigid-transform helpers. All transforms are 4x4 numpy arrays, T_a_b maps points in b to a."""

import math

import numpy as np
from scipy.spatial.transform import Rotation


def rpy(r: float, p: float, y: float) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw -> 3x3."""
    return Rotation.from_euler("xyz", [r, p, y]).as_matrix()


def make_T(R=None, t=None) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def apply(T: np.ndarray, pts) -> np.ndarray:
    pts = np.asarray(pts, dtype=float)
    return pts @ T[:3, :3].T + T[:3, 3]


def axis_angle(axis, angle: float) -> np.ndarray:
    # Rodrigues' formula by hand: this runs for every joint of every forward-kinematics call, and scipy's
    # Rotation spent most of the planner's time on argument checks
    x, y, z = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])  # fmt: skip


def T_from_vec(v) -> np.ndarray:
    """6-vector (rotvec, translation) -> 4x4."""
    v = np.asarray(v, dtype=float)
    return make_T(Rotation.from_rotvec(v[:3]).as_matrix(), v[3:6])


def vec_from_T(T: np.ndarray) -> np.ndarray:
    return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


def T_from_cv(rvec, tvec) -> np.ndarray:
    import cv2

    return make_T(cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3))[0], np.asarray(tvec, dtype=float).reshape(3))


def rot_err_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def look_at(eye, target, up=(0, 0, 1)) -> np.ndarray:
    """Camera pose (OpenCV: x right, y down, z forward) at `eye` looking at `target`. Returns T_world_cam."""
    z = unit(np.asarray(target, float) - np.asarray(eye, float))
    x = unit(np.cross(z, up))
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0, 0])
    y = np.cross(z, x)
    return make_T(np.column_stack([x, y, z]), eye)


def seg_dist_xy(p, a, b) -> float:
    """Distance from point p to the segment a-b (any dimension)."""
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    d = b - a
    t = float(np.clip((p - a) @ d / max(d @ d, 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(p - a - d * t))
