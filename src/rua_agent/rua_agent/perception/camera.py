# Ported from so101-amp (github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""A pinhole camera model with lens distortion, and the depth image as heights above the table."""

from dataclasses import dataclass

import cv2
import numpy as np

from . import geom


@dataclass
class CameraModel:
    K: np.ndarray
    dist: np.ndarray
    size: tuple  # (w, h)
    rms_px: float | None = None

    def project(self, T_cam_world: np.ndarray, pts) -> tuple[np.ndarray, np.ndarray]:
        """Pixels of world points, and their depth in front of the camera."""
        pc = geom.apply(T_cam_world, np.atleast_2d(np.asarray(pts, float)))
        uv, _ = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.dist)
        return uv.reshape(-1, 2), pc[:, 2]

    def rays(self, uv) -> np.ndarray:
        """Unit rays (camera frame) through pixels, distortion removed."""
        p = cv2.undistortPoints(np.asarray(uv, np.float64).reshape(-1, 1, 2), self.K, self.dist).reshape(-1, 2)
        r = np.column_stack([p, np.ones(len(p))])
        return r / np.linalg.norm(r, axis=1, keepdims=True)

    def to_plane(self, T_world_cam: np.ndarray, uv, z: float = 0.0) -> np.ndarray:
        """Where rays through pixels meet the horizontal plane at height z (world frame). NaN if never."""
        d = self.rays(uv) @ T_world_cam[:3, :3].T
        o = T_world_cam[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (z - o[2]) / d[:, 2]
        out = o + s[:, None] * d
        out[(s <= 0) | ~np.isfinite(s)] = np.nan
        return out

def height_map(depth: np.ndarray, model: CameraModel, T_base_cam: np.ndarray, table_z: float = 0.0) -> np.ndarray:
    """Height above the table of what each pixel sees, from a depth image aligned to the colour
    image (metres along the optical axis, NaN where the camera measured nothing)."""
    h, w = depth.shape
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    p = cv2.undistortPoints(np.stack([uu, vv], -1).reshape(-1, 1, 2), model.K, model.dist).reshape(h, w, 2)
    pc = np.dstack([p, np.ones((h, w))]) * depth[..., None]
    return pc @ T_base_cam[2, :3] + T_base_cam[2, 3] - table_z
