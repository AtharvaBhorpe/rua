# Ported from so101-amp (github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""A pinhole camera model with lens distortion, and the depth image as heights above the table."""

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from . import geom


@dataclass
class CameraModel:
    K: np.ndarray
    dist: np.ndarray
    size: tuple  # (w, h)
    rms_px: float | None = None

    def scaled(self, w: int, h: int) -> "CameraModel":
        if (w, h) == tuple(self.size):
            return self
        sx, sy = w / self.size[0], h / self.size[1]
        K = self.K.copy()
        K[0] *= sx
        K[1] *= sy
        return CameraModel(K, self.dist.copy(), (w, h), self.rms_px)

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

    # ---------------------------------------------------------------- files

    def to_json(self) -> dict:
        return {"K": self.K.tolist(), "dist": self.dist.ravel().tolist(), "size": list(self.size), "rms_px": self.rms_px}

    @classmethod
    def from_json(cls, d: dict) -> "CameraModel":
        return cls(np.array(d["K"], float), np.array(d["dist"], float), tuple(d["size"]), d.get("rms_px"))

    @classmethod
    def load(cls, path: Path) -> "CameraModel":
        path = Path(path)
        if path.suffix in (".yaml", ".yml"):
            import yaml

            d = yaml.safe_load(path.read_text())
            return cls(np.array(d["camera_matrix"]["data"], float).reshape(3, 3), np.array(d["distortion_coefficients"]["data"], float),
                       (int(d["image_width"]), int(d["image_height"])))  # fmt: skip
        return cls.from_json(json.loads(path.read_text()))

    def save(self, path: Path) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(self.to_json(), indent=1))


def default_model(w: int, h: int, hfov_deg: float = 65.0) -> CameraModel:
    """A guess for an uncalibrated camera; good enough to start, not to measure with."""
    f = w / 2 / np.tan(np.radians(hfov_deg) / 2)
    return CameraModel(np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]]), np.zeros(5), (w, h))


def height_map(depth: np.ndarray, model: CameraModel, T_base_cam: np.ndarray, table_z: float = 0.0) -> np.ndarray:
    """Height above the table of what each pixel sees, from a depth image aligned to the colour
    image (metres along the optical axis, NaN where the camera measured nothing)."""
    h, w = depth.shape
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    p = cv2.undistortPoints(np.stack([uu, vv], -1).reshape(-1, 1, 2), model.K, model.dist).reshape(h, w, 2)
    pc = np.dstack([p, np.ones((h, w))]) * depth[..., None]
    return pc @ T_base_cam[2, :3] + T_base_cam[2, 3] - table_z
