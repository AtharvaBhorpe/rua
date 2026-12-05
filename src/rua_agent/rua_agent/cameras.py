"""A camera: where its pictures come from, its lens, and where it is.

  rgb(fresh), depth(fresh)   the picture; depth in metres along the optical axis with the calibrated bias taken
                             out (None for a camera without depth). Not `fresh`: the newest frame, without waiting
  pose(tool)                 where it is now, in the robot's frame: fixed (a tripod) or riding on the tool, given
                             the tool's pose now. None while it has not been calibrated
  pinhole()                  the newest picture with the lens distortion taken out, for the viewer: (picture, K, size)
  model, has_depth, T, on_tool, depth_bias

`T` is what calibration finds: the camera's pose in the world for a fixed camera, its pose on the tool for one
on the tool. A camera on the tool falls back to `nominal()` (where the robot's description mounts it) until then.
The harness keeps one per name ('scene', 'overhead', 'wrist'). Behind it sits a source with `model`, `has_depth`,
`rgb(fresh)` and `depth(fresh)`: a ROS camera (roscam.py), or the practice world.
"""

import cv2
import numpy as np


def _quad(h: int, w: int) -> np.ndarray:
    """Quadratic terms of every pixel (u, v scaled to -1..1), one row per pixel: the depth bias is a fit of these."""
    u, v = np.meshgrid(np.linspace(-1, 1, w), np.linspace(-1, 1, h))
    u, v = u.ravel(), v.ravel()
    return np.column_stack([np.ones_like(u), u, v, u * u, u * v, v * v])


class Camera:
    def __init__(self, source, on_tool=False, nominal=None, T=None):
        self.source, self.model, self.has_depth = source, source.model, bool(source.has_depth)
        self.on_tool, self.nominal, self.T = on_tool, nominal, T
        self.depth_bias = None  # what calibrate_depth() found stereo to read too far
        self._map = None

    def rgb(self, fresh=True):
        return self.source.rgb(fresh)

    def depth(self, fresh=True):
        d = self.source.depth(fresh) if self.has_depth else None
        if d is not None and self.depth_bias is not None:
            d = d - (_quad(*d.shape) @ self.depth_bias).reshape(d.shape)
        return d

    def pose(self, tool=None):
        if not self.on_tool:
            return self.T
        mount = self.T if self.T is not None else self.nominal() if self.nominal else None
        return None if mount is None or tool is None else np.asarray(tool) @ mount

    def pinhole(self):
        if self._map is None:
            # one cached remap takes the lens distortion out and brings the picture down to 1280 wide at most
            # (full-size undistorting eight times a second kept eleven cores busy)
            m, s = self.model, min(1.0, 1280 / self.model.size[0])
            K, size = m.K * [[s], [s], [1]], (round(m.size[0] * s), round(m.size[1] * s))
            self._map = (K, size, *cv2.initUndistortRectifyMap(m.K, m.dist, None, K, size, cv2.CV_16SC2))
        K, size, m1, m2 = self._map
        return cv2.remap(self.rgb(fresh=False), m1, m2, cv2.INTER_LINEAR), K, size
