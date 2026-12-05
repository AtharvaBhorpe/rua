"""A camera (cameras.py) without ROS: its depth with the calibrated bias taken out, where it is for a fixed and a
tool-mounted camera, and the undistorted picture the viewer gets."""

import numpy as np

from rua_agent.cameras import Camera, _quad
from rua_agent.perception import geom
from rua_agent.simworld import SimWorld


class Source:
    def __init__(self, depth=True, size=(1920, 1080)):
        w = SimWorld(size=size)
        self.model, self.has_depth, self.fresh = w.model, depth, []
        self._img, self._d = np.zeros((size[1], size[0], 3), np.uint8), np.full((size[1], size[0]), 0.5)

    def rgb(self, fresh=True):
        self.fresh.append(fresh)
        return self._img

    def depth(self, fresh=True):
        return self._d.copy()


def test_depth_comes_with_the_calibrated_bias_taken_out_and_none_without_depth():
    c = Camera(Source(size=(64, 48)))
    assert np.allclose(c.depth(), 0.5)
    c.depth_bias = np.array([0.01, 0, 0, 0, 0, 0])                    # stereo read 1 cm too far everywhere
    assert np.allclose(c.depth(), 0.49)
    c.depth_bias = np.array([0, 0.02, 0, 0, 0, 0])                    # too far on the right, too near on the left
    d = c.depth()
    assert np.isclose(d[0, -1], 0.48) and np.isclose(d[0, 0], 0.52) and _quad(48, 64).shape == (48 * 64, 6)
    assert Camera(Source(depth=False)).depth() is None


def test_a_fixed_camera_is_where_calibration_put_it_and_nowhere_before():
    c = Camera(Source())
    assert c.pose(np.eye(4)) is None
    c.T = geom.make_T(None, [0.5, 0.1, 0.8])
    assert np.allclose(c.pose(geom.make_T(None, [9, 9, 9])), c.T)    # the tool's pose does not move a tripod


def test_a_camera_on_the_tool_rides_on_it_by_its_nominal_mount_until_calibrated():
    nominal = geom.make_T(None, [0, -0.04, -0.05])
    c, tool = Camera(Source(), on_tool=True, nominal=lambda: nominal), geom.make_T(geom.rpy(0, 0, 0.5), [0.2, 0, 0.1])
    assert np.allclose(c.pose(tool), tool @ nominal)
    c.T = geom.make_T(None, [0.01, -0.04, -0.05])
    assert np.allclose(c.pose(tool), tool @ c.T)
    assert Camera(Source(), on_tool=True).pose(tool) is None and c.pose(None) is None


def test_the_viewer_gets_the_newest_picture_undistorted_and_at_most_1280_wide():
    s = Source(size=(1920, 1080))
    c = Camera(s)
    img, K, size = c.pinhole()
    assert img.shape == (720, 1280, 3) and size == (1280, 720) and np.isclose(K[0, 0], s.model.K[0, 0] * 1280 / 1920)
    m = c._map
    c.pinhole()
    assert c._map is m and s.fresh == [False, False]                   # the map is made once; the viewer never waits
