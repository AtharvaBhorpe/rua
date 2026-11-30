import math

import numpy as np

from rua_agent import geometry as G


def test_quat_roundtrip():
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q2 = G.quat_from_matrix(G.matrix_from_quat(q))
        assert min(np.linalg.norm(q - q2), np.linalg.norm(q + q2)) < 1e-9


def test_top_down_points_down_and_respects_yaw():
    R = G.matrix_from_quat(G.tool_orientation([0.2, 0.1, 0.02], 90, yaw_deg=30))
    assert np.allclose(R[:, 2], [0, 0, -1], atol=1e-9)
    assert math.isclose(math.degrees(math.atan2(R[1, 0], R[0, 0])), 30, abs_tol=1e-6)


def test_tilted_approach_stays_in_arm_plane():
    pos = [0.2, 0.2, 0.05]
    R = G.matrix_from_quat(G.tool_orientation(pos, 45))
    z = R[:, 2]
    heading = np.array([1, 1, 0]) / math.sqrt(2)
    # the approach axis has no component across the vertical plane through base and target
    assert abs(np.cross(heading, [0, 0, 1]) @ z) < 1e-9
    assert math.isclose(G.angle_between(z, [0, 0, -1]), 45, abs_tol=1e-6)


def test_in_box():
    box = {"x": [0, 1], "y": [-1, 1], "z": [0, 0.5]}
    assert G.in_box([0.5, 0, 0.1], box)
    assert not G.in_box([0.5, 0, 0.6], box)
