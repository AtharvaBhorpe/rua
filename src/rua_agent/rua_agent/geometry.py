"""Small pose helpers (pure numpy, no ROS) so they can be unit-tested on their own.

Conventions: positions in metres in the planning frame (the robot base: x forward, y left,
z up). Quaternions are [x, y, z, w] (ROS order). The tool frame is `gripper_frame_link`, whose
+z axis points out between the jaws (the approach direction).
"""

import math

import numpy as np


def quat_from_matrix(R):
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def matrix_from_quat(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_quat(yaw):
    return np.array([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])


def tool_orientation(pos, pitch_deg=90.0, yaw_deg=None):
    """Orientation of the tool for a 5-joint arm.

    The SO-101 has no joint that turns the tool sideways out of the vertical plane through the
    base and the target, so its approach axis must lie in that plane. That leaves two choices:
      pitch_deg: angle of the approach axis below horizontal (90 = straight down, 0 = level).
      yaw_deg:   only for top-down (pitch 90): rotation of the jaws about the vertical, base
                 frame. None keeps the jaws' opening across the radial direction.
    """
    pos = np.asarray(pos, float)
    heading = math.atan2(pos[1], pos[0])                     # direction from base to target
    radial = np.array([math.cos(heading), math.sin(heading), 0.0])
    p = math.radians(pitch_deg)
    z = math.cos(p) * radial + np.array([0, 0, -math.sin(p)])  # approach axis
    # x axis: the jaw-opening direction. For top-down grasps it can be any horizontal direction.
    if yaw_deg is not None and abs(pitch_deg - 90) < 1e-6:
        y = math.radians(yaw_deg)
        x = np.array([math.cos(y), math.sin(y), 0.0])
    else:
        x = np.array([-math.sin(heading), math.cos(heading), 0.0])  # horizontal, across the arm plane
    x = x - z * (x @ z)
    x /= np.linalg.norm(x)
    yv = np.cross(z, x)
    return quat_from_matrix(np.column_stack([x, yv, z]))


def angle_between(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = np.clip(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)), -1, 1)
    return math.degrees(math.acos(c))


def in_box(p, box):
    return all(box[k][0] <= p[i] <= box[k][1] for i, k in enumerate("xyz"))
