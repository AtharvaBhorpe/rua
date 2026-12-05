"""The practice world: boxes on a table, a tripod camera that sees them in colour and depth, and
jaws that can hold a box. It gives the harness something true to perceive, pick and place when no
robot is plugged in: the arm itself still moves through ros2_control (mock hardware); cuRobo plans.

Adapted from so101-amp's simulator (amp101/robot/sim.py, Apache-2.0, Copyright 2026 Atharva
Bhorpe), with a depth image added. Imperfect on purpose, in the ways the real setup is:

* the camera is not exactly where calibration says (`camera_deg`, `camera_m`);
* each joint reads a little off (`joint_deg`), so the tool is not exactly where FK puts it;
* depth is noisy the way stereo depth is (`depth: d435 | oak | ideal`).

Physics is minimal: boxes stand on the table or on each other; closing the jaws around one holds
it (the jaws stop at its width); opening drops it straight down. Nothing gets knocked over: the
harness is expected to keep the arm out of things, and the planner checks that against what the
harness believes, not against this truth. `truth()` is for tests and scoring, never for the agent.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

from . import calibration_store
from .perception import geom
from .perception.camera import CameraModel
from .perception.markers import DICT, Board, square_corners
from .rpc import HarnessError
from .scene_model import stands_on

DEPTH = {  # sigma_z = k * z^2 (m); blur: edge smoothing (px); bias: slow error across the table (m)
    "ideal": dict(k=0.0, blur=0, bias=0.0),
    "d435": dict(k=0.004, blur=2, bias=0.002),
    "oak": dict(k=0.014, blur=4, bias=0.005),
}
COLOURS = {"red": (40, 40, 220), "green": (60, 180, 60), "blue": (220, 90, 40), "yellow": (40, 220, 230), "pink": (180, 80, 240),
           "orange": (30, 140, 250), "grey": (128, 128, 128), "white": (240, 240, 240), "black": (25, 25, 25)}  # BGR


@dataclass
class Box:
    id: str
    color: tuple  # BGR
    size: tuple  # (along x, along y, height) metres, before yaw
    xy: tuple
    yaw: float = 0.0  # rad
    z: float = 0.0  # underside height above the table
    held: bool = False


class SimWorld:
    TABLE = (176, 196, 214)
    ARM = (40, 40, 44)
    has_depth = True
    # the calibration targets, drawn when `targets` is on (sim_setup(targets=True)): a printed marker grid on the table and one marker on the gripper
    calibration = {"board": dict(rows=3, cols=4, size=0.05, sep=0.02, first_id=0), "gripper_marker": {"id": 40, "size": 0.03, "normal_tcp": [0, 0.76, -0.65]}}
    T_world_board = geom.make_T(geom.rpy(0, 0, 0.05), [0.08, -0.13, 0.0005])
    T_tcp_marker = geom.make_T(np.column_stack([[1, 0, 0], np.cross(geom.unit([0, 0.76, -0.65]), [1, 0, 0]), geom.unit([0, 0.76, -0.65])]), [0, 0.05, -0.06])

    def __init__(self, seed=0, depth="d435", camera_deg=0.3, camera_m=0.002, joint_deg=0.0, n_joints=7, jaw_max=0.05,
                 eye=(0.60, -0.40, 0.55), target=(0.20, 0.0, 0.0), size=(1280, 720), table_z=0.0):
        self.rng = np.random.default_rng(seed)
        self.depth_kind, self.table_z, self.jaw_max = depth, table_z, jaw_max
        f = 910.0 * size[0] / 1280
        self.model = CameraModel(np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1.0]]), np.array([0.03, -0.05, 0, 0, 0]), tuple(size))
        self.T_world_cam = geom.look_at(eye, target)
        # what calibration would hand the harness: the true pose, off by its residual error
        self.T_world_cam_believed = _perturb(self.T_world_cam, self.rng, camera_deg, camera_m)
        self.joint_offsets = np.radians(self.rng.uniform(-joint_deg, joint_deg, n_joints))
        self.boxes: list[Box] = []
        self.held: Box | None = None
        self.held_T = None
        self.opening = jaw_max  # metres between the jaws
        self.T_tcp = np.eye(4)
        self.capsules = []
        self._rays = None
        self.targets = False

    # ------------------------------------------------------------------ setup
    def add_box(self, id, color, size, xy, yaw_deg=0.0, z=0.0) -> Box:
        b = Box(id, COLOURS[color] if isinstance(color, str) else tuple(color), tuple(size), tuple(xy), math.radians(yaw_deg), z)
        self.boxes = [o for o in self.boxes if o.id != id] + [b]
        return b

    def clear(self):
        self.boxes, self.held, self.held_T = [], None, None

    def truth(self) -> list[dict]:
        return [{"id": b.id, "xy": list(b.xy), "z": b.z, "size": list(b.size), "yaw_deg": math.degrees(b.yaw), "held": b.held} for b in self.boxes]

    # ------------------------------------------------------------------ the world seam (world.py): the practice adapter
    settle_s = 0.0
    # table_z (set in __init__): its table is where its config says, whatever calibration measures

    def follow(self, outline):
        self.set_arm(*outline(self.joint_offsets))  # its arm is where its own hidden joint offsets put it, whatever calibration has found

    def jaws(self, pct):
        return 100.0 * self.set_jaws(self.jaw_max * pct / 100)["opening"] / self.jaw_max  # a box between them stops them

    def calibration_targets(self, c):
        if not self.targets:
            raise HarnessError("the practice world shows no calibration targets: sim_setup(targets=True)")
        return {"offset_joints": (c or {}).get("offset_joints", []), **self.calibration}

    def calibration_store(self, dir):
        return calibration_store.Memory()  # it hands over its own (imperfect) calibration and saves no files

    def practice(self):
        return self

    # ------------------------------------------------------------------ the arm, as the harness reports it
    def set_arm(self, T_tcp: np.ndarray, capsules) -> None:
        """The true tool pose and arm outline (FK of the true joint angles), after every motion."""
        self.T_tcp, self.capsules = np.asarray(T_tcp, float), list(capsules)
        if self.held is not None:
            T = self.T_tcp @ self.held_T
            b = self.held
            b.xy, b.z, b.yaw = (float(T[0, 3]), float(T[1, 3])), float(T[2, 3] - b.size[2] / 2), math.atan2(T[1, 0], T[0, 0])

    def _between_jaws(self) -> Box | None:
        tip, jaw, app = self.T_tcp[:3, 3], self.T_tcp[:3, 0], self.T_tcp[:3, 2]
        for b in self.boxes:
            c = np.array([*b.xy, b.z + b.size[2] / 2])
            d = c - tip
            if abs(d @ app) > b.size[2] / 2 + 0.01 or abs(d @ np.cross(app, jaw)) > max(b.size[:2]) / 2:
                continue
            if abs(d @ jaw) + _width_along(b, jaw) / 2 <= self.opening / 2 + 0.004:
                return b
        return None

    def set_jaws(self, opening: float) -> dict:
        """Ask for a jaw opening (m). Closing on a box stops at its width and holds it; opening lets go."""
        opening = float(np.clip(opening, 0.0, self.jaw_max))
        if self.held is not None:
            if opening > self.opening + 0.001:
                self._release()
                self.opening = opening
            return {"opening": self.opening, "stalled": self.held is not None}
        if opening < self.opening:
            b = self._between_jaws()
            stop = _width_along(b, self.T_tcp[:3, 0]) if b is not None else 0.0
            if b is not None and opening < stop:
                self.opening, self.held, b.held = min(stop, self.jaw_max), b, True
                self.held_T = geom.inv(self.T_tcp) @ geom.make_T(geom.rpy(0, 0, b.yaw), [*b.xy, b.z + b.size[2] / 2])
                return {"opening": self.opening, "stalled": True}
        self.opening = opening
        return {"opening": self.opening, "stalled": False}

    def _release(self):
        b = self.held
        self.held, b.held, self.held_T = None, False, None
        top = stands_on(b.xy, b.z, [(o, o.xy, o.size, o.z + o.size[2]) for o in self.boxes if o is not b])
        b.z = top.z + top.size[2] if top is not None else 0.0

    # ------------------------------------------------------------------ the camera
    def _project(self, pts):
        return self.model.project(geom.inv(self.T_world_cam), pts)

    def _ray_grid(self):
        if self._rays is None:
            w, h = self.model.size
            uu, vv = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
            p = cv2.undistortPoints(np.stack([uu, vv], -1).reshape(-1, 1, 2), self.model.K, self.model.dist).reshape(h, w, 2)
            self._rays = np.dstack([p, np.ones((h, w))])  # camera frame with z = 1: the scale along a ray is the depth
        return self._rays

    def rgb(self, fresh=True) -> np.ndarray:
        """What the tripod camera sees (BGR): flat shading, drawn far to near."""
        w, h = self.model.size
        d = self._ray_grid() @ self.T_world_cam[:3, :3].T
        o = self.T_world_cam[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (self.table_z - o[2]) / d[..., 2]
        x, y = o[0] + s * d[..., 0], o[1] + s * d[..., 1]
        img = np.full((h, w, 3), (60, 62, 66), np.uint8)
        img[(s > 0) & (x > -0.3) & (x < 0.9) & (y > -0.7) & (y < 0.7)] = self.TABLE
        light = geom.unit([0.3, -0.4, 1.0])
        items = []
        for b in self.boxes:
            for pts, n in _faces(b, self.table_z):
                ctr = np.mean(pts, axis=0)
                if n @ (o - ctr) > 0:
                    shade = 0.55 + 0.45 * max(0.0, n @ light)
                    items.append((np.linalg.norm(o - ctr), "poly", (pts, tuple(int(min(255, v * shade)) for v in b.color))))
        for p0, p1, r, _ in self.capsules:
            items.append((np.linalg.norm(o - (p0 + p1) / 2), "capsule", (p0, p1, r)))
        if self.targets:
            board, gm = Board(**self.calibration["board"]), self.calibration["gripper_marker"]
            items += [(1e9, "marker", (i, geom.apply(self.T_world_board, board.corners(i)))) for i in board.ids]  # flat on the table: under everything
            c = geom.apply(self.T_tcp @ self.T_tcp_marker, square_corners(gm["size"]))
            items.append((np.linalg.norm(o - c.mean(axis=0)) - 0.02, "marker", (gm["id"], c)))
        for _, kind, p in sorted(items, key=lambda it: -it[0]):
            if kind == "marker":
                self._marker(img, *p, o)
            elif kind == "poly":
                uv, z = self._project(p[0])
                if np.all(z > 0.02):
                    cv2.fillConvexPoly(img, np.round(uv * 16).astype(np.int32), p[1], cv2.LINE_AA, shift=4)
            else:
                uv, z = self._project([p[0], p[1]])
                if np.all(z > 0.03):
                    th = max(2, int(self.model.K[0, 0] * p[2] * 2 / max(z.mean(), 0.05)))
                    cv2.line(img, tuple(np.round(uv[0]).astype(int)), tuple(np.round(uv[1]).astype(int)), self.ARM, th, cv2.LINE_AA)
        return np.clip(cv2.GaussianBlur(img, (3, 3), 0) + self.rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)

    def _marker(self, img, marker_id, corners, eye):
        """A printed ArUco marker with its white margin; `corners` (4, 3) top-left first. Seen from its front only."""
        uv, z = self._project(corners)
        if np.any(z < 0.02) or np.cross(corners[3] - corners[0], corners[1] - corners[0]) @ (eye - corners[0]) <= 0:
            return
        n = 200
        k = n // 6
        tex = cv2.copyMakeBorder(cv2.cvtColor(cv2.aruco.generateImageMarker(DICT, marker_id, n), cv2.COLOR_GRAY2BGR), k, k, k, k, cv2.BORDER_CONSTANT, value=(255, 255, 255))
        H = cv2.getPerspectiveTransform(np.float32([[k, k], [k + n, k], [k + n, k + n], [k, k + n]]), uv.astype(np.float32))
        warped = cv2.warpPerspective(tex, H, self.model.size, flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full(tex.shape[:2], 255, np.uint8), H, self.model.size)
        img[mask > 128] = warped[mask > 128]

    def depth(self, fresh=True) -> np.ndarray:
        """The depth image aligned to the colour image: metres along the optical axis."""
        rc = self._ray_grid()
        d = rc @ self.T_world_cam[:3, :3].T
        o = self.T_world_cam[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (self.table_z - o[2]) / d[..., 2]
        s[~(s > 0)] = np.inf
        for b in self.boxes:
            c, sn = math.cos(b.yaw), math.sin(b.yaw)
            R = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
            ol = (o - np.array([b.xy[0], b.xy[1], self.table_z + b.z + b.size[2] / 2])) @ R
            dl = d @ R
            half = np.array(b.size) / 2
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (-half - ol) / dl, (half - ol) / dl
            tn, tf = np.minimum(t1, t2).max(-1), np.maximum(t1, t2).min(-1)
            hit = (tn < tf) & (tn > 0) & (tn < s)
            s[hit] = tn[hit]
        for p0, p1, r, _ in self.capsules:  # the arm as flat strips at its depth: enough for it to stand out of the table
            uv, z = self._project([p0, p1])
            if np.all(z > 0.03):
                strip = np.zeros(s.shape, np.uint8)
                cv2.line(strip, tuple(np.round(uv[0]).astype(int)), tuple(np.round(uv[1]).astype(int)), 1, max(2, int(self.model.K[0, 0] * r * 2 / max(z.mean(), 0.05))))
                near = (strip > 0) & (z.mean() < s)
                s[near] = z.mean()
        s[~np.isfinite(s)] = 3.0
        spec = DEPTH[self.depth_kind]
        if spec["blur"]:
            s = cv2.GaussianBlur(s.astype(np.float32), (0, 0), spec["blur"] / 2).astype(np.float64)  # stereo smooths edges
        if spec["k"]:
            n = cv2.GaussianBlur(self.rng.normal(0, 1, s.shape).astype(np.float32), (0, 0), 2.0)
            s = s + spec["k"] * s * s * n / n.std()  # correlated over a few pixels, as block matching is
        if spec["bias"]:
            h, w = s.shape
            yy, xx = np.mgrid[0:h, 0:w]
            a = self.rng.uniform(-1, 1, 3)
            s = s + spec["bias"] * (a[0] * (xx / w - 0.5) * 2 + a[1] * (yy / h - 0.5) * 2 + a[2] * ((xx / w - 0.5) ** 2 * 4 - 0.33))
        return s


def _width_along(b: Box, axis) -> float:
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    ex, ey = np.array([c, s, 0]) * b.size[0], np.array([-s, c, 0]) * b.size[1]
    return abs(ex @ axis) + abs(ey @ axis) + abs(axis[2]) * b.size[2]


def _faces(b: Box, table_z: float):
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    hx, hy = b.size[0] / 2, b.size[1] / 2
    ring = [np.array([b.xy[0] + c * x - s * y, b.xy[1] + s * x + c * y]) for x, y in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
    bot = [np.array([*p, table_z + b.z]) for p in ring]
    top = [np.array([*p, table_z + b.z + b.size[2]]) for p in ring]
    faces = [(top, np.array([0, 0, 1.0]))]
    for i in range(4):
        j = (i + 1) % 4
        faces.append(([top[i], top[j], bot[j], bot[i]], geom.unit(-np.cross(top[j] - top[i], bot[i] - top[i]))))
    return faces


def _perturb(T, rng, rot_deg, trans_m):
    if rot_deg == 0 and trans_m == 0:
        return T.copy()
    ax, a = geom.unit(rng.normal(size=3)), math.radians(rot_deg)
    T2 = T.copy()
    T2[:3, :3] = geom.axis_angle(ax, a) @ T[:3, :3]
    T2[:3, 3] = T[:3, 3] + geom.unit(rng.normal(size=3)) * trans_m
    return T2
