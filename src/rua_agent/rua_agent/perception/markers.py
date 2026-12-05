# Ported from so101-amp (amp101/calib/markers.py, github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""The calibration targets: a board lying on the table (a ChArUco board; or a grid of ArUco markers,
or a plain checkerboard), one small marker stuck on the gripper, and loose tags on the table for the
wrist camera when the board is a checkerboard. `rua markers` writes the board and the gripper tag as PDFs. Measure the real ones with a ruler and put the sizes in the robot's yaml (`calibration`).

Board frame: origin at the bottom-left outer corner of the bottom-left marker (row 0, column 0,
as the page lies the right way up), x to the right, y up the page, z out of the table.
Marker id = first_id + row * cols + col. Corners in ArUco order: top-left, top-right,
bottom-right, bottom-left.
"""

from dataclasses import dataclass
from functools import lru_cache

import cv2
import numpy as np

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
TAG_ID = 100  # AprilTag 25h9 tags are reported as 100 + their id
CHESS_ID = 1000  # a checkerboard's inner corners as 1000 + index, one point each
CHARUCO_ID = 2000  # a ChArUco board's inner corners as 2000 + their OpenCV id, one point each
CHARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)  # a separate dictionary: never mistaken for the gripper marker


@lru_cache
def _charuco(squares: tuple, square: float, marker: float):
    board = cv2.aruco.CharucoBoard(squares, square, marker, CHARUCO_DICT)
    params = cv2.aruco.CharucoParameters()
    params.tryRefineMarkers = True  # look again for missed markers where the board says they are: 21-39 -> 40/40 corners at 640x480
    return board, cv2.aruco.CharucoDetector(board, params)


@dataclass
class Board:
    rows: int = 3
    cols: int = 4
    size: float = 0.05
    sep: float = 0.02
    first_id: int = 0
    chess: tuple | None = None  # a plain checkerboard instead: (inner corners along, across), `size` = one square
    charuco: tuple | None = None  # a ChArUco board instead: (squares along, across), `size` = one square, `marker` = one marker's side
    marker: float = 0.0
    thickness: float = 0.0  # what the board is glued on: the table lies this far under it

    def cv(self):
        """(OpenCV's board, its detector) for a ChArUco board. Its frame: origin at the top-left corner, x right, y down the page, z into the table."""
        return _charuco(tuple(self.charuco), self.size, self.marker)

    @property
    def ids(self) -> list[int]:
        if self.charuco:
            return [CHARUCO_ID + i for i in range((self.charuco[0] - 1) * (self.charuco[1] - 1))]
        if self.chess:
            return [CHESS_ID + i for i in range(self.chess[0] * self.chess[1])]
        return [self.first_id + i for i in range(self.rows * self.cols)]

    def corners(self, marker_id: int) -> np.ndarray:
        """(4, 3) corners of one marker in the board frame; (1, 3) for a checkerboard's or ChArUco board's inner corner."""
        if self.charuco:
            return np.asarray(self.cv()[0].getChessboardCorners()[marker_id - CHARUCO_ID], float)[None]
        if self.chess:
            r, c = divmod(marker_id - CHESS_ID, self.chess[0])
            return np.array([[c * self.size, (self.chess[1] - 1 - r) * self.size, 0.0]])
        i = marker_id - self.first_id
        r, c = divmod(i, self.cols)
        p = self.size + self.sep
        cx, cy, s = c * p + self.size / 2, r * p + self.size / 2, self.size / 2
        return np.array([[cx - s, cy + s, 0], [cx + s, cy + s, 0], [cx + s, cy - s, 0], [cx - s, cy - s, 0]])

    @property
    def extent(self) -> tuple[float, float]:
        if self.charuco:
            return self.charuco[0] * self.size, self.charuco[1] * self.size
        if self.chess:
            return (self.chess[0] - 1) * self.size, (self.chess[1] - 1) * self.size
        return self.cols * self.size + (self.cols - 1) * self.sep, self.rows * self.size + (self.rows - 1) * self.sep


@dataclass
class TagField:
    """Loose tags lying on the table, each where the scene camera measured it: stands in for a Board
    when the wrist camera cannot see a whole board. `tags`: {id: (4, 3) corners in the base frame}."""

    tags: dict

    @property
    def ids(self) -> list[int]:
        return sorted(self.tags)

    def corners(self, marker_id: int) -> np.ndarray:
        return np.asarray(self.tags[marker_id], float)


def square_corners(size: float) -> np.ndarray:
    s = size / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])


_detector = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
_detector_params = _detector.getDetectorParameters()
_detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_detector.setDetectorParameters(_detector_params)


_tag_detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9), _detector_params)


def _chess_corners(gray, pattern) -> np.ndarray | None:
    ok, c = cv2.findChessboardCornersSB(gray, pattern)
    if not ok:
        return None
    c = c.reshape(-1, 2).astype(np.float64)
    # the detector may start from either end: start at the end whose outer corner square is black
    # (opposite corner squares differ when the board has an odd and an even number of inner corners)
    n = pattern[0]
    a = c[0] - 0.5 * (c[1] - c[0]) - 0.5 * (c[n] - c[0])
    b = c[-1] - 0.5 * (c[-2] - c[-1]) - 0.5 * (c[-1 - n] - c[-1])
    h, w = gray.shape
    val = [float(gray[int(np.clip(p[1], 0, h - 1)), int(np.clip(p[0], 0, w - 1))]) for p in (a, b)]
    return c[::-1] if val[0] > val[1] else c


def detect(img, board=None) -> dict[int, np.ndarray]:
    """Markers in an image: {id: (4, 2) pixel corners} for ArUco 4x4 (id) and AprilTag 25h9
    (TAG_ID + id), and one (1, 2) point per inner corner of `board` when it is a checkerboard
    (CHESS_ID + i, seen whole or not at all) or a ChArUco board (CHARUCO_ID + i, any part of it)."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    out = {}
    for det, base in ((_detector, 0), (_tag_detector, TAG_ID)):
        corners, ids, _ = det.detectMarkers(gray)
        if ids is not None:
            out.update({base + int(i): c.reshape(4, 2).astype(np.float64) for i, c in zip(ids.ravel(), corners)})
    if board is not None and board.charuco:
        c, ids, _, _ = board.cv()[1].detectBoard(gray)
        if ids is not None:
            out.update({CHARUCO_ID + int(i): p.reshape(1, 2).astype(np.float64) for i, p in zip(ids.ravel(), c)})
    if board is not None and board.chess:
        c = _chess_corners(gray, tuple(board.chess))
        if c is not None:
            out.update({CHESS_ID + i: p.reshape(1, 2) for i, p in enumerate(c)})
    return out


def board_points(board: Board, dets: dict) -> tuple[np.ndarray, np.ndarray]:
    """Matched (N, 3) board-frame points and (N, 2) pixels for the board's markers in `dets`."""
    obj, img = [], []
    for mid in board.ids:
        if mid in dets:
            obj.append(board.corners(mid))
            img.append(dets[mid])
    if not obj:
        return np.zeros((0, 3)), np.zeros((0, 2))
    return np.vstack(obj), np.vstack(img)


def sheet(pattern: np.ndarray, width_m: float, caption: str, dpi: int = 600, page_mm=(297, 210)) -> np.ndarray:
    """An A4 landscape page with `pattern` printed `width_m` wide, a 100 mm bar to check the printer's scale, and a caption."""
    px = lambda mm: int(round(mm * dpi / 25.4))
    page = np.full((px(page_mm[1]), px(page_mm[0])), 255, np.uint8)
    w = px(width_m * 1000)
    pat = cv2.resize(pattern, (w, round(w * pattern.shape[0] / pattern.shape[1])), interpolation=cv2.INTER_NEAREST)
    y, x = (page.shape[0] - pat.shape[0]) // 2, (page.shape[1] - pat.shape[1]) // 2
    if x < px(8) or y < px(13):
        raise ValueError(f"{width_m * 1000:.0f} mm wide does not fit an A4 page with room for the caption")
    page[y:y + pat.shape[0], x:x + pat.shape[1]] = pat
    page[page.shape[0] - px(9):page.shape[0] - px(8), px(10):px(110)] = 0
    cv2.putText(page, "this bar is 100 mm: print at 100 % ('actual size'), then measure it.   " + caption, (px(10), page.shape[0] - px(10)),
                cv2.FONT_HERSHEY_SIMPLEX, dpi / 300, 0, max(1, dpi // 200), cv2.LINE_AA)
    return page


def print_sheets(cal: dict, dpi: int = 600) -> dict:
    """The pages to print for a robot's `calibration` config: {name: page image}."""
    out, gm = {}, cal["gripper_marker"]
    b = Board(**cal["board"]) if cal.get("board") else None
    if b is not None and b.charuco:
        n = 80 * b.charuco[0]
        img = b.cv()[0].generateImage((n, n * b.charuco[1] // b.charuco[0]))
        out["board"] = sheet(img, b.extent[0], f"ChArUco {b.charuco[0]}x{b.charuco[1]}, squares {b.size * 1000:g} mm, markers {b.marker * 1000:g} mm. Glue it flat on something stiff.", dpi)
    tag = (cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_25h9), gm["id"] - TAG_ID, 9 * 40) if gm["id"] >= TAG_ID
           else cv2.aruco.generateImageMarker(DICT, gm["id"], 6 * 40))
    k = tag.shape[0] // 3  # white margin around each copy: a third of the black square
    one = cv2.copyMakeBorder(tag, k, k, k, k, cv2.BORDER_CONSTANT, value=255)
    one[[0, -1], :] = one[:, [0, -1]] = 160  # a thin grey line to cut along
    out["gripper_tag"] = sheet(np.hstack([one] * 4), 4 * gm["size"] * one.shape[0] / tag.shape[0],
                               f"gripper tag id {gm['id']}, black square {gm['size'] * 1000:g} mm, four copies. Cut on the grey line, keep the white margin.", dpi)
    return out
