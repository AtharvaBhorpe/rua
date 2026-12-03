"""ROS's cameracalibrator with its ChArUco faults on OpenCV 4.8+ worked around (same arguments).

camera_calibration 5.0.13 reads CharucoBoard.chessboardCorners (gone), keeps views whose corners lie
on one line (the solver fails on them) and, once calibrated, draws a partial board as a whole one."""
import cv2
from camera_calibration import calibrator
from camera_calibration.nodes.cameracalibrator import main

_object_points, _corners, _draw = calibrator.Calibrator.mk_object_points, calibrator._get_charuco_corners, cv2.drawChessboardCorners


def object_points(self, boards, use_board_size=False):
    if self.pattern == calibrator.Patterns.ChArUco:
        return [b.charuco_board.getChessboardCorners() for b in boards]
    return _object_points(self, boards, use_board_size)


def corners(img, board, refine):
    ok, c, ids = _corners(img, board, refine)
    return (ok and not board.charuco_board.checkCharucoCornersCollinear(ids), c, ids)


calibrator.Calibrator.mk_object_points = object_points
calibrator._get_charuco_corners = corners
cv2.drawChessboardCorners = lambda img, size, pts, found: _draw(img, size, pts, found and len(pts) == size[0] * size[1])

if __name__ == "__main__":
    main()
