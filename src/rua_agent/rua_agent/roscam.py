"""The real scene camera, read from ROS topics: a colour image and its camera_info, plus a depth
image aligned to the colour image when the camera has one (a webcam does not)."""

import threading
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

from .perception.camera import CameraModel
from .scene import HarnessError


class RosCamera:
    def __init__(self, node, rgb_topic, info_topic, depth_topic=None, timeout=15.0):
        self.topics = {"rgb": rgb_topic, "depth": depth_topic}
        self.has_depth = bool(depth_topic)
        self._got = {}  # kind -> (message, when it arrived)
        self._new = threading.Condition()
        self._bridge = CvBridge()
        # reliable on purpose: best effort drops most full-size pictures (they span many packets)
        node.create_subscription(CameraInfo, info_topic, lambda m: self._on("info", m), 1)
        node.create_subscription(Image, rgb_topic, lambda m: self._on("rgb", m), 1)
        if depth_topic:
            node.create_subscription(Image, depth_topic, lambda m: self._on("depth", m), 1)
        with self._new:
            if not self._new.wait_for(lambda: "info" in self._got, timeout):
                raise HarnessError(f"no camera_info on {info_topic}: is the camera running?")
        info = self._got["info"][0]
        K = np.array(info.k, float).reshape(3, 3)
        if K[0, 0] <= 0:
            raise HarnessError(f"{info_topic} carries no lens calibration (K is empty): calibrate the camera's intrinsics first")
        self.model = CameraModel(K, np.array(info.d, float) if len(info.d) else np.zeros(5), (info.width, info.height))

    def _on(self, kind, msg):
        with self._new:
            self._got[kind] = (msg, time.time())
            self._new.notify_all()

    def _fresh(self, kind, fresh=True):
        """A frame that arrived after this call: never a picture from before the arm stopped. Not `fresh` (the viewer): the newest one at once."""
        t0 = time.time() if fresh else 0.0
        with self._new:
            if not self._new.wait_for(lambda: kind in self._got and self._got[kind][1] > t0, 3.0):
                raise HarnessError(f"no picture on {self.topics[kind]} for 3 s: is the camera still running?")
            return self._got[kind][0]

    def rgb(self, fresh=True) -> np.ndarray:
        return self._bridge.imgmsg_to_cv2(self._fresh("rgb", fresh), "bgr8")

    def depth(self, fresh=True):
        """Metres along the optical axis, NaN where nothing was measured; None without a depth camera."""
        if not self.has_depth:
            return None
        d = self._bridge.imgmsg_to_cv2(self._fresh("depth", fresh), "passthrough")
        d = d / 1000.0 if d.dtype == np.uint16 else d.astype(np.float64)  # 16UC1 is millimetres, 32FC1 metres
        d[~(d > 0)] = np.nan
        w, h = self.model.size
        return d if d.shape == (h, w) else cv2.resize(d, (w, h), interpolation=cv2.INTER_NEAREST)  # aligned, but streamed smaller
