"""Visual peer ranging — bearing+depth to other drones from mono camera.

Drone wears AprilTag (or unique-color marker) on top. Detect → bearing from
pixel + depth from mono_depth → 3D position of peer in own camera frame.
"""
from __future__ import annotations
import numpy as np
try:
    import cv2
    from cv2 import aruco
except ImportError:
    cv2 = None
    aruco = None


class VisualPeerRanger:
    def __init__(self, cam_K: np.ndarray, tag_size_m: float = 0.15,
                 family: str = "DICT_APRILTAG_36h11"):
        self.K = cam_K
        self.tag_size = tag_size_m
        if aruco is not None:
            self.dict = aruco.getPredefinedDictionary(getattr(aruco, family))
            self.params = aruco.DetectorParameters()
            try:
                self.detector = aruco.ArucoDetector(self.dict, self.params)
            except AttributeError:
                self.detector = None
        else:
            self.detector = None

    def detect(self, bgr: np.ndarray, depth: np.ndarray | None = None) -> dict[int, np.ndarray]:
        """Return dict tag_id -> 3D position in camera frame (meters)."""
        if cv2 is None or aruco is None:
            return {}
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(bgr)
        else:
            corners, ids, _ = aruco.detectMarkers(bgr, self.dict, parameters=self.params)
        result = {}
        if ids is None:
            return result
        for i, tag_id in enumerate(ids.flatten()):
            c = corners[i].reshape(4, 2)
            cx, cy = c.mean(axis=0)
            # Prefer mono depth at tag center if available, else solvePnP
            if depth is not None:
                d = float(depth[int(cy), int(cx)])
                if d > 0:
                    x = (cx - self.K[0, 2]) * d / self.K[0, 0]
                    y = (cy - self.K[1, 2]) * d / self.K[1, 1]
                    result[int(tag_id)] = np.array([x, y, d])
                    continue
            # solvePnP fallback
            obj = np.array([[-self.tag_size/2, -self.tag_size/2, 0],
                            [ self.tag_size/2, -self.tag_size/2, 0],
                            [ self.tag_size/2,  self.tag_size/2, 0],
                            [-self.tag_size/2,  self.tag_size/2, 0]], dtype=np.float32)
            ok, rvec, tvec = cv2.solvePnP(obj, c.astype(np.float32), self.K, None)
            if ok:
                result[int(tag_id)] = tvec.flatten()
        return result
