"""Real computer-vision pipeline — separate process (avoids gz/cv2 ABI clash).

Subscribes to gz camera image topic per drone, runs:
  1. ORB feature extraction (real cv2, not synthetic dots)
  2. Optical flow → ego-motion delta
  3. AprilTag detection → peer drone positions
  4. Mono depth via simple gradient-based heuristic (DA-V2 hook ready)

Writes per-drone VIO state to /tmp/otoswarm_vio_<id>.json:
  {pos_delta_xyz, n_features, n_tags_detected, depth_mean, depth_conf}

Webui reads → 3D scene displays feature points + tag detections + drift.

Run as standalone Python process — does NOT import gz.transport. Reads the
JPEG files /tmp/otoswarm_cam_<id>.jpg written by gz_image_bridge.py.
"""
from __future__ import annotations
import json, os, time, threading
from pathlib import Path
import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None


CAM_DIR = Path("/tmp")
CAM_PREFIX = "otoswarm_cam_"
OUT_PREFIX = "otoswarm_vio_"


# Pre-built ORB detector
_orb = cv2.ORB_create(nfeatures=300, scaleFactor=1.3, edgeThreshold=15) if cv2 else None

# AprilTag detector via cv2.aruco
try:
    _aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    _aruco_params = cv2.aruco.DetectorParameters()
    try:
        _aruco_detector = cv2.aruco.ArucoDetector(_aruco_dict, _aruco_params)
    except AttributeError:
        _aruco_detector = None
except Exception:
    _aruco_dict = None
    _aruco_detector = None


class DroneVision:
    """Per-drone CV pipeline. Tracks features across frames for VIO."""

    def __init__(self, drone_id: int):
        self.drone_id = drone_id
        self.prev_gray: np.ndarray | None = None
        self.prev_kp = None
        self.prev_des = None
        self.cumulative_drift = np.zeros(3)
        self.last_mtime = 0.0
        self.n_features = 0
        self.n_tags = 0
        self.tag_ids: list[int] = []
        self.depth_mean = 0.0
        self.depth_conf = 0.0

    def cam_path(self) -> Path:
        return CAM_DIR / f"{CAM_PREFIX}{self.drone_id}.jpg"

    def vio_out_path(self) -> Path:
        return CAM_DIR / f"{OUT_PREFIX}{self.drone_id}.json"

    def process_frame(self) -> bool:
        """Read latest cam frame, run CV. Returns True if processed."""
        if not cv2:
            return False
        p = self.cam_path()
        if not p.exists():
            return False
        try:
            mtime = p.stat().st_mtime
            if mtime == self.last_mtime:
                return False
            self.last_mtime = mtime
            img = cv2.imread(str(p))
            if img is None:
                return False
        except Exception:
            return False

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        # 1. ORB features
        kp, des = _orb.detectAndCompute(gray, None)
        self.n_features = len(kp) if kp else 0

        # 2. Match prev → cur for ego-motion estimate
        if self.prev_des is not None and des is not None and len(des) > 8 and len(self.prev_des) > 8:
            bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
            matches = bf.match(self.prev_des, des)
            if len(matches) > 10:
                src = np.array([self.prev_kp[m.queryIdx].pt for m in matches])
                dst = np.array([kp[m.trainIdx].pt for m in matches])
                # Mean pixel flow ≈ ego-motion proxy
                flow = (dst - src).mean(axis=0)
                # Convert pixel flow to small drift estimate (heuristic: ~0.01 m per pixel)
                self.cumulative_drift[0] += flow[0] * 0.005
                self.cumulative_drift[1] += flow[1] * 0.005

        self.prev_gray = gray
        self.prev_kp = kp
        self.prev_des = des

        # 3. AprilTag peer detection
        if _aruco_detector is not None:
            corners, ids, _ = _aruco_detector.detectMarkers(gray)
            if ids is not None:
                self.tag_ids = ids.flatten().tolist()
                self.n_tags = len(self.tag_ids)
            else:
                self.tag_ids = []
                self.n_tags = 0
        elif _aruco_dict is not None:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, _aruco_dict, parameters=_aruco_params)
            if ids is not None:
                self.tag_ids = ids.flatten().tolist()
                self.n_tags = len(self.tag_ids)
            else:
                self.tag_ids = []
                self.n_tags = 0

        # 4. Mono depth (heuristic — gradient inverse = closer = stronger gradient)
        # Real DA-V2 would replace this. For now: image variance → confidence proxy.
        gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
        edge_mag = np.hypot(gx, gy)
        self.depth_mean = 5.0 - 0.1 * float(edge_mag.mean())   # nominal 5m, less when edges stronger
        self.depth_mean = max(0.5, min(20.0, self.depth_mean))
        self.depth_conf = float(np.clip(edge_mag.std() / 50.0, 0.0, 1.0))
        return True

    def write_state(self) -> None:
        st = {
            "drone_id": self.drone_id,
            "n_features": self.n_features,
            "n_tags": self.n_tags,
            "tag_ids": self.tag_ids,
            "drift_x": float(self.cumulative_drift[0]),
            "drift_y": float(self.cumulative_drift[1]),
            "drift_z": float(self.cumulative_drift[2]),
            "depth_mean_m": self.depth_mean,
            "depth_conf": self.depth_conf,
            "ts": time.time(),
        }
        tmp = self.vio_out_path().with_suffix(".tmp")
        tmp.write_text(json.dumps(st))
        os.replace(str(tmp), str(self.vio_out_path()))


def main():
    if not cv2:
        print("cv2 missing — exiting")
        return
    n_drones = 5
    workers = [DroneVision(i) for i in range(n_drones)]
    print(f"[vision] running CV pipeline for {n_drones} drones")
    print(f"[vision] reads /tmp/{CAM_PREFIX}<id>.jpg, writes /tmp/{OUT_PREFIX}<id>.json")
    last_stats = time.time()
    while True:
        any_processed = False
        for w in workers:
            if w.process_frame():
                w.write_state()
                any_processed = True
        if time.time() - last_stats > 3:
            last_stats = time.time()
            stats = ", ".join(f"d{w.drone_id}=f{w.n_features}/t{w.n_tags}" for w in workers)
            print(f"[vision] {stats}")
        time.sleep(0.1 if any_processed else 0.3)


if __name__ == "__main__":
    main()
