"""Read gz ground-truth pose from shared JSON file.

Bypasses PX4 EKF drift. Used by agent control loop + webui display.
gz_pose_bridge.py writes /tmp/otoswarm_gt.json @ 10Hz.
"""
from __future__ import annotations
import json
import math
import time
from pathlib import Path
import numpy as np


PATH = Path("/tmp/otoswarm_gt.json")


def quat_to_yaw(q):
    w, x, y, z = q
    siny = 2 * (w*z + x*y)
    cosy = 1 - 2 * (y*y + z*z)
    return math.atan2(siny, cosy)


class GzPoseSource:
    """Per-drone gz pose cache. Reads JSON, returns (pos, yaw, vel)."""

    def __init__(self, drone_id: int):
        self.drone_id = drone_id
        self._last_pos = np.zeros(3)
        self._last_yaw = 0.0
        self._last_t = 0.0
        self._vel = np.zeros(3)

    def update(self) -> bool:
        """Pull latest pose. Returns True if updated."""
        if not PATH.exists():
            return False
        try:
            data = json.loads(PATH.read_text())
        except Exception:
            return False
        gt = data.get("drones", {}).get(str(self.drone_id))
        if not gt:
            return False
        new_pos = np.array(gt["pos"], dtype=np.float64)
        new_yaw = quat_to_yaw(gt["quat"])
        new_t = gt.get("t", time.time())
        if new_t > self._last_t and self._last_t > 0:
            dt = new_t - self._last_t
            if dt > 1e-3:
                # EMA velocity from position delta
                inst_vel = (new_pos - self._last_pos) / dt
                self._vel = 0.7 * self._vel + 0.3 * inst_vel
        self._last_pos = new_pos
        self._last_yaw = new_yaw
        self._last_t = new_t
        return True

    @property
    def position(self) -> np.ndarray:
        return self._last_pos.copy()

    @property
    def velocity(self) -> np.ndarray:
        return self._vel.copy()

    @property
    def yaw(self) -> float:
        return self._last_yaw

    @property
    def ts(self) -> float:
        return self._last_t

    def is_fresh(self, max_age_s: float = 2.0) -> bool:
        return (time.time() - self._last_t) < max_age_s if self._last_t > 0 else False
