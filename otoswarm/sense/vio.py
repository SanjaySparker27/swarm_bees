"""Mono-VIO bridge.

Stub: wraps an external VIO (OpenVINS / ORB-SLAM3) or runs a minimal
homebrew ORB+IMU integrator. Mono depth from MonoDepth provides scale prior.

Bug fix vs raw monocular VO:
  - Scale locked by ground-plane anchor (boot hover at known altitude)
  - Scale re-locked at every loop closure (frame_solver edge)
"""
from __future__ import annotations
import numpy as np


class MonoVIO:
    def __init__(self, cam_K: np.ndarray):
        self.K = cam_K
        self.pose = np.eye(4)            # T_world_body
        self.vel = np.zeros(3)
        self.cov = np.eye(6) * 0.01      # pos+rot covariance proxy
        self._initialized = False

    def init_from_hover(self, altitude_m: float) -> None:
        self.pose[2, 3] = altitude_m
        self._initialized = True

    def update_imu(self, accel: np.ndarray, gyro: np.ndarray, dt: float) -> None:
        # Trivial dead-reckoning. Replace with EKF/MSCKF.
        R = self.pose[:3, :3]
        a_world = R @ accel - np.array([0, 0, 9.81])
        self.vel += a_world * dt
        self.pose[:3, 3] += self.vel * dt
        self.cov += np.eye(6) * 0.001 * dt

    def update_image(self, bgr: np.ndarray, depth: np.ndarray | None) -> None:
        # Stub feature tracker would go here.
        # On every keyframe, reset cov growth.
        self.cov *= 0.95

    def relock_scale(self, scale_factor: float) -> None:
        self.pose[:3, 3] *= scale_factor
        self.vel *= scale_factor

    @property
    def cov_trace(self) -> float:
        return float(np.trace(self.cov))

    @property
    def position(self) -> np.ndarray:
        return self.pose[:3, 3].copy()

    @property
    def yaw(self) -> float:
        R = self.pose[:3, :3]
        return float(np.arctan2(R[1, 0], R[0, 0]))
