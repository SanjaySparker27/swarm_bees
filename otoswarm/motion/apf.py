"""APF goal-attract with tangent escape.

Bug fix vs APF: local minima → rotating tangent escape when ‖∇U‖ < ε for >stall_t.
"""
from __future__ import annotations
import time
import numpy as np


class APFGoal:
    def __init__(self, k_attract: float = 1.0, goal_region_m: float = 0.6,
                 grad_eps: float = 0.05, stall_timeout: float = 2.0,
                 rot_dps: float = 30.0):
        self.k = k_attract
        self.goal_r = goal_region_m
        self.grad_eps = grad_eps
        self.stall_t = stall_timeout
        self.rot_dps = rot_dps
        self._stall_since: float | None = None
        self._escape_angle = 0.0

    def force(self, my_pos: np.ndarray, goal: np.ndarray,
              now: float | None = None) -> np.ndarray:
        now = now or time.time()
        d_vec = goal - my_pos
        d = np.linalg.norm(d_vec)
        if d < self.goal_r:
            return np.zeros(3)
        f = self.k * d_vec / max(d, 1e-6)
        # Detect stall (low gradient sustained)
        if np.linalg.norm(f) < self.grad_eps:
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since > self.stall_t:
                # Rotate tangent (in XY plane)
                self._escape_angle += np.deg2rad(self.rot_dps) * 0.05
                ca, sa = np.cos(self._escape_angle), np.sin(self._escape_angle)
                tangent = np.array([-d_vec[1], d_vec[0], 0])
                tangent = tangent / (np.linalg.norm(tangent) + 1e-6)
                f = f + 0.5 * tangent
        else:
            self._stall_since = None
            self._escape_angle = 0.0
        return f
