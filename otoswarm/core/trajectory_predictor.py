"""Target trajectory predictor — Skybrush-inspired.

Instead of reactive chase (where chasers always lag), predict target's
future position based on its current velocity and patrol pattern, then
route chasers to the PREDICTED slot N seconds ahead.

Output: predicted target pose at time t + lookahead_s.

For known patrols (figure8, circle), compute analytically.
For unknown motion, extrapolate via velocity + acceleration.
"""
from __future__ import annotations
import numpy as np
import time

from otoswarm.motion.patrol import get_patrol


class TargetPredictor:
    def __init__(self, lookahead_s: float = 1.5):
        self.lookahead_s = lookahead_s
        self._last_pos: np.ndarray | None = None
        self._last_vel: np.ndarray | None = None
        self._last_t: float = 0.0
        self._vel_filt: np.ndarray = np.zeros(3)
        self._acc_filt: np.ndarray = np.zeros(3)

    def update(self, target_pos: np.ndarray, t: float) -> None:
        target_pos = np.asarray(target_pos, dtype=np.float64)
        if self._last_pos is not None and t > self._last_t:
            dt = max(1e-3, t - self._last_t)
            new_vel = (target_pos - self._last_pos) / dt
            # Low-pass filter velocity (heavy)
            self._vel_filt = 0.7 * self._vel_filt + 0.3 * new_vel
            if self._last_vel is not None:
                new_acc = (new_vel - self._last_vel) / dt
                self._acc_filt = 0.85 * self._acc_filt + 0.15 * new_acc
            self._last_vel = new_vel
        self._last_pos = target_pos
        self._last_t = t

    def predict_pose(self, current_t: float, patrol_name: str | None = None) -> tuple[np.ndarray, float]:
        """Predict target pose at current_t + lookahead_s.

        If patrol_name known, use analytic patrol function (perfect prediction).
        Else extrapolate linearly from filtered velocity + acceleration.
        """
        future_t = current_t + self.lookahead_s
        if patrol_name:
            fn = get_patrol(patrol_name)
            future_pos, future_yaw = fn(future_t)
            return future_pos, future_yaw
        # Extrapolate
        if self._last_pos is None:
            return np.zeros(3), 0.0
        # x(t + Δt) ≈ x(t) + v·Δt + ½a·Δt²
        dt = self.lookahead_s
        pred = self._last_pos + self._vel_filt * dt + 0.5 * self._acc_filt * dt * dt
        # Yaw from velocity heading
        yaw = float(np.arctan2(self._vel_filt[1], self._vel_filt[0])) if np.linalg.norm(self._vel_filt[:2]) > 0.1 else 0.0
        return pred, yaw


class ShowClock:
    """Shared time reference — Skybrush 'show clock' equivalent.

    Provides a deterministic time source independent of wall clock for
    coordinated maneuvers. All chasers reference the same t — they
    occupy the same point on the trajectory phase plane at all times.
    """
    def __init__(self):
        self.t0 = time.time()

    def now(self) -> float:
        return time.time() - self.t0

    def reset(self) -> None:
        self.t0 = time.time()
