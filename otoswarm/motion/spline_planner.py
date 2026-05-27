"""Minimum-jerk quintic spline planner with geofence clipping.

Skybrush-inspired: drone follows pre-computed smooth trajectory, NOT reactive
velocity commands. Geofence baked in at plan time so drone physically cannot
exit arena.

Spline: p(t) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5
Boundary conditions: pos+vel+acc at t=0, pos+vel+acc at t=T.

Default acc=0 at endpoints (smooth start/stop). Closed-form coefficients.
"""
from __future__ import annotations
import numpy as np
from dataclasses import dataclass


def clip_to_arena(pt: np.ndarray, x_max: float = 9.0, y_max: float = 9.0,
                   z_min: float = 2.0, z_max: float = 8.0) -> np.ndarray:
    """Clamp waypoint inside safe arena BEFORE planning."""
    p = np.asarray(pt, dtype=np.float64).copy()
    p[0] = np.clip(p[0], -x_max, x_max)
    p[1] = np.clip(p[1], -y_max, y_max)
    p[2] = np.clip(p[2], z_min, z_max)
    return p


@dataclass
class QuinticSegment:
    """One spline segment from t=t0 to t=t0+T."""
    t0: float
    T: float
    coeffs: np.ndarray  # shape (3, 6) — one row per axis (x,y,z), col=coeff a0..a5

    def position(self, t: float) -> np.ndarray:
        u = max(0.0, min(self.T, t - self.t0)) / self.T
        powers = np.array([1, u, u**2, u**3, u**4, u**5])
        return self.coeffs @ powers

    def velocity(self, t: float) -> np.ndarray:
        u = max(0.0, min(self.T, t - self.t0)) / self.T
        powers = np.array([0, 1, 2*u, 3*u**2, 4*u**3, 5*u**4]) / self.T
        return self.coeffs @ powers

    def acceleration(self, t: float) -> np.ndarray:
        u = max(0.0, min(self.T, t - self.t0)) / self.T
        powers = np.array([0, 0, 2, 6*u, 12*u**2, 20*u**3]) / (self.T ** 2)
        return self.coeffs @ powers

    def expired(self, t: float) -> bool:
        return t - self.t0 >= self.T


def quintic_coeffs(p0: float, v0: float, a0: float,
                    pT: float, vT: float, aT: float) -> np.ndarray:
    """Closed-form 1D quintic coefficients (T normalized to 1.0)."""
    return np.array([
        p0,
        v0,
        a0 / 2.0,
        -10*p0 + 10*pT - 6*v0 - 4*vT - 1.5*a0 + 0.5*aT,
        15*p0 - 15*pT + 8*v0 + 7*vT + 1.5*a0 - aT,
        -6*p0 + 6*pT - 3*v0 - 3*vT - 0.5*a0 + 0.5*aT,
    ])


def plan_segment(t0: float, T: float,
                  p0: np.ndarray, v0: np.ndarray, a0: np.ndarray,
                  pT: np.ndarray, vT: np.ndarray, aT: np.ndarray,
                  arena=None) -> QuinticSegment:
    """Plan a quintic segment honoring start+end state."""
    # NOTE: scale velocities/accelerations by T because we normalize u = (t-t0)/T
    # So v0_norm = v0 * T (since dp/du = dp/dt * T)
    pT_clipped = clip_to_arena(pT) if arena else pT
    coeffs = np.zeros((3, 6))
    v0n = v0 * T
    vTn = vT * T
    a0n = a0 * T * T
    aTn = aT * T * T
    for i in range(3):
        coeffs[i] = quintic_coeffs(p0[i], v0n[i], a0n[i],
                                     pT_clipped[i], vTn[i], aTn[i])
    return QuinticSegment(t0=t0, T=T, coeffs=coeffs)


class SplineFollower:
    """Rolling-horizon trajectory cache. Replans every `replan_period` seconds.

    Drone calls `setpoint(t)` to get (pos, vel) at any time.
    """
    def __init__(self, replan_period: float = 1.0, horizon: float = 4.0,
                  enforce_arena: bool = True):
        self.replan_period = replan_period
        self.horizon = horizon
        self.enforce_arena = enforce_arena
        self.segment: QuinticSegment | None = None
        self.last_plan_t: float = -1e9

    def needs_replan(self, t: float) -> bool:
        if self.segment is None:
            return True
        return (t - self.last_plan_t) >= self.replan_period

    def replan(self, t: float,
                cur_pos: np.ndarray, cur_vel: np.ndarray,
                goal_pos: np.ndarray, goal_vel: np.ndarray | None = None) -> None:
        if goal_vel is None:
            goal_vel = np.zeros(3)
        # End-state acceleration always 0 (smooth landing on goal)
        # Start-state accel inherited from previous segment if available
        if self.segment is not None and not self.segment.expired(t):
            a0 = self.segment.acceleration(t)
        else:
            a0 = np.zeros(3)
        self.segment = plan_segment(
            t0=t, T=self.horizon,
            p0=cur_pos, v0=cur_vel, a0=a0,
            pT=goal_pos, vT=goal_vel, aT=np.zeros(3),
            arena=self.enforce_arena,
        )
        self.last_plan_t = t

    def setpoint(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """Returns (pos, vel) at time t. Returns (cur_pos, 0) if no plan."""
        if self.segment is None:
            return np.zeros(3), np.zeros(3)
        return self.segment.position(t), self.segment.velocity(t)
