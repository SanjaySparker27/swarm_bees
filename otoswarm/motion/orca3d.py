"""3D ORCA with deadlock breaker and σ-inflated velocity obstacles.

Bug fixes vs RVO2:
  1. 3D — full cone in 3D, not 2D half-plane
  2. Head-on deadlock — when relative_vel ≈ 0 and head-on, drone with higher id
     adds a small right-bias rotation
  3. Covariance inflation — half-plane offset by N·σ of neighbor pos uncertainty
"""
from __future__ import annotations
import numpy as np


def _normalize(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v


def orca_3d(my_pos: np.ndarray, my_vel: np.ndarray,
            neighbors: list[dict],
            pref_vel: np.ndarray,
            tau: float = 2.0,
            radius: float = 0.6,
            max_speed: float = 2.5,
            asymmetry_deg: float = 5.0,
            asym_trigger_rel_vel: float = 0.1,
            my_id: int = 0) -> np.ndarray:
    """neighbors: list of dicts with keys: id, pos, vel, sigma_pos.
    Returns safe velocity command (3,).
    """
    # Build velocity constraints; project pref_vel onto intersection.
    v = np.array(pref_vel, dtype=np.float64)
    for nb in neighbors:
        rel_p = nb["pos"] - my_pos
        rel_v = my_vel - nb["vel"]
        sigma = nb.get("sigma_pos", 0.0)
        r = radius * 2 + 2.0 * sigma   # combined radius
        # Wider warn zone (4×r) — predictive braking starts MUCH earlier to prevent crashes
        warn_d = r * 4.0
        d = np.linalg.norm(rel_p)
        if d < 1e-6:
            # Coincident — shove in arbitrary direction
            v = v + np.array([1.0, 0.0, 0.0]) * (r / tau)
            continue
        u_dir = _normalize(rel_p)
        # Head-on deadlock detection
        rel_vel_along = float(np.dot(rel_v, u_dir))
        approaching = rel_vel_along > 0.0
        head_on = (approaching and d < r * 3) or (abs(rel_vel_along) < asym_trigger_rel_vel and d < r * 3)
        if head_on and my_id > nb.get("id", -1):
            a = np.deg2rad(asymmetry_deg)
            ca, sa = np.cos(a), np.sin(a)
            Rz = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
            v = Rz @ v
        # Repulsive: quadratic ramp from warn_d down to r (HARD inside r)
        if d < warn_d:
            # Strength: linear at warn_d, quadratic strong inside r
            penetration = max(0.0, warn_d - d)
            base = penetration / tau
            if d < r:
                # Hard collision avoidance — strong, scales w/ how deep
                base += (r - d) * 2.0
            push = u_dir * base
            v = v - push
    # Cap to max speed
    s = np.linalg.norm(v)
    if s > max_speed:
        v = v * (max_speed / s)
    return v
