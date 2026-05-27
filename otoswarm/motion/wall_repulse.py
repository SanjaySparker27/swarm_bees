"""Wall repulsion for axis-aligned bounded arena.

APF-style repulsion from world bounds. Drone stays inside `(±x_max, ±y_max)`.
Pure function — no state.
"""
from __future__ import annotations
import numpy as np


def wall_repulse_vel(pos: np.ndarray,
                     x_max: float = 14.0,
                     y_max: float = 14.0,
                     z_min: float = 0.5,
                     z_max: float = 15.0,
                     buffer_m: float = 3.0,
                     k_push: float = 4.0) -> np.ndarray:
    """Returns additive velocity push (ENU) when within buffer of any boundary.

    Inside the safe interior → zero. Near boundary → strong push back to center.
    Quadratic ramp inside the buffer band.
    """
    x, y, z = pos
    v = np.zeros(3)

    # X bounds
    if x > x_max - buffer_m:
        s = (x - (x_max - buffer_m)) / buffer_m
        v[0] -= k_push * s * s
    if x < -x_max + buffer_m:
        s = ((-x_max + buffer_m) - x) / buffer_m
        v[0] += k_push * s * s
    # Y bounds
    if y > y_max - buffer_m:
        s = (y - (y_max - buffer_m)) / buffer_m
        v[1] -= k_push * s * s
    if y < -y_max + buffer_m:
        s = ((-y_max + buffer_m) - y) / buffer_m
        v[1] += k_push * s * s
    # Z floor + ceiling
    if z < z_min + 0.5:
        v[2] += k_push * max(0, (z_min + 0.5 - z))
    if z > z_max - 1.0:
        v[2] -= k_push * max(0, (z - (z_max - 1.0)))
    return v
