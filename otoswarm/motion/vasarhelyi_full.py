"""Full Vásárhelyi flocking (CoFlyers-inspired).

Vásárhelyi et al. Nature Machine Intelligence 2018 — flocking with smooth
velocity alignment + repulsion + viscous friction.

Three components:
  1. **Repulsion** — short-range (within `r_rep`) push away from peers
  2. **Velocity alignment** — match neighbor avg velocity within `r_align`
     with smooth slip rule (1 - r/r_align)
  3. **Viscous friction** — damps relative velocity differences
"""
from __future__ import annotations
import numpy as np


def vasarhelyi_acc(my_pos: np.ndarray, my_vel: np.ndarray,
                    neighbors: list[dict],
                    r_rep: float = 1.5,
                    r_align: float = 6.0,
                    p_rep: float = 3.0,
                    p_align: float = 0.8,
                    p_visc: float = 0.5,
                    v_max: float = 4.0) -> np.ndarray:
    """Returns acceleration vector. Drone integrates outside."""
    acc = np.zeros(3)
    n = len(neighbors)
    if n == 0:
        return acc

    align_sum = np.zeros(3)
    align_count = 0

    for nb in neighbors:
        rel_p = nb["pos"] - my_pos
        d = float(np.linalg.norm(rel_p))
        if d < 1e-6:
            continue
        u = rel_p / d
        rel_v = nb.get("vel", np.zeros(3)) - my_vel

        # 1. Repulsion — quadratic ramp inside r_rep
        if d < r_rep:
            mag = p_rep * (r_rep - d) / r_rep
            acc -= u * mag * v_max

        # 2. Velocity alignment within r_align — slip rule
        if d < r_align:
            slip = max(0.0, 1.0 - d / r_align)
            align_sum += nb.get("vel", np.zeros(3)) * slip
            align_count += slip

        # 3. Viscous friction — damp relative velocity, especially when close
        if d < r_align:
            damp_strength = p_visc * max(0.0, 1.0 - d / r_align)
            acc += rel_v * damp_strength

    if align_count > 0.01:
        target_vel = align_sum / align_count
        acc += p_align * (target_vel - my_vel)

    # Cap acceleration magnitude
    a_mag = float(np.linalg.norm(acc))
    if a_mag > v_max * 2:
        acc *= (v_max * 2) / a_mag
    return acc
