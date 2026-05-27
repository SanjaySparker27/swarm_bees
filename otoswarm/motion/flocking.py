"""Adaptive Vásárhelyi flocking.

Bug fixes vs original:
  - Speed-adaptive gains: k_sep / (1 + v_avg)
  - Time-decayed neighbor weight: w = exp(-dt/tau)
"""
from __future__ import annotations
import time
import numpy as np


class AdaptiveFlocker:
    def __init__(self, k_sep: float = 1.5, k_align: float = 1.0, k_coh: float = 0.8,
                 tau_s: float = 0.5, sep_radius: float = 1.5, neigh_radius: float = 6.0):
        self.k_sep_0 = k_sep
        self.k_align_0 = k_align
        self.k_coh_0 = k_coh
        self.tau = tau_s
        self.sep_r = sep_radius
        self.neigh_r = neigh_radius

    def cmd(self, my_pos: np.ndarray, my_vel: np.ndarray,
            neighbors: list[dict], now: float | None = None) -> np.ndarray:
        """neighbors: list of {id, pos, vel, last_ts}. Returns acceleration command."""
        now = now or time.time()
        v_avg = float(np.linalg.norm(my_vel))
        scale = 1.0 / (1.0 + v_avg)
        k_sep = self.k_sep_0 * scale
        k_align = self.k_align_0 * scale
        k_coh = self.k_coh_0 * scale

        sep = np.zeros(3)
        align = np.zeros(3)
        coh = np.zeros(3)
        n_align = 0
        n_coh = 0
        for nb in neighbors:
            d_vec = nb["pos"] - my_pos
            d = np.linalg.norm(d_vec)
            if d > self.neigh_r:
                continue
            w = np.exp(-(now - nb.get("last_ts", now)) / self.tau)
            if d < self.sep_r and d > 1e-6:
                sep -= w * d_vec / (d * d)
            align += w * nb["vel"]
            coh += w * nb["pos"]
            n_align += 1
            n_coh += 1
        if n_align > 0:
            align = align / n_align - my_vel
        if n_coh > 0:
            coh = coh / n_coh - my_pos
        return k_sep * sep + k_align * align + k_coh * coh
