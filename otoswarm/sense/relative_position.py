"""Relative positioning fallback (DroneNet-inspired).

When GPS / gz truth unavailable, drones can still maintain formation by
observing relative bearings + ranges to peers (visual or RF). Each drone
holds its own local frame; peer poses are tracked as [n, r, φ, θ]:

  n = peer drone id
  r = range (meters)
  φ = bearing angle in horizontal plane (rad)
  θ = elevation angle (rad)

Provides 3D peer position estimate without global frame:
  peer_pos = self_pos + r * (cos(φ)*cos(θ), sin(φ)*cos(θ), sin(θ))

Usable inside ORCA when gz pose stale + GPS denied.
"""
from __future__ import annotations
import numpy as np


def from_observation(self_pos: np.ndarray, r: float, phi: float, theta: float) -> np.ndarray:
    """Convert [r, φ, θ] observation to peer position in self's local frame."""
    return self_pos + np.array([
        r * np.cos(phi) * np.cos(theta),
        r * np.sin(phi) * np.cos(theta),
        r * np.sin(theta),
    ])


def to_observation(self_pos: np.ndarray, peer_pos: np.ndarray) -> tuple[float, float, float]:
    """Convert peer position → [r, φ, θ] observation."""
    rel = peer_pos - self_pos
    r = float(np.linalg.norm(rel))
    if r < 1e-6:
        return 0.0, 0.0, 0.0
    phi = float(np.arctan2(rel[1], rel[0]))
    theta = float(np.arcsin(rel[2] / r))
    return r, phi, theta


class RelativePositionMap:
    """Hold last-seen relative observations per peer with timestamps."""

    def __init__(self, max_age_s: float = 2.0):
        self.max_age = max_age_s
        self._obs: dict[int, tuple[float, float, float, float]] = {}  # id -> (r, phi, theta, t)

    def update(self, peer_id: int, r: float, phi: float, theta: float, t: float) -> None:
        self._obs[peer_id] = (r, phi, theta, t)

    def estimate_peer_pos(self, peer_id: int, self_pos: np.ndarray, now: float) -> np.ndarray | None:
        ent = self._obs.get(peer_id)
        if ent is None:
            return None
        r, phi, theta, t = ent
        if now - t > self.max_age:
            return None
        return from_observation(self_pos, r, phi, theta)

    def all_estimates(self, self_pos: np.ndarray, now: float) -> dict[int, np.ndarray]:
        out = {}
        for pid in self._obs:
            est = self.estimate_peer_pos(pid, self_pos, now)
            if est is not None:
                out[pid] = est
        return out
