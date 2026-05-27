"""Streaming Byzantine pose filter.

Continuous per-axis median + N-sigma rejection on incoming peer pose stream.
Bug fixed: SwarmRaft does discrete vote only; this filters continuous VIO stream.
"""
from __future__ import annotations
from collections import deque
import numpy as np


class StreamingByzantineFilter:
    def __init__(self, window: int = 7, sigma: float = 3.0, min_peers: int = 3):
        self.window = window
        self.sigma = sigma
        self.min_peers = min_peers
        self._buf: dict[int, deque] = {}   # peer_id -> deque of pose (x,y,z,yaw)

    def update(self, peer_id: int, pose: np.ndarray) -> None:
        b = self._buf.setdefault(peer_id, deque(maxlen=self.window))
        b.append(np.asarray(pose, dtype=np.float64))

    def is_consistent(self, peer_id: int, pose: np.ndarray) -> bool:
        """Return True if pose is within N-sigma of swarm median."""
        if len(self._buf) < self.min_peers:
            return True
        recent = np.stack([np.mean(b, axis=0) for b in self._buf.values() if len(b) > 0])
        if recent.shape[0] < self.min_peers:
            return True
        med = np.median(recent, axis=0)
        mad = np.median(np.abs(recent - med), axis=0)
        sigma_est = np.maximum(1.4826 * mad, 0.1)   # floor σ to avoid over-tight gate
        z = np.abs(np.asarray(pose) - med) / sigma_est
        return bool(np.all(z < self.sigma))

    def filtered_peer_ids(self, candidate_poses: dict[int, np.ndarray]) -> set[int]:
        """Return ids whose pose passes filter."""
        ok = set()
        for pid, p in candidate_poses.items():
            if self.is_consistent(pid, p):
                ok.add(pid)
        return ok
