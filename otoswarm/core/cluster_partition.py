"""K-medoids cluster partition for TLC-CBBA.

Partitions swarm into communication clusters to bound O(n²) message complexity.
"""
from __future__ import annotations
import numpy as np


def k_medoids(positions: np.ndarray, k: int, max_iter: int = 50) -> tuple[np.ndarray, np.ndarray]:
    """positions: (N,3) drone world poses. Returns (medoid_idx, labels)."""
    n = positions.shape[0]
    k = min(k, n)
    rng = np.random.default_rng(0)
    medoids = rng.choice(n, k, replace=False)
    for _ in range(max_iter):
        d = np.linalg.norm(positions[:, None, :] - positions[medoids][None, :, :], axis=2)
        labels = np.argmin(d, axis=1)
        new_medoids = medoids.copy()
        for c in range(k):
            members = np.where(labels == c)[0]
            if len(members) == 0:
                continue
            sub_d = np.linalg.norm(positions[members, None] - positions[members][None], axis=2)
            new_medoids[c] = members[np.argmin(sub_d.sum(axis=1))]
        if np.array_equal(new_medoids, medoids):
            break
        medoids = new_medoids
    return medoids, labels


def partition_swarm(drone_positions: dict[int, np.ndarray], cluster_size_max: int = 6) -> dict[int, int]:
    """Return dict: drone_id -> cluster_id."""
    ids = list(drone_positions.keys())
    pos = np.stack([drone_positions[i] for i in ids])
    k = max(1, len(ids) // cluster_size_max + (1 if len(ids) % cluster_size_max else 0))
    _, labels = k_medoids(pos, k)
    return {ids[i]: int(labels[i]) for i in range(len(ids))}
