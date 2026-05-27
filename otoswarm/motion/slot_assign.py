"""Hungarian-like nearest-slot assignment.

Given N drone positions and N slot positions, return assignment so each drone
goes to its closest slot without two drones picking same slot.

Simple greedy: for each drone (sorted by id for determinism), pick nearest
unused slot. Not optimal but deterministic + collision-light.
"""
from __future__ import annotations
import numpy as np


def assign_slots(drone_positions: dict[int, np.ndarray],
                  slot_positions: list[np.ndarray]) -> dict[int, int]:
    """Return drone_id -> slot_index.

    Greedy nearest-neighbor: drones in sorted-id order pick closest free slot.
    Deterministic — same input always yields same assignment (so each tick
    drones stay locked to their slot, no thrashing).
    """
    ids = sorted(drone_positions.keys())
    n = len(ids)
    n_slots = len(slot_positions)
    if n_slots == 0:
        return {did: 0 for did in ids}
    used = set()
    out = {}
    # For each drone, pick closest unused slot
    for did in ids:
        pos = np.asarray(drone_positions[did])
        best_idx = -1
        best_d = float('inf')
        for si in range(n_slots):
            if si in used:
                continue
            sp = np.asarray(slot_positions[si])
            d = float(np.linalg.norm(pos - sp))
            if d < best_d:
                best_d = d
                best_idx = si
        if best_idx >= 0:
            out[did] = best_idx
            used.add(best_idx)
        else:
            out[did] = did % n_slots
    return out
