"""Chase formations for Team A.

Each member computes its slot position in target's body frame, then
transforms to world frame using target's pose and yaw.

Supported:
  - trailing_diamond: 4-drone chase diamond
  - v:               V-shape behind target
  - line:            single file behind target
  - encircle:        ring around target
"""
from __future__ import annotations
import numpy as np


def yaw_to_R(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def slot_position(formation_type: str,
                  member_id: int,
                  target_pos: np.ndarray,
                  target_yaw: float,
                  formation_cfg: dict,
                  member_index: int | None = None,
                  total_members: int = 4) -> np.ndarray:
    """Return world-frame target position for this team member's slot.

    member_index: ordering within Team A (0..N-1). If None, derived from
                  member_id position in formation_cfg keys.
    """
    if formation_type == "encircle":
        idx = member_index if member_index is not None else member_id
        n = total_members
        radius = formation_cfg["encircle"]["radius_m"]
        z_off = formation_cfg["encircle"]["altitude_offset_m"]
        theta = 2 * np.pi * idx / n
        local = np.array([radius * np.cos(theta), radius * np.sin(theta), z_off])
    else:
        slots = formation_cfg.get(formation_type, {})
        # Resolve slot key — config may use str or int
        key = member_id if member_id in slots else str(member_id)
        if key not in slots:
            # Fallback by index
            keys = sorted(slots.keys(), key=lambda x: int(x) if str(x).isdigit() else 0)
            mi = member_index if member_index is not None else 0
            if mi >= len(keys):
                return target_pos.copy()
            key = keys[mi]
        local = np.array(slots[key], dtype=np.float64)

    R = yaw_to_R(target_yaw)
    world = target_pos + R @ local
    return world


def formation_health(team_positions: dict[int, np.ndarray],
                      target_pos: np.ndarray,
                      target_yaw: float,
                      formation_type: str,
                      formation_cfg: dict) -> dict:
    """Compute formation error metrics."""
    errs = {}
    for i, (mid, pos) in enumerate(sorted(team_positions.items())):
        slot = slot_position(formation_type, mid, target_pos, target_yaw,
                              formation_cfg, member_index=i,
                              total_members=len(team_positions))
        errs[mid] = float(np.linalg.norm(pos - slot))
    return {
        "per_drone_err_m": errs,
        "mean_err_m": float(np.mean(list(errs.values()))) if errs else 0.0,
        "max_err_m": float(np.max(list(errs.values()))) if errs else 0.0,
    }
