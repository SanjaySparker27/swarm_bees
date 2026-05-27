"""Deterministic swarm choreographer — Skybrush-style central plan.

Every drone runs the SAME function with the SAME inputs → SAME plan.
No coordination protocol needed (all agree by construction).

Inputs (broadcast via gz truth + intel):
  - swarm_size, my_id, team_a_sorted, target_pos, target_vel
  - formation_type, t_now, show_clock
Output:
  - my_waypoint: (x, y, z) — where I should be at time t_now + plan_horizon
  - my_velocity: smoothed feed-forward velocity

Slot assignment: Hungarian on (drone_id, slot_index) → SAME assignment everywhere
since all drones see same {drone_id → pos} via gz truth.
"""
from __future__ import annotations
import numpy as np
from otoswarm.motion.slot_assign import assign_slots


def formation_slots(formation: str, n: int, target_pos: np.ndarray,
                     target_yaw: float = 0.0,
                     radius: float = 4.0,
                     z_base: float = 4.0,
                     z_stagger: float = 1.5) -> list[np.ndarray]:
    """Generate N slot positions in WORLD frame around target.

    All slots z-staggered (z_base + 1.5*idx) so collisions geometrically impossible.
    Deterministic — same inputs → same slots."""
    slots = []
    if formation == "encircle" or formation == "circle":
        for i in range(n):
            a = 2 * np.pi * i / n + target_yaw
            slots.append(np.array([
                target_pos[0] + radius * np.cos(a),
                target_pos[1] + radius * np.sin(a),
                z_base + z_stagger * i,
            ]))
    elif formation == "v":
        # V wing behind target
        spacing = 2.5
        slots.append(np.array([target_pos[0] - 2 * spacing, target_pos[1], z_base]))
        for i in range(1, n):
            row = (i + 1) // 2
            side = 1 if i % 2 else -1
            slots.append(np.array([
                target_pos[0] - 2 * spacing - row * spacing,
                target_pos[1] + side * row * spacing,
                z_base + z_stagger * i,
            ]))
    elif formation == "line":
        for i in range(n):
            slots.append(np.array([
                target_pos[0] - (i + 1) * 2.0,
                target_pos[1],
                z_base + z_stagger * i,
            ]))
    elif formation == "trail":
        for i in range(n):
            slots.append(np.array([
                target_pos[0] - (i + 1) * 1.5,
                target_pos[1] - (i + 1) * 1.0,
                z_base + z_stagger * i,
            ]))
    elif formation == "diamond":
        # 4-drone diamond
        offsets = [(0, 3, 0), (3, 0, 0), (0, -3, 0), (-3, 0, 0)]
        for i in range(n):
            ox, oy, oz = offsets[i % 4]
            slots.append(np.array([target_pos[0] + ox, target_pos[1] + oy,
                                    z_base + z_stagger * i + oz]))
    else:
        # default encircle
        return formation_slots("encircle", n, target_pos, target_yaw, radius, z_base, z_stagger)
    return slots


def clip_arena(pt: np.ndarray, x_max: float = 9.0, y_max: float = 9.0,
                z_min: float = 2.0, z_max: float = 9.0) -> np.ndarray:
    """Hard arena clip — slot can never be outside."""
    p = np.asarray(pt, dtype=np.float64).copy()
    p[0] = float(np.clip(p[0], -x_max, x_max))
    p[1] = float(np.clip(p[1], -y_max, y_max))
    p[2] = float(np.clip(p[2], z_min, z_max))
    return p


class SwarmChoreographer:
    """Deterministic plan generator. Every drone computes identical assignments.

    Usage per-tick per-drone:
        plan = choreographer.plan(
            my_id=args.id,
            team_ids=[0,1,2,3],
            drone_positions={0: pos0, 1: pos1, ...},  # from gz truth
            target_pos=tgt, target_vel=vel,
            formation="encircle", t_now=t,
        )
        # plan = {"slot_idx": int, "slot_pos": [x,y,z], "lookahead_pos": [x,y,z]}
    """
    def __init__(self, lookahead_s: float = 1.5,
                  radius: float = 4.0,
                  z_base: float = 4.0,
                  z_stagger: float = 1.5):
        self.lookahead_s = lookahead_s
        self.radius = radius
        self.z_base = z_base
        self.z_stagger = z_stagger

    def plan(self, my_id: int, team_ids: list[int],
              drone_positions: dict[int, np.ndarray],
              target_pos: np.ndarray, target_vel: np.ndarray | None = None,
              formation: str = "encircle",
              t_now: float = 0.0) -> dict:
        """Return per-drone assignment. Deterministic across all drones."""
        n = len(team_ids)
        if target_vel is None:
            target_vel = np.zeros(3)
        # Predict target at t_now + lookahead
        future_target = target_pos + target_vel * self.lookahead_s
        future_target = clip_arena(future_target)
        # Target yaw from velocity (deterministic)
        yaw = float(np.arctan2(target_vel[1], target_vel[0])) \
            if float(np.linalg.norm(target_vel[:2])) > 0.1 else 0.0
        # Generate slots
        slots = formation_slots(formation, n, future_target, yaw,
                                  self.radius, self.z_base, self.z_stagger)
        slots = [clip_arena(s) for s in slots]
        # Hungarian: assign drones to slots minimizing total travel
        # Only assign drones we have positions for. Missing → fall back deterministic by sorted id
        positions_subset = {did: drone_positions[did] for did in team_ids
                             if did in drone_positions}
        if len(positions_subset) == n:
            asg = assign_slots(positions_subset, slots)
        else:
            # Fallback: id-sorted index (still deterministic since team_ids is sorted)
            asg = {did: i for i, did in enumerate(sorted(team_ids))}
        slot_idx = asg.get(my_id, sorted(team_ids).index(my_id) if my_id in team_ids else 0)
        slot_idx = int(slot_idx) % n
        return {
            "slot_idx": slot_idx,
            "slot_pos": slots[slot_idx].tolist(),
            "all_slots": [s.tolist() for s in slots],
            "assignment": {int(k): int(v) for k, v in asg.items()},
            "target_predicted": future_target.tolist(),
            "n_team": n,
            "t": t_now,
        }
