"""Choreographer determinism + slot-uniqueness tests."""
import numpy as np
from otoswarm.core.swarm_choreographer import SwarmChoreographer, formation_slots, clip_arena


def test_deterministic_same_inputs_same_plan():
    """Two drones with same inputs → same slot assignments."""
    chor = SwarmChoreographer()
    positions = {0: np.array([-3.0, -3.0, 3.0]),
                 1: np.array([-3.0, 3.0, 3.0]),
                 2: np.array([3.0, -3.0, 3.0]),
                 3: np.array([3.0, 3.0, 3.0])}
    target = np.array([0.0, 0.0, 5.0])
    p0 = chor.plan(my_id=0, team_ids=[0, 1, 2, 3],
                    drone_positions=positions, target_pos=target)
    p1 = chor.plan(my_id=1, team_ids=[0, 1, 2, 3],
                    drone_positions=positions, target_pos=target)
    # Both drones see SAME assignment table
    assert p0["assignment"] == p1["assignment"]
    # Different slot indices for different drones
    assert p0["slot_idx"] != p1["slot_idx"]


def test_all_slots_unique():
    chor = SwarmChoreographer()
    positions = {0: np.array([-3.0, -3.0, 3.0]),
                 1: np.array([-3.0, 3.0, 3.0]),
                 2: np.array([3.0, -3.0, 3.0]),
                 3: np.array([3.0, 3.0, 3.0])}
    target = np.array([0.0, 0.0, 5.0])
    seen = set()
    for did in [0, 1, 2, 3]:
        p = chor.plan(my_id=did, team_ids=[0, 1, 2, 3],
                       drone_positions=positions, target_pos=target)
        seen.add(p["slot_idx"])
    assert len(seen) == 4, f"slot indices not unique: {seen}"


def test_slots_inside_arena():
    """Formation slots must be inside arena (clip enforced)."""
    chor = SwarmChoreographer(radius=20.0)  # huge radius → should clip
    positions = {0: np.zeros(3), 1: np.zeros(3), 2: np.zeros(3), 3: np.zeros(3)}
    target = np.array([8.0, 8.0, 5.0])
    p = chor.plan(my_id=0, team_ids=[0, 1, 2, 3],
                   drone_positions=positions, target_pos=target)
    for s in p["all_slots"]:
        assert abs(s[0]) <= 9.0 and abs(s[1]) <= 9.0
        assert 2.0 <= s[2] <= 9.0


def test_z_stagger_per_slot():
    """Each slot must have distinct z to prevent horizontal collisions."""
    slots = formation_slots("encircle", 4, np.array([0, 0, 5]),
                              z_base=4.0, z_stagger=1.5)
    zs = sorted(s[2] for s in slots)
    # All distinct + 1.5m apart
    for i in range(1, len(zs)):
        assert zs[i] - zs[i - 1] >= 1.4


def test_clip_arena():
    p = clip_arena(np.array([100.0, -50.0, 999.0]))
    assert p[0] == 9.0 and p[1] == -9.0 and p[2] == 9.0
    p2 = clip_arena(np.array([5.0, 5.0, 5.0]))
    assert (p2 == np.array([5.0, 5.0, 5.0])).all()


def test_target_velocity_predict():
    """Future target shifted by velocity*lookahead."""
    chor = SwarmChoreographer(lookahead_s=2.0)
    positions = {0: np.zeros(3), 1: np.zeros(3), 2: np.zeros(3), 3: np.zeros(3)}
    target = np.array([0.0, 0.0, 5.0])
    vel = np.array([1.0, 0.0, 0.0])  # moving +x at 1m/s
    p = chor.plan(my_id=0, team_ids=[0, 1, 2, 3],
                   drone_positions=positions,
                   target_pos=target, target_vel=vel)
    # Predicted target should be at x=2 (1m/s * 2s lookahead)
    assert abs(p["target_predicted"][0] - 2.0) < 0.01


def test_formation_types():
    """All formation types produce N slots."""
    for f in ["encircle", "v", "line", "trail", "diamond"]:
        slots = formation_slots(f, 4, np.array([0, 0, 5]))
        assert len(slots) == 4, f"{f} produced {len(slots)} slots"


def test_missing_drone_fallback():
    """Hungarian misses drone → deterministic id-sorted fallback."""
    chor = SwarmChoreographer()
    # Only 2 of 4 known
    positions = {0: np.array([-3.0, 0, 3.0]),
                 2: np.array([3.0, 0, 3.0])}
    p3 = chor.plan(my_id=3, team_ids=[0, 1, 2, 3],
                    drone_positions=positions, target_pos=np.zeros(3))
    # d3 should get slot 3 in sorted order
    assert p3["slot_idx"] == 3
