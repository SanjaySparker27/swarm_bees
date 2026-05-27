"""Routa-inspired lane state machine tests."""
import numpy as np
from otoswarm.core.swarm_lanes import Lane, LaneTracker, Gate, TRANSITIONS


def test_initial_lane_spawn():
    t = LaneTracker(drone_id=99)
    assert t.lane == Lane.SPAWN


def test_valid_transition_accepted():
    t = LaneTracker(drone_id=99)
    ok = t.transition(Lane.PREFLIGHT, evidence={"px4_ok": True}, reason="test")
    assert ok
    assert t.lane == Lane.PREFLIGHT


def test_invalid_transition_rejected():
    t = LaneTracker(drone_id=99)
    # SPAWN → CRUISE not allowed (must go through PREFLIGHT, ARMED, TAKEOFF first)
    ok = t.transition(Lane.CRUISE)
    assert not ok
    assert t.lane == Lane.SPAWN


def test_full_takeoff_chain():
    t = LaneTracker(drone_id=99)
    assert t.transition(Lane.PREFLIGHT)
    assert t.transition(Lane.ARMED)
    assert t.transition(Lane.TAKEOFF)
    assert t.transition(Lane.CRUISE)
    assert t.transition(Lane.MISSION)
    assert t.lane == Lane.MISSION


def test_gate_preflight_requires_both():
    ok, ev = Gate.preflight_ok({"px4_ok": True}, gz_pose_fresh=False)
    assert not ok
    ok, ev = Gate.preflight_ok({"px4_ok": True}, gz_pose_fresh=True)
    assert ok
    assert ev["px4_heartbeat"]


def test_gate_recover_outside():
    ok, ev = Gate.needs_recover(np.array([15.0, 0.0, 5.0]), arena_max=14.5)
    assert ok
    assert ev["outside"]


def test_gate_recover_too_low():
    ok, ev = Gate.needs_recover(np.array([0.0, 0.0, 0.1]))
    assert ok
    assert ev["too_low"]


def test_gate_landed():
    ok, ev = Gate.landed(altitude_m=0.1)
    assert ok
    ok, ev = Gate.landed(altitude_m=5.0)
    assert not ok


def test_transitions_table_complete():
    for lane in Lane:
        assert lane in TRANSITIONS
