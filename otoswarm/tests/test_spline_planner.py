"""Quintic spline planner tests."""
import numpy as np
from otoswarm.motion.spline_planner import (
    plan_segment, SplineFollower, clip_to_arena, QuinticSegment
)


def test_clip_to_arena():
    p = clip_to_arena(np.array([15.0, -20.0, 0.5]))
    assert p[0] == 9.0
    assert p[1] == -9.0
    assert p[2] == 2.0  # z_min


def test_segment_hits_endpoints():
    p0 = np.zeros(3)
    pT = np.array([5.0, 3.0, 4.0])
    seg = plan_segment(0.0, 4.0, p0, np.zeros(3), np.zeros(3),
                       pT, np.zeros(3), np.zeros(3))
    # Start
    np.testing.assert_allclose(seg.position(0.0), p0, atol=1e-6)
    # End
    np.testing.assert_allclose(seg.position(4.0), pT, atol=1e-6)
    # Velocity zero at endpoints
    np.testing.assert_allclose(seg.velocity(0.0), 0, atol=1e-6)
    np.testing.assert_allclose(seg.velocity(4.0), 0, atol=1e-6)


def test_segment_smooth_no_overshoot():
    """Quintic should not overshoot endpoints."""
    p0 = np.zeros(3)
    pT = np.array([5.0, 0.0, 0.0])
    seg = plan_segment(0.0, 3.0, p0, np.zeros(3), np.zeros(3),
                       pT, np.zeros(3), np.zeros(3))
    samples = np.linspace(0, 3, 50)
    xs = np.array([seg.position(t)[0] for t in samples])
    assert xs.max() <= 5.001  # no overshoot past pT
    assert xs.min() >= -0.001  # no undershoot before p0


def test_follower_replan_cadence():
    f = SplineFollower(replan_period=1.0, horizon=3.0)
    assert f.needs_replan(0.0)
    f.replan(0.0, np.zeros(3), np.zeros(3), np.array([5,0,3.0]))
    assert not f.needs_replan(0.5)
    assert f.needs_replan(1.1)


def test_follower_geofence_clip():
    """Goal far outside arena → setpoint clipped to safe interior."""
    f = SplineFollower(horizon=3.0)
    f.replan(0.0, np.zeros(3), np.zeros(3), np.array([50.0, -50.0, 0.1]))
    # Final pos should be clipped to (9, -9, 2)
    end_pos = f.segment.position(3.0)
    assert end_pos[0] == 9.0
    assert end_pos[1] == -9.0
    assert end_pos[2] == 2.0


def test_follower_continuous_handoff():
    """Replan mid-flight maintains position + velocity continuity."""
    f = SplineFollower(replan_period=1.0, horizon=4.0)
    f.replan(0.0, np.zeros(3), np.zeros(3), np.array([5,3,4.0]))
    # At t=2s, get state
    p2 = f.segment.position(2.0)
    v2 = f.segment.velocity(2.0)
    # Replan with same state
    f.replan(2.0, p2, v2, np.array([8,5,5.0]))
    # New segment starts at exactly p2, v2
    np.testing.assert_allclose(f.segment.position(2.0), p2, atol=1e-6)
    np.testing.assert_allclose(f.segment.velocity(2.0), v2, atol=1e-6)
