"""Patrol patterns produce valid trajectories."""
import numpy as np
from otoswarm.motion.patrol import (
    patrol_circle, patrol_figure8, patrol_line, patrol_square,
    patrol_hover, get_patrol, PATROL_FUNCS
)


def test_all_patrols_return_3d_pos():
    for name, fn in PATROL_FUNCS.items():
        pos, yaw = fn(5.0)
        assert pos.shape == (3,), f"{name} bad shape"
        assert isinstance(yaw, float)


def test_circle_radius_bounded():
    poses = [patrol_circle(t)[0] for t in np.linspace(0, 100, 50)]
    for p in poses:
        r = np.hypot(p[0], p[1])
        assert r <= 12.0  # default R=10 + tolerance


def test_hover_constant():
    p1, _ = patrol_hover(0.0)
    p2, _ = patrol_hover(50.0)
    assert np.allclose(p1, p2)


def test_get_patrol_unknown_falls_back():
    fn = get_patrol("nonexistent")
    pos, _ = fn(0)
    assert pos.shape == (3,)
