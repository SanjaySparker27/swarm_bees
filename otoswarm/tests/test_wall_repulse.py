"""Wall repulsion stays inside arena."""
import numpy as np
from otoswarm.motion.wall_repulse import wall_repulse_vel


def test_interior_zero_push():
    pos = np.array([0.0, 0.0, 5.0])
    v = wall_repulse_vel(pos, x_max=14, y_max=14, buffer_m=3)
    assert np.allclose(v, 0)


def test_near_east_wall_pushes_west():
    pos = np.array([13.5, 0.0, 5.0])
    v = wall_repulse_vel(pos, x_max=14, y_max=14, buffer_m=3, k_push=3.0)
    assert v[0] < 0


def test_near_floor_pushes_up():
    pos = np.array([0.0, 0.0, 0.3])
    v = wall_repulse_vel(pos, z_min=0.5, k_push=3.0)
    assert v[2] > 0


def test_corner_pushes_diagonally():
    pos = np.array([13.5, 13.5, 5.0])
    v = wall_repulse_vel(pos, x_max=14, y_max=14, buffer_m=3)
    assert v[0] < 0 and v[1] < 0
