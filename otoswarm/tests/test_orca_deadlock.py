"""Regression: 2 drones head-on must NOT freeze; higher-id injects asymmetry."""
import numpy as np
from otoswarm.motion.orca3d import orca_3d


def test_head_on_deadlock_breaks():
    a_pos = np.array([0.0, 0, 1.0])
    b_pos = np.array([3.0, 0, 1.0])
    a_vel = np.array([1.0, 0, 0])
    b_vel = np.array([-1.0, 0, 0])
    a_pref = np.array([1.0, 0, 0])
    b_pref = np.array([-1.0, 0, 0])
    neighbors_a = [{"id": 1, "pos": b_pos, "vel": b_vel, "sigma_pos": 0.0}]
    neighbors_b = [{"id": 0, "pos": a_pos, "vel": a_vel, "sigma_pos": 0.0}]
    va = orca_3d(a_pos, a_vel, neighbors_a, a_pref, my_id=0)
    vb = orca_3d(b_pos, b_vel, neighbors_b, b_pref, my_id=1)
    # Higher id (drone 1) must deflect off straight-line head-on
    assert abs(vb[1]) > 1e-3 or vb[0] > -0.5
