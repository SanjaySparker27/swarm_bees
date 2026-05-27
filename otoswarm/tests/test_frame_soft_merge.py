"""Regression: SE(3) soft merge moves smoothly, not in a jump."""
import numpy as np
from otoswarm.sense.frame_solver import FrameGraph, FrameLink, se3_lerp


def test_soft_merge_lerp_step():
    A = np.eye(4)
    B = np.eye(4); B[:3, 3] = [10, 0, 0]
    half = se3_lerp(A, B, 0.5)
    assert np.allclose(half[:3, 3], [5, 0, 0], atol=1e-6)


def test_frame_graph_propagates():
    g = FrameGraph(anchor_id=0)
    T01 = np.eye(4); T01[:3, 3] = [1, 0, 0]
    g.add_link(FrameLink(src_id=0, dst_id=1, T_src_dst=T01, confidence=1.0))
    assert np.allclose(g.T_anchor[1][:3, 3], [1, 0, 0])
    T12 = np.eye(4); T12[:3, 3] = [0, 1, 0]
    g.add_link(FrameLink(src_id=1, dst_id=2, T_src_dst=T12, confidence=1.0))
    # 2 in anchor frame must be at (1,1,0)
    assert np.allclose(g.T_anchor[2][:3, 3], [1, 1, 0])
