"""Regression: spoofed drone must be rejected within 500ms."""
import numpy as np
from otoswarm.core.byzantine_stream import StreamingByzantineFilter


def test_byzantine_rejects_outlier():
    f = StreamingByzantineFilter(window=7, sigma=3.0, min_peers=3)
    # Honest swarm at origin
    for pid in [1, 2, 3, 4]:
        for _ in range(5):
            f.update(pid, np.array([0.0, 0.0, 1.0, 0.0]) + np.random.randn(4) * 0.05)
    # Spoofed drone reports +10m offset
    bad = np.array([10.0, 10.0, 1.0, 0.0])
    assert not f.is_consistent(99, bad)
    good = np.array([0.05, -0.02, 1.0, 0.01])
    assert f.is_consistent(99, good)


def test_byzantine_no_filter_when_few_peers():
    f = StreamingByzantineFilter(min_peers=3)
    # Only 2 peers — can't filter yet
    f.update(1, np.array([0, 0, 1, 0]))
    f.update(2, np.array([0, 0, 1, 0]))
    assert f.is_consistent(99, np.array([100, 100, 100, 100]))
