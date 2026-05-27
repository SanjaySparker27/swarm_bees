"""Regression: low-battery drone refuses far task; preempt fires when stuck."""
import time
import numpy as np
from otoswarm.core.cbba import EnergyCBBA, DroneState, Task


def test_energy_bid_penalizes_low_battery():
    c_full = EnergyCBBA(my_id=1)
    c_low = EnergyCBBA(my_id=2)
    far_task = Task(id="t1", pos=np.array([20.0, 0, 0]), reward=5.0)
    me_full = DroneState(id=1, pos=np.array([0, 0, 0]), battery_pct=100)
    me_low = DroneState(id=2, pos=np.array([0, 0, 0]), battery_pct=20)
    assert c_full.bid_value(far_task, me_full) > c_low.bid_value(far_task, me_low)


def test_preempt_releases_when_stuck():
    c = EnergyCBBA(my_id=1, stuck_timeout=0.1, stuck_speed=0.5)
    c.bundle = ["t1"]
    c.bids["t1"] = (1, 5.0)
    me = DroneState(id=1, pos=np.array([0, 0, 0]), battery_pct=80, speed_mps=0.0,
                    last_progress_ts=time.time() - 1.0)
    assert c.check_preempt(me)
    assert "t1" not in c.bundle
