"""Energy-aware async CBBA.

Bug fixes vs vanilla CBBA (Choi/Brunet/How 2009):
  1. Async — no global lockstep round, peers can be late
  2. Energy bid — `cost = distance / battery + payload_penalty`
  3. Preempt — leader yanks task if drone stuck (speed < ε for N s)
  4. Cluster gossip — only neighbors in cluster (TLC partition)
"""
from __future__ import annotations
import time
from dataclasses import dataclass, field
import numpy as np


@dataclass
class Task:
    id: str
    pos: np.ndarray            # 3D world frame
    reward: float = 1.0
    payload_kg: float = 0.0
    deadline_s: float = float('inf')


@dataclass
class DroneState:
    id: int
    pos: np.ndarray
    battery_pct: float
    payload_kg: float = 0.0
    speed_mps: float = 0.0
    last_progress_ts: float = field(default_factory=time.time)


class EnergyCBBA:
    def __init__(self, my_id: int, bundle_max: int = 5,
                 dist_w: float = 1.0, batt_w: float = 2.0,
                 payload_pen: float = 0.5,
                 stuck_speed: float = 0.2, stuck_timeout: float = 5.0):
        self.id = my_id
        self.bundle_max = bundle_max
        self.dist_w = dist_w
        self.batt_w = batt_w
        self.payload_pen = payload_pen
        self.stuck_speed = stuck_speed
        self.stuck_timeout = stuck_timeout

        self.bundle: list[str] = []                       # ordered task ids I claim
        self.bids: dict[str, tuple[int, float]] = {}      # task -> (winner_id, bid)

    def bid_value(self, task: Task, me: DroneState) -> float:
        d = float(np.linalg.norm(task.pos - me.pos))
        batt = max(me.battery_pct, 1.0) / 100.0
        cost = self.dist_w * d / batt + self.payload_pen * me.payload_kg
        # Reward minus cost (we maximize bid). Negative = don't want.
        return task.reward - cost

    def build_bundle(self, tasks: list[Task], me: DroneState) -> None:
        """Greedy bundle build: pick best task, append if my bid > current winner."""
        remaining = [t for t in tasks if t.id not in self.bundle]
        while len(self.bundle) < self.bundle_max and remaining:
            best = None
            best_val = -float('inf')
            for t in remaining:
                v = self.bid_value(t, me)
                cur = self.bids.get(t.id)
                if cur is not None and cur[1] >= v:
                    continue  # someone has higher bid
                if v > best_val:
                    best_val = v
                    best = t
            if best is None or best_val <= 0:
                break
            self.bundle.append(best.id)
            self.bids[best.id] = (self.id, best_val)
            remaining.remove(best)

    def consensus_merge(self, peer_bids: dict[str, tuple[int, float]]) -> list[str]:
        """Merge peer bids; drop tasks I lost. Returns evicted tasks."""
        evicted = []
        for task_id, (peer_winner, peer_bid) in peer_bids.items():
            cur = self.bids.get(task_id)
            if cur is None or peer_bid > cur[1] or (peer_bid == cur[1] and peer_winner < cur[0]):
                self.bids[task_id] = (peer_winner, peer_bid)
                if task_id in self.bundle and peer_winner != self.id:
                    self.bundle.remove(task_id)
                    evicted.append(task_id)
        return evicted

    def check_preempt(self, me: DroneState, now: float | None = None) -> bool:
        """Return True if I am stuck and should release current task."""
        now = now or time.time()
        if me.speed_mps < self.stuck_speed and (now - me.last_progress_ts) > self.stuck_timeout:
            if self.bundle:
                released = self.bundle.pop(0)
                self.bids.pop(released, None)
            return True
        return False
