"""Pose-weighted ET-gated Raft node.

Bug fixes vs vanilla / SwarmRaft:
  1. Election tiebreak by VIO covariance trace (better-localized wins)
  2. Event-triggered log replication (broadcast only when Δstate > thresh)
  3. Replicated entries can be pose updates OR CBBA bids (unified log)
"""
from __future__ import annotations
import enum, random, time
from dataclasses import dataclass, field
from typing import Callable, Optional
import numpy as np


class Role(enum.Enum):
    FOLLOWER = "follower"
    CANDIDATE = "candidate"
    LEADER = "leader"


@dataclass
class LogEntry:
    term: int
    kind: str          # "pose" | "cbba_bid" | "task_assign" | "frame_link"
    payload: dict
    ts: float


@dataclass
class RaftConfig:
    election_timeout_ms: tuple[int, int] = (150, 300)
    heartbeat_ms: int = 100
    pose_pos_thresh_m: float = 0.10
    pose_yaw_thresh_deg: float = 5.0
    max_silent_ms: int = 1000


class RaftNode:
    def __init__(self, node_id: int, peers: list[int], cfg: RaftConfig,
                 send_fn: Callable[[int, dict], None]):
        self.id = node_id
        self.peers = peers
        self.cfg = cfg
        self.send = send_fn

        self.role = Role.FOLLOWER
        self.term = 0
        self.voted_for: Optional[int] = None
        self.log: list[LogEntry] = []
        self.commit_idx = -1

        self.last_heartbeat = time.time()
        self.last_broadcast = time.time()
        self._election_deadline = self._reset_election_timer()

        # Latest pose covariance trace per node (lower = better localized)
        self.pose_cov_trace: dict[int, float] = {self.id: float('inf')}

        # Last-broadcast pose for ET gate
        self._last_pose: Optional[np.ndarray] = None

    def _reset_election_timer(self) -> float:
        lo, hi = self.cfg.election_timeout_ms
        return time.time() + random.uniform(lo, hi) / 1000.0

    # ─── ET gate ───
    def should_broadcast_pose(self, pose: np.ndarray) -> bool:
        if self._last_pose is None:
            return True
        dpos = np.linalg.norm(pose[:3] - self._last_pose[:3])
        dyaw = abs(pose[3] - self._last_pose[3])
        silent_ms = (time.time() - self.last_broadcast) * 1000.0
        return (dpos > self.cfg.pose_pos_thresh_m
                or dyaw > np.deg2rad(self.cfg.pose_yaw_thresh_deg)
                or silent_ms > self.cfg.max_silent_ms)

    def submit_pose(self, pose: np.ndarray, cov_trace: float) -> None:
        self.pose_cov_trace[self.id] = cov_trace
        if not self.should_broadcast_pose(pose):
            return
        entry = LogEntry(term=self.term, kind="pose",
                         payload={"id": self.id, "pose": pose.tolist(),
                                  "cov_trace": float(cov_trace)},
                         ts=time.time())
        self._append_and_replicate(entry)
        self._last_pose = pose.copy()
        self.last_broadcast = time.time()

    def submit_cbba_bid(self, task_id: str, bid: float) -> None:
        entry = LogEntry(term=self.term, kind="cbba_bid",
                         payload={"id": self.id, "task": task_id, "bid": bid},
                         ts=time.time())
        self._append_and_replicate(entry)

    def _append_and_replicate(self, entry: LogEntry) -> None:
        self.log.append(entry)
        if self.role == Role.LEADER:
            for p in self.peers:
                if p != self.id:
                    self.send(p, {"type": "append_entries", "term": self.term,
                                  "leader": self.id, "entry": entry.__dict__})

    # ─── election ───
    def step(self) -> None:
        now = time.time()
        if self.role != Role.LEADER and now > self._election_deadline:
            self._start_election()
        if self.role == Role.LEADER and (now - self.last_heartbeat) * 1000 > self.cfg.heartbeat_ms:
            self._send_heartbeat()

    def _start_election(self) -> None:
        self.role = Role.CANDIDATE
        self.term += 1
        self.voted_for = self.id
        self._votes = {self.id}
        self._election_deadline = self._reset_election_timer()
        my_cov = self.pose_cov_trace.get(self.id, float('inf'))
        for p in self.peers:
            if p != self.id:
                self.send(p, {"type": "request_vote", "term": self.term,
                              "candidate": self.id, "cov_trace": my_cov})

    def on_request_vote(self, msg: dict) -> bool:
        """Grant vote if term newer AND (my cov worse OR equal-term tiebreak)."""
        if msg["term"] < self.term:
            return False
        if msg["term"] > self.term:
            self.term = msg["term"]
            self.voted_for = None
            self.role = Role.FOLLOWER
        candidate_cov = msg["cov_trace"]
        my_cov = self.pose_cov_trace.get(self.id, float('inf'))
        # Pose-weighted: prefer candidate with lower (better) cov
        if self.voted_for is None or self.voted_for == msg["candidate"]:
            if candidate_cov <= my_cov * 1.05:   # 5% margin against flapping
                self.voted_for = msg["candidate"]
                self._election_deadline = self._reset_election_timer()
                return True
        return False

    def on_vote_granted(self, voter: int) -> None:
        if self.role != Role.CANDIDATE:
            return
        self._votes.add(voter)
        if len(self._votes) > len(self.peers) // 2:
            self.role = Role.LEADER
            self._send_heartbeat()

    def _send_heartbeat(self) -> None:
        self.last_heartbeat = time.time()
        for p in self.peers:
            if p != self.id:
                self.send(p, {"type": "heartbeat", "term": self.term, "leader": self.id})

    def on_heartbeat(self, msg: dict) -> None:
        if msg["term"] >= self.term:
            self.term = msg["term"]
            self.role = Role.FOLLOWER
            self.voted_for = None
            self._election_deadline = self._reset_election_timer()

    def on_append_entries(self, msg: dict) -> None:
        if msg["term"] < self.term:
            return
        entry = LogEntry(**msg["entry"])
        self.log.append(entry)
        if entry.kind == "pose":
            self.pose_cov_trace[entry.payload["id"]] = entry.payload["cov_trace"]
        self._election_deadline = self._reset_election_timer()
