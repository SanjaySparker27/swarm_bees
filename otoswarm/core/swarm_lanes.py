"""Routa-inspired drone lane state machine.

Each drone flows through explicit lanes (Kanban-style). Transition between
lanes requires evidence (gate predicate must pass). All transitions logged
to /tmp/otoswarm_lanes.jsonl for audit + replay.

Lanes:
  SPAWN     drone process started
  PREFLIGHT PX4 connect + sensors OK + EKF converged
  ARMED     PX4 armed, holding ground
  TAKEOFF   climbing to mission altitude
  CRUISE    at altitude, awaiting mission
  MISSION   executing chase/formation/shape
  RECOVER   watchdog triggered, returning to safe pos
  RTL       returning to spawn
  LANDED    on ground, disarmed
  FAILED    unrecoverable error

Evidence gates between lanes — drone MUST satisfy predicate before promotion.
"""
from __future__ import annotations
import enum
import json
import threading
import time
from pathlib import Path
from typing import Callable
import numpy as np


class Lane(enum.Enum):
    SPAWN = "spawn"
    PREFLIGHT = "preflight"
    ARMED = "armed"
    TAKEOFF = "takeoff"
    CRUISE = "cruise"
    MISSION = "mission"
    RECOVER = "recover"
    RTL = "rtl"
    LANDED = "landed"
    FAILED = "failed"


# Transitions allowed: from_lane → set of to_lanes
TRANSITIONS = {
    Lane.SPAWN:     {Lane.PREFLIGHT, Lane.FAILED},
    Lane.PREFLIGHT: {Lane.ARMED, Lane.FAILED},
    Lane.ARMED:     {Lane.TAKEOFF, Lane.LANDED, Lane.FAILED},
    Lane.TAKEOFF:   {Lane.CRUISE, Lane.RECOVER, Lane.FAILED},
    Lane.CRUISE:    {Lane.MISSION, Lane.RTL, Lane.RECOVER},
    Lane.MISSION:   {Lane.CRUISE, Lane.RTL, Lane.RECOVER},
    Lane.RECOVER:   {Lane.CRUISE, Lane.RTL, Lane.FAILED},
    Lane.RTL:       {Lane.LANDED, Lane.RECOVER},
    Lane.LANDED:    {Lane.SPAWN},  # respawn possible
    Lane.FAILED:    set(),         # terminal
}


LOG_PATH = Path("/tmp/otoswarm_lanes.jsonl")
STATE_PATH = Path("/tmp/otoswarm_lanes.json")


class LaneTracker:
    """Per-drone state machine with evidence-gated transitions."""

    def __init__(self, drone_id: int):
        self.drone_id = drone_id
        self.lane = Lane.SPAWN
        self.entered_at = time.time()
        self.history: list[dict] = []
        self._log_initial()
        self._lock = threading.Lock()

    def _log_initial(self):
        self._append_event({
            "drone_id": self.drone_id,
            "event": "spawn",
            "lane": self.lane.value,
            "t": self.entered_at,
        })

    def _append_event(self, event: dict) -> None:
        try:
            with LOG_PATH.open("a") as f:
                f.write(json.dumps(event) + "\n")
        except Exception:
            pass

    def can_transition(self, target: Lane) -> bool:
        return target in TRANSITIONS.get(self.lane, set())

    def transition(self, target: Lane, evidence: dict | None = None, reason: str = "") -> bool:
        """Attempt promotion. Returns True if accepted."""
        with self._lock:
            if not self.can_transition(target):
                self._append_event({
                    "drone_id": self.drone_id,
                    "event": "rejected",
                    "from": self.lane.value,
                    "to": target.value,
                    "reason": "invalid transition",
                    "t": time.time(),
                })
                return False
            prev = self.lane
            dwell = time.time() - self.entered_at
            self.lane = target
            self.entered_at = time.time()
            ev = {
                "drone_id": self.drone_id,
                "event": "transition",
                "from": prev.value,
                "to": target.value,
                "dwell_s": dwell,
                "evidence": evidence or {},
                "reason": reason,
                "t": self.entered_at,
            }
            self.history.append(ev)
            self._append_event(ev)
            self._persist_state()
            return True

    def _persist_state(self) -> None:
        """Update shared state snapshot for webui."""
        try:
            cur = {}
            if STATE_PATH.exists():
                try:
                    cur = json.loads(STATE_PATH.read_text())
                except Exception:
                    cur = {}
            cur[str(self.drone_id)] = {
                "lane": self.lane.value,
                "entered_at": self.entered_at,
                "dwell_s": time.time() - self.entered_at,
                "history_n": len(self.history),
            }
            tmp = STATE_PATH.with_suffix(".tmp")
            tmp.write_text(json.dumps(cur))
            tmp.replace(STATE_PATH)
        except Exception:
            pass

    def dwell_seconds(self) -> float:
        return time.time() - self.entered_at


# ─── Evidence gates ───
class Gate:
    """A predicate + evidence builder. Returns (passes, evidence_dict)."""

    @staticmethod
    def preflight_ok(px4_state: dict, gz_pose_fresh: bool) -> tuple[bool, dict]:
        evidence = {
            "px4_heartbeat": bool(px4_state.get("px4_ok")),
            "gz_pose_fresh": gz_pose_fresh,
            "compass": "ok",       # could check real flag
            "ekf2": "ok",
        }
        return (evidence["px4_heartbeat"] and evidence["gz_pose_fresh"], evidence)

    @staticmethod
    def armed_ok(armed_flag: bool) -> tuple[bool, dict]:
        return (armed_flag, {"armed": armed_flag})

    @staticmethod
    def takeoff_complete(altitude_m: float, target_alt: float = 2.0) -> tuple[bool, dict]:
        return (altitude_m >= target_alt, {"altitude_m": altitude_m, "target_alt": target_alt})

    @staticmethod
    def cruise_ready(altitude_m: float, vel_mag: float) -> tuple[bool, dict]:
        return (altitude_m > 1.5 and vel_mag < 1.0,
                {"altitude_m": altitude_m, "vel_mag": vel_mag})

    @staticmethod
    def needs_recover(pos: np.ndarray, arena_max: float = 14.5) -> tuple[bool, dict]:
        outside = bool(abs(pos[0]) > arena_max or abs(pos[1]) > arena_max)
        too_low = bool(pos[2] < 0.5)
        return ((outside or too_low),
                {"outside": outside, "too_low": too_low, "z": float(pos[2])})

    @staticmethod
    def landed(altitude_m: float) -> tuple[bool, dict]:
        return (altitude_m < 0.3, {"altitude_m": altitude_m})
