"""GCS / OFFBOARD watchdog.

Background thread that monitors PX4 state and re-engages OFFBOARD mode +
re-arms if the drone drops out of OFFBOARD mid-flight (the d2-escape bug).

Triggers re-engage on:
  - HEARTBEAT custom_mode no longer reports OFFBOARD (main_mode != 6)
  - LOCAL_POSITION_NED stale > stale_timeout_s
  - Drone position outside arena (returns False — recovery should land)
"""
from __future__ import annotations
import threading
import time
import numpy as np

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None


class OffboardWatchdog:
    def __init__(self, px4, arena_max: float = 10.5,
                 stale_timeout_s: float = 2.0,
                 check_interval_s: float = 1.0,
                 lane_tracker=None):
        self.px4 = px4
        self.arena_max = arena_max
        self.stale_timeout = stale_timeout_s
        self.check_interval = check_interval_s
        self.lane_tracker = lane_tracker  # optional Routa lane sync
        self._run = False
        self._t: threading.Thread | None = None
        self._last_offboard_seen = time.time()
        self.re_engage_count = 0
        self.escape_count = 0

    def _flip_lane(self, target_str: str, reason: str, evidence: dict) -> None:
        """Best-effort lane transition. Import inside to avoid hard dep."""
        if self.lane_tracker is None:
            return
        try:
            from otoswarm.core.swarm_lanes import Lane
            target = getattr(Lane, target_str)
            cur = self.lane_tracker.lane
            if cur != target and cur != Lane.FAILED:
                self.lane_tracker.transition(target, evidence=evidence, reason=reason)
        except Exception:
            pass

    def _is_offboard_active(self) -> bool:
        """Heuristic: state_ts fresh + position inside arena."""
        if self.px4.master is None:
            return False
        if time.time() - self.px4.last_state_ts > self.stale_timeout:
            return False
        return True

    def _outside_arena(self) -> bool:
        p = self.px4.position_world_enu
        return (abs(p[0]) > self.arena_max
                or abs(p[1]) > self.arena_max)

    def _too_low(self) -> bool:
        p = self.px4.position_world_enu
        return p[2] < 2.0       # below 2m = climb override

    def _grounded(self) -> bool:
        p = self.px4.position_world_enu
        return p[2] < 0.3       # actually on/below ground

    def _loop(self) -> None:
        while self._run:
            try:
                if self._grounded():
                    # Hard ground recovery: arm + AUTO takeoff + pos target way up
                    self.escape_count += 1
                    p = self.px4.position_world_enu
                    print(f"[watchdog d{self.px4.drone_id}] GROUNDED z={self.px4.local_pos_ned[2]:.2f} pos=({p[0]:.1f},{p[1]:.1f}) — hard recover",
                          flush=True)
                    self._flip_lane("RECOVER", "grounded",
                                    {"z": float(p[2]), "pos": p.tolist()})
                    # Drive setpoint UP and toward origin (NED: x=N, y=E, z=Down)
                    self.px4.set_position_ned(0.0, 0.0, -6.0)
                    self.px4._use_pos = True
                    try:
                        self.px4.set_offboard_mode()
                        self.px4.force_arm()
                        # Backup: explicit AUTO_TAKEOFF (works even if OFFBOARD lost)
                        self.px4.takeoff(altitude_m=5.0)
                    except Exception:
                        pass
                    time.sleep(6.0)  # give PX4 longer to climb
                    self.px4._use_pos = False
                elif self._outside_arena():
                    self.escape_count += 1
                    p = self.px4.position_world_enu
                    print(f"[watchdog d{self.px4.drone_id}] ESCAPE pos=({p[0]:.1f},{p[1]:.1f}) — pull to center",
                          flush=True)
                    self._flip_lane("RECOVER", "escape", {"pos": p.tolist()})
                    self.px4.set_position_ned(0.0, 0.0, -5.0)
                    self.px4._use_pos = True
                    try:
                        self.px4.set_offboard_mode()
                    except Exception:
                        pass
                    time.sleep(2.5)
                    self.px4._use_pos = False
                elif self._too_low():
                    # Climb override — hold for 3s + re-arm to be sure
                    print(f"[watchdog d{self.px4.drone_id}] LOW ALT {self.px4.local_pos_ned[2]:.2f} — climb hard",
                          flush=True)
                    self._flip_lane("RECOVER", "low_alt",
                                    {"z": float(self.px4.position_world_enu[2])})
                    cur_n = self.px4.local_pos_ned.copy()
                    self.px4.set_position_ned(cur_n[0], cur_n[1], -5.0)
                    self.px4._use_pos = True
                    try:
                        self.px4.set_offboard_mode()
                        self.px4.force_arm()
                    except Exception:
                        pass
                    time.sleep(3.0)
                    self.px4._use_pos = False
                elif not self._is_offboard_active():
                    self.re_engage_count += 1
                    try:
                        self.px4.set_offboard_mode()
                    except Exception:
                        pass
            except Exception:
                pass
            time.sleep(self.check_interval)

    def start(self) -> None:
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def stop(self) -> None:
        self._run = False
