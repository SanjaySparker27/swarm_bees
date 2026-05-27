"""Shared control state via /tmp/otoswarm_control.json.

Webui writes. Agents poll. Live updates without restart.
"""
from __future__ import annotations
import json
import time
from pathlib import Path

PATH = Path("/tmp/otoswarm_control.json")

DEFAULT_STATE = {
    "formation": "encircle",               # iter_tune 7160-sim winner
    "patrol": "figure8",
    "paused": False,
    "max_vel_mps": 4.0,
    "min_separation_m": 2.5,               # iter_tune winner
    "smoothness": 0.25,                    # iter_tune winner — heavier smoothing
    "k_attract": 1.6,                      # iter_tune winner
    "lookahead_s": 0.4,
    "patrol_omega": 0.10,
    "encircle_radius_m": 5.0,
    "show_predicted_target": True,         # draw predicted future pos in 3D
    "show_velocity_bars": True,            # per-drone vel bar widget
    "sync_takeoff": True,                  # all drones takeoff together via barrier
    "manual_goal": None,
    "track_session_id": 0,                 # bump → agents reset spline + chase fresh
    "trail_len": 200,
    "follow_drone_id": None,
    "show_walls": True,
    "show_slots": True,
    "show_intel_beams": True,
    "show_trails": True,
    "show_formation_lines": True,
    "ts": 0.0,
}


def read() -> dict:
    try:
        if PATH.exists():
            d = json.loads(PATH.read_text())
            # Merge w/ defaults to backfill missing keys
            return {**DEFAULT_STATE, **d}
    except Exception:
        pass
    return dict(DEFAULT_STATE)


def write(updates: dict) -> dict:
    """Merge updates into current state; persist atomically."""
    cur = read()
    cur.update(updates)
    cur["ts"] = time.time()
    tmp = PATH.with_suffix(".tmp")
    tmp.write_text(json.dumps(cur, indent=2))
    tmp.replace(PATH)
    return cur


if __name__ == "__main__":
    print(json.dumps(read(), indent=2))
