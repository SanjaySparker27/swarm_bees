"""Distributed sync barrier via shared file.

Agents write `/tmp/otoswarm_ready/d<id>.ready` when armed + at altitude.
Then poll until all expected files exist. Releases simultaneously.

Simpler than network barrier. Single file per drone. Atomic create.
"""
from __future__ import annotations
import os
import time
from pathlib import Path


DIR = Path("/tmp/otoswarm_ready")


def reset():
    """Clear all ready flags. Call before launching agents."""
    if DIR.exists():
        for f in DIR.glob("d*.ready"):
            try:
                f.unlink()
            except Exception:
                pass
    DIR.mkdir(exist_ok=True)


def signal_ready(drone_id: int) -> None:
    DIR.mkdir(exist_ok=True)
    (DIR / f"d{drone_id}.ready").touch()


def wait_all_ready(expected_ids: list[int], timeout_s: float = 90.0) -> bool:
    """Block until all expected_ids signaled or timeout."""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        ready = {int(p.stem[1:]) for p in DIR.glob("d*.ready")
                  if p.stem.startswith("d")}
        if all(i in ready for i in expected_ids):
            return True
        time.sleep(0.3)
    return False


def ready_count() -> int:
    if not DIR.exists():
        return 0
    return len(list(DIR.glob("d*.ready")))
