"""Replay recorder + playback.

Records JSONL stream of webui telemetry snapshots. Each line = one snapshot
at ~25Hz. Playback iterates lines, serves to webui as if live.

File:  /tmp/otoswarm_replay_<timestamp>.jsonl
"""
from __future__ import annotations
import json
import threading
import time
from pathlib import Path


class Recorder:
    def __init__(self, path: Path | None = None):
        if path is None:
            path = Path(f"/tmp/otoswarm_replay_{int(time.time())}.jsonl")
        self.path = path
        self._fh = self.path.open("a")
        self._lock = threading.Lock()
        self._closed = False

    def write(self, snapshot: dict) -> None:
        if self._closed:
            return
        with self._lock:
            self._fh.write(json.dumps(snapshot) + "\n")

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._fh.close()


def playback(path: Path, speed: float = 1.0, callback=None):
    """Stream snapshots from file. callback(snapshot) per line."""
    with path.open() as f:
        prev_t = None
        for line in f:
            try:
                snap = json.loads(line)
            except Exception:
                continue
            now_t = snap.get("t", time.time())
            if prev_t is not None and speed > 0:
                time.sleep(max(0, (now_t - prev_t) / speed))
            prev_t = now_t
            if callback:
                callback(snap)


def list_replays(prefix: Path = Path("/tmp")) -> list[dict]:
    out = []
    for f in sorted(prefix.glob("otoswarm_replay_*.jsonl")):
        st = f.stat()
        out.append({
            "path": str(f),
            "name": f.name,
            "size_kb": st.st_size // 1024,
            "ts": st.st_mtime,
            "lines": sum(1 for _ in f.open()),
        })
    return out
