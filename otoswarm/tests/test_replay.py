"""Replay recorder roundtrip."""
import json
import time
from pathlib import Path
from otoswarm.core.replay import Recorder, playback, list_replays


def test_recorder_writes_jsonl(tmp_path):
    p = tmp_path / "test_replay.jsonl"
    r = Recorder(p)
    r.write({"id": 0, "pose": [1, 2, 3]})
    r.write({"id": 1, "pose": [4, 5, 6]})
    r.close()
    lines = p.read_text().strip().split("\n")
    assert len(lines) == 2
    assert json.loads(lines[0])["id"] == 0


def test_playback_invokes_callback(tmp_path):
    p = tmp_path / "test_replay.jsonl"
    r = Recorder(p)
    for i in range(3):
        r.write({"id": i, "t": time.time() + i * 0.01})
    r.close()
    seen = []
    playback(p, speed=100.0, callback=lambda s: seen.append(s))
    assert len(seen) == 3
    assert seen[2]["id"] == 2


def test_list_replays_empty(tmp_path):
    out = list_replays(prefix=tmp_path)
    assert out == []
