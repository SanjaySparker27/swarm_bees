"""Shared control state read/write."""
import json
import tempfile
from pathlib import Path
from otoswarm.core import control_state


def test_default_state_has_all_keys():
    s = control_state.DEFAULT_STATE
    for k in ["formation", "patrol", "paused", "max_vel_mps", "manual_goal"]:
        assert k in s


def test_write_updates(monkeypatch, tmp_path):
    p = tmp_path / "ctrl.json"
    monkeypatch.setattr(control_state, "PATH", p)
    new = control_state.write({"formation": "v", "max_vel_mps": 3.0})
    assert new["formation"] == "v"
    assert new["max_vel_mps"] == 3.0
    # Re-read should match
    again = control_state.read()
    assert again["formation"] == "v"


def test_read_missing_returns_default(monkeypatch, tmp_path):
    monkeypatch.setattr(control_state, "PATH", tmp_path / "nope.json")
    s = control_state.read()
    assert s["formation"] == control_state.DEFAULT_STATE["formation"]
