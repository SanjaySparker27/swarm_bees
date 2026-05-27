#!/usr/bin/env bash
# Standalone gz ground-truth pose bridge. Writes /tmp/otoswarm_gt.json.
set -e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
PY=/opt/homebrew/bin/python3
$PY -c "import gz.transport13" 2>/dev/null || { echo "[err] gz Python missing"; exit 1; }
cd "$PX4_ROOT"
exec $PY otoswarm/webui/gz_pose_bridge.py
