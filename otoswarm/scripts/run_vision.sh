#!/usr/bin/env bash
# Standalone CV pipeline. Reads /tmp/otoswarm_cam_<id>.jpg, writes vio state.
set -e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
PY=/opt/homebrew/bin/python3
$PY -c "import cv2" 2>/dev/null || { echo "[err] cv2 missing"; exit 1; }
cd "$PX4_ROOT"
exec $PY otoswarm/perception/vision_pipeline.py
