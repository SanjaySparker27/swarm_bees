#!/usr/bin/env bash
# Standalone gz → JPEG bridge. Writes /tmp/otoswarm_cam_<id>.jpg at 15fps.
# Must run in own process: gz Python + cv2 segfaults same-process on macOS.
set -e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
PY=/opt/homebrew/bin/python3
$PY -c "import gz.transport13, PIL" 2>/dev/null || {
  echo "[err] need gz Python bindings + Pillow"
  $PY -m pip install --break-system-packages --quiet Pillow
}
cd "$PX4_ROOT"
exec $PY otoswarm/webui/gz_image_bridge.py "$@"
