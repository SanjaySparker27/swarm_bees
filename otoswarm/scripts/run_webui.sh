#!/usr/bin/env bash
# Launch otoswarm webui — use system python3 (has gz Python bindings).
set -e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
PY=/opt/homebrew/bin/python3
# Verify deps in system python
# Webui needs: flask, numpy, yaml, cv2. Does NOT need gz (image bridge runs separately).
$PY -c "import flask, numpy, yaml, cv2" 2>/dev/null || {
  echo "[err] missing deps. Install: pip install --break-system-packages flask pyyaml opencv-python"
  exit 1
}
cd "$PX4_ROOT"
exec $PY otoswarm/webui/server.py
