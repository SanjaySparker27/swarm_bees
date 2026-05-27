#!/usr/bin/env bash
# Start mavlink-router so QGC sees all 5 PX4 SITL vehicles via one link.
#
# QGC setup:
#   App Settings → Comm Links → Add → UDP → listening port 14550
#   Connect. QGC should detect 5 vehicles, switch via the vehicle dropdown.

set -e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
CFG="$PX4_ROOT/otoswarm/configs/mavlink-router.conf"

command -v mavlink-routerd >/dev/null 2>&1 || {
  echo "[err] mavlink-routerd not found. Install:"
  echo "  brew install mavlink-router  (if formula available)"
  echo "  OR build from https://github.com/mavlink-router/mavlink-router"
  exit 1
}

echo "[router] starting mavlink-router with $CFG"
echo "[router] QGC: connect UDP listen on port 14550"
exec mavlink-routerd -c "$CFG"
