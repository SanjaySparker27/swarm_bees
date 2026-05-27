#!/usr/bin/env bash
# Verify everything required for 4-drone SITL is in place.
# Exits 0 if all checks pass, 1 if any fail.

set +e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
FAILED=0

check() {
  local desc="$1"
  local cmd="$2"
  printf "  %-50s " "$desc"
  if eval "$cmd" >/dev/null 2>&1; then
    echo "OK"
  else
    echo "FAIL"
    FAILED=$((FAILED+1))
  fi
}

echo "[preflight] Checking dependencies..."
check "PX4 binary built"             "test -x $PX4_ROOT/build/px4_sitl_default/bin/px4"
check "gz sim installed"             "command -v gz"
check "python3"                      "command -v python3"
check "numpy"                        "/opt/homebrew/bin/python3 -c 'import numpy'"
check "pyyaml"                       "/opt/homebrew/bin/python3 -c 'import yaml'"
check "pymavlink"                    "/opt/homebrew/bin/python3 -c 'from pymavlink import mavutil'"
check "cv2 (optional)"               "/opt/homebrew/bin/python3 -c 'import cv2'"
check "Airframe 4010 mono_cam"       "test -f $PX4_ROOT/ROMFS/px4fmu_common/init.d-posix/airframes/4010_gz_x500_mono_cam"
check "x500_mono_cam model"          "test -d $PX4_ROOT/Tools/simulation/gz/models/x500_mono_cam"
check "swarm_yard world"             "test -f $PX4_ROOT/otoswarm/sim/worlds/swarm_yard.sdf"
check "otoswarm package importable"  "cd $PX4_ROOT && python3 -c 'import otoswarm'"

echo "[preflight] Checking ports free..."
for p in 14580 14581 14582 14583 18570 18571 18572 18573; do
  if lsof -ti UDP:$p >/dev/null 2>&1; then
    echo "  port $p:  IN USE — kill holder first"
    FAILED=$((FAILED+1))
  else
    echo "  port $p:  free"
  fi
done

echo "[preflight] Running unit tests..."
cd "$PX4_ROOT" && /opt/homebrew/bin/python3 -m pytest otoswarm/tests/ -q 2>&1 | tail -3

echo ""
if [ $FAILED -eq 0 ]; then
  echo "[preflight] ALL CHECKS PASSED"
  exit 0
else
  echo "[preflight] $FAILED CHECKS FAILED"
  exit 1
fi
