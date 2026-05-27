#!/usr/bin/env bash
# Launch 5 x500_mono_cam drones (4 Team A chasers + 1 Team B target).
# Drone 4 = Team B target, drones 0-3 = Team A chasers.
#
# Per-instance MAVLink ports:
#   instance 0..4: OFFBOARD 14580..14584,  GCS 18570..18574
set -e

N=5
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
WORLD_NAME="${OTOSWARM_WORLD:-swarm_yard}"
WORLD_SDF="$PX4_ROOT/otoswarm/sim/worlds/${WORLD_NAME}.sdf"
PX4_BIN="$PX4_ROOT/build/px4_sitl_default/bin/px4"
PX4_ETC="$PX4_ROOT/build/px4_sitl_default/etc"

[ -x "$PX4_BIN" ] || { echo "[err] PX4 not built"; exit 1; }
[ -f "$WORLD_SDF" ] || { echo "[err] world missing: $WORLD_SDF"; exit 1; }

export GZ_SIM_RESOURCE_PATH="$PX4_ROOT/otoswarm/sim/worlds:$PX4_ROOT/Tools/simulation/gz/worlds:$PX4_ROOT/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

echo "[otoswarm] killing prior sim/PX4 processes..."
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
sleep 2

LOG_DIR="/tmp/otoswarm_$(date +%s)"
mkdir -p "$LOG_DIR"
echo "[otoswarm] logs: $LOG_DIR"

echo "[otoswarm] starting gz server + GUI..."
gz sim -s -r -v 1 "$WORLD_SDF" >"$LOG_DIR/gz_server.log" 2>&1 &
GZ_SERVER_PID=$!
sleep 4
gz sim -g >"$LOG_DIR/gz_gui.log" 2>&1 &
GZ_GUI_PID=$!
sleep 2

# Team A: 0,1,2,3 in a back-square. Team B (drone 4) ahead.
declare -a POSES=("-3,-3" "-3,3" "3,-3" "3,3" "8,0")
declare -a TEAM=("A" "A" "A" "A" "B")

PX4_PIDS=()
for i in $(seq 0 $((N-1))); do
  POSE="${POSES[$i]}"
  T="${TEAM[$i]}"
  echo "[otoswarm] spawning drone $i (team $T) at ($POSE)"
  PX4_SYS_AUTOSTART=4010 \
    PX4_GZ_MODEL_POSE="$POSE" \
    PX4_SIM_MODEL=gz_x500_mono_cam \
    PX4_GZ_WORLD="$WORLD_NAME" \
    "$PX4_BIN" -i $i \
      -d "$PX4_ETC" \
      >"$LOG_DIR/px4_$i.log" 2>&1 &
  PX4_PIDS+=($!)
  sleep 3
done

echo "[otoswarm] -------------------------------------"
echo "[otoswarm] $N PX4 instances launched."
echo "[otoswarm] Team A (chasers): 0,1,2,3   ports 14580-14583"
echo "[otoswarm] Team B (target):  4         port 14584"
echo "[otoswarm] gz GUI PID: $GZ_GUI_PID"
echo "[otoswarm] press Ctrl+C to kill all."

trap "echo '[otoswarm] cleanup'; kill ${PX4_PIDS[*]} $GZ_SERVER_PID $GZ_GUI_PID 2>/dev/null || true" INT TERM
wait
