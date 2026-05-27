#!/usr/bin/env bash
# Launch 4 x500_mono_cam drones in PX4 SITL + gz Harmonic.
# Macros mostly follow ROBOTICS_LESSONS.md macOS pattern (server -s + GUI -g separate).
#
# Per-instance MAVLink ports (see ROMFS/.../px4-rc.mavlink):
#   instance 0: GCS 18570, OFFBOARD 14580
#   instance 1: GCS 18571, OFFBOARD 14581
#   instance 2: GCS 18572, OFFBOARD 14582
#   instance 3: GCS 18573, OFFBOARD 14583
#
# Usage: ./run_sitl_4drones.sh [N]
set -e

N=${1:-4}
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
WORLD_NAME="${OTOSWARM_WORLD:-swarm_yard}"
WORLD_SDF="$PX4_ROOT/otoswarm/sim/worlds/${WORLD_NAME}.sdf"
PX4_BIN="$PX4_ROOT/build/px4_sitl_default/bin/px4"
PX4_ETC="$PX4_ROOT/build/px4_sitl_default/etc"

[ -x "$PX4_BIN" ] || { echo "[err] PX4 not built. Run: cd $PX4_ROOT && make px4_sitl"; exit 1; }
[ -f "$WORLD_SDF" ] || { echo "[err] world missing: $WORLD_SDF"; exit 1; }

# Tell gz where to find otoswarm world
export GZ_SIM_RESOURCE_PATH="$PX4_ROOT/otoswarm/sim/worlds:$PX4_ROOT/Tools/simulation/gz/worlds:$PX4_ROOT/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

# Clean prior runs
echo "[otoswarm] killing prior sim/PX4 processes..."
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
sleep 2

LOG_DIR="/tmp/otoswarm_$(date +%s)"
mkdir -p "$LOG_DIR"
echo "[otoswarm] logs: $LOG_DIR"

# Spawn gz server only (macOS pattern). GUI launched in a separate process.
echo "[otoswarm] starting gz server ($WORLD_NAME)..."
gz sim -s -r -v 1 "$WORLD_SDF" >"$LOG_DIR/gz_server.log" 2>&1 &
GZ_SERVER_PID=$!
sleep 4

# Optional: GUI (uncomment to see)
echo "[otoswarm] starting gz GUI..."
gz sim -g >"$LOG_DIR/gz_gui.log" 2>&1 &
GZ_GUI_PID=$!
sleep 2

# Spawn each PX4 instance bound to the running gz session.
# Random-ish positions on a 6m square; replace with random seed if desired.
positions=("0,0" "3,0" "0,3" "3,3" "-3,0" "0,-3" "-3,-3" "3,3")

PX4_PIDS=()
for i in $(seq 0 $((N-1))); do
  POSE="${positions[$i]:-$((i*3)),0}"
  echo "[otoswarm] spawning drone $i at ($POSE)"
  PX4_SYS_AUTOSTART=4010 \
    PX4_GZ_MODEL_POSE="$POSE" \
    PX4_SIM_MODEL=gz_x500_mono_cam \
    PX4_GZ_WORLD="$WORLD_NAME" \
    "$PX4_BIN" -i $i \
      -d "$PX4_ETC" \
      >"$LOG_DIR/px4_$i.log" 2>&1 &
  PX4_PIDS+=($!)
  sleep 3   # stagger so each PX4 registers its model uniquely
done

echo "[otoswarm] -------------------------------------"
echo "[otoswarm] $N PX4 instances launched."
echo "[otoswarm] gz server PID: $GZ_SERVER_PID, GUI PID: $GZ_GUI_PID"
echo "[otoswarm] PX4 PIDs: ${PX4_PIDS[*]}"
echo "[otoswarm] OFFBOARD ports: $(seq 14580 $((14580+N-1)) | tr '\n' ' ')"
echo "[otoswarm] GCS ports:      $(seq 18570 $((18570+N-1)) | tr '\n' ' ')"
echo "[otoswarm] gz topic list:"
gz topic -l 2>/dev/null | grep -E "x500|odom|imu|camera" | head -20
echo "[otoswarm] -------------------------------------"
echo "[otoswarm] press Ctrl+C to kill all."

trap "echo '[otoswarm] cleanup'; kill ${PX4_PIDS[*]} $GZ_SERVER_PID $GZ_GUI_PID 2>/dev/null || true" INT TERM

wait
