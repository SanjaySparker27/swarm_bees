#!/usr/bin/env bash
# Spawn N quad_mono drones in swarm_yard world via PX4 SITL.
# Usage: ./spawn_swarm.sh <N>
set -e

N=${1:-2}
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
WORLD="${PX4_ROOT}/otoswarm/sim/worlds/swarm_yard.sdf"

echo "[otoswarm] spawning $N drones in $WORLD"

# Kill any prior PX4 sims
pkill -9 -f "px4 -i" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
sleep 2

# Spawn server + GUI (macOS: must be separate)
gz sim -s -r "$WORLD" &
GZ_SERVER_PID=$!
sleep 3
gz sim -g &
GZ_GUI_PID=$!

# Spawn each drone with PX4 instance
for i in $(seq 0 $((N-1))); do
  X=$(echo "$i * 2 - $N" | bc)
  Y=0
  echo "[otoswarm] drone $i at ($X, $Y)"
  PX4_GZ_MODEL_POSE="$X,$Y,0.1,0,0,0" \
  PX4_SIM_MODEL=gz_quad_mono \
  PX4_GZ_WORLD=swarm_yard \
  PX4_INSTANCE=$i \
  "$PX4_ROOT/build/px4_sitl_default/bin/px4" -i $i \
    -d "$PX4_ROOT/build/px4_sitl_default/etc" >"/tmp/otoswarm_px4_$i.log" 2>&1 &
  sleep 1
done

echo "[otoswarm] all $N drones spawned. logs in /tmp/otoswarm_px4_*.log"
echo "[otoswarm] mavlink ports: $(seq 14550 $((14550 + N - 1)) | tr '\n' ' ')"
wait
