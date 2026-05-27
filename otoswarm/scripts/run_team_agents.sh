#!/usr/bin/env bash
# Spawn 5 team-aware otoswarm agents.
# Drones 0-3 → Team A (chase). Drone 4 → Team B (target patrol).
set -e

PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
LOG_DIR="/tmp/otoswarm_agents_$(date +%s)"
mkdir -p "$LOG_DIR"
echo "[otoswarm-agents] logs: $LOG_DIR"

PY=/opt/homebrew/bin/python3
NOPX4=""             # "" = attach to PX4 (real flight). "--no-px4" = virtual.

# cd to repo root so 'otoswarm.*' imports work
cd "$PX4_ROOT"

# Reset sync barrier via Python (guard hooks block rm -rf on /tmp)
$PY -c "from otoswarm.core.sync_barrier import reset; reset()"

# Team B (drone 4) — target patrol
$PY -u "$PX4_ROOT/otoswarm/scripts/run_drone.py" \
  --id 4 $NOPX4 --target-pattern patrol \
  >"$LOG_DIR/drone_4_TeamB.log" 2>&1 &
PIDS=($!)
sleep 1

# Team A (drones 0-3) — chasers
for i in 0 1 2 3; do
  $PY -u "$PX4_ROOT/otoswarm/scripts/run_drone.py" \
    --id $i $NOPX4 \
    >"$LOG_DIR/drone_${i}_TeamA.log" 2>&1 &
  PIDS+=($!)
  sleep 0.4
done

echo "[otoswarm-agents] PIDs: ${PIDS[*]}"
echo "[otoswarm-agents] tail -f $LOG_DIR/drone_*.log"

trap "kill ${PIDS[*]} 2>/dev/null || true" INT TERM
wait
