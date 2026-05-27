#!/usr/bin/env bash
# Spawn N otoswarm Python agents — one per drone — after SITL is up.
# Each agent connects to its PX4 instance via OFFBOARD MAVLink port (14580+i).
# Uses UDP multicast for peer comms (see otoswarm/comms/transport.py).
#
# Usage: ./run_swarm_agents.sh [N]
set -e

N=${1:-4}
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
LOG_DIR="/tmp/otoswarm_agents_$(date +%s)"
mkdir -p "$LOG_DIR"
echo "[otoswarm-agents] logs: $LOG_DIR"

PEERS=$(seq -s, 0 $((N-1)))

AGENT_PIDS=()
for i in $(seq 0 $((N-1))); do
  echo "[otoswarm-agents] launching drone agent $i (peers=$PEERS)"
  python3 -u "$PX4_ROOT/otoswarm/scripts/run_drone.py" \
    --id $i --peers "$PEERS" \
    >"$LOG_DIR/drone_$i.log" 2>&1 &
  AGENT_PIDS+=($!)
  sleep 0.5
done

echo "[otoswarm-agents] all $N agents launched. PIDs: ${AGENT_PIDS[*]}"
echo "[otoswarm-agents] tail logs: tail -f $LOG_DIR/drone_*.log"

trap "echo '[otoswarm-agents] cleanup'; kill ${AGENT_PIDS[*]} 2>/dev/null || true" INT TERM
wait
