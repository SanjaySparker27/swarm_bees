#!/usr/bin/env bash
# OtoSwarm master start — one command to bring up the full stack.
#
# Order:
#   1. clean kill stale procs
#   2. PX4 SITL + gz Harmonic (server + GUI)  — 5 drones
#   3. gz image bridge   (writes JPEGs for webui MJPEG)
#   4. gz pose bridge    (writes ground-truth JSON for webui)
#   5. webui (Flask :8088)
#   6. otoswarm agents   (PX4 OFFBOARD, line formation chasing Team B)
#   7. QGroundControl    (auto-binds UDP 14550)
#
# Each step logs to /tmp/otoswarm_*.log
#
# Stop everything:  ~/PX4-Autopilot/otoswarm/scripts/kill_all.sh
set -e
PX4_ROOT="${PX4_ROOT:-$HOME/PX4-Autopilot}"
SCRIPTS="$PX4_ROOT/otoswarm/scripts"

echo "[otoswarm] [0/7] killing prior stack..."
pkill -9 -f "px4_sitl_default" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "run_drone.py" 2>/dev/null || true
pkill -9 -f "gz_image_bridge.py" 2>/dev/null || true
pkill -9 -f "gz_pose_bridge.py" 2>/dev/null || true
pkill -9 -f "QGroundControl" 2>/dev/null || true
sleep 4

echo "[otoswarm] [1/7] PX4 SITL + gz Harmonic 5 drones..."
"$SCRIPTS/run_sitl_5drones.sh" >/tmp/otoswarm_sitl.log 2>&1 &
echo "  log: /tmp/otoswarm_sitl.log"
sleep 45

echo "[otoswarm] [2/7] gz image bridge → /tmp/otoswarm_cam_*.jpg..."
"$SCRIPTS/run_image_bridge.sh" >/tmp/otoswarm_bridge.log 2>&1 &
sleep 3

echo "[otoswarm] [3/7] gz ground-truth pose bridge..."
"$SCRIPTS/run_gt_bridge.sh" >/tmp/otoswarm_gt.log 2>&1 &
sleep 3

echo "[otoswarm] [3b/7] vision CV pipeline (ORB + AprilTag + depth)..."
"$SCRIPTS/run_vision.sh" >/tmp/otoswarm_vision.log 2>&1 &
sleep 2

echo "[otoswarm] [4/7] webui :8088..."
# Don't restart webui if already up (user keeps browser tab alive)
pgrep -f "webui/server.py" >/dev/null || {
  "$SCRIPTS/run_webui.sh" >/tmp/otoswarm_webui.log 2>&1 &
  sleep 3
}

echo "[otoswarm] [5/7] team agents (line formation, V+figure8 default)..."
"$SCRIPTS/run_team_agents.sh" >/tmp/otoswarm_agents.log 2>&1 &
sleep 75

echo "[otoswarm] [6/6] open webui in browser..."
open "http://localhost:8088" 2>/dev/null

echo ""
echo "[otoswarm] ════════════════════════════════════════════"
echo "[otoswarm]   gz GUI:         look for 'Gazebo Sim' window"
echo "[otoswarm]   webui:          http://localhost:8088"
echo "[otoswarm]   QGC:            opened (Vehicle dropdown → 5 vehicles)"
echo "[otoswarm]   tail logs:      tail -f /tmp/otoswarm_*.log"
echo "[otoswarm]   kill stack:     ~/PX4-Autopilot/otoswarm/scripts/kill_all.sh"
echo "[otoswarm] ════════════════════════════════════════════"
