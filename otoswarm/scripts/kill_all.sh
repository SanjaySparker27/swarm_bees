#!/usr/bin/env bash
# Kill entire otoswarm stack.
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "run_drone.py" 2>/dev/null || true
pkill -9 -f "gz_image_bridge.py" 2>/dev/null || true
pkill -9 -f "gz_pose_bridge.py" 2>/dev/null || true
pkill -9 -f "otoswarm/webui/server.py" 2>/dev/null || true
pkill -9 -f "QGroundControl" 2>/dev/null || true
echo "[otoswarm] stack killed"
