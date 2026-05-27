# OtoSwarm — Master Plan

GPS-denied multi-UAV swarm on PX4 SITL + gz Harmonic, mono-camera only (no stereo, no LiDAR, no RTK).

## ⚡ STATE 2026-05-24 — READY FOR UBUNTU MIGRATION

| layer | status |
|---|---|
| Routa lanes + audit JSONL | ✅ stable |
| Skybrush spline + geofence | ✅ stable (0 escapes in 60s SITL) |
| Swarm choreographer (deterministic) | ✅ 4/4 unique slots in SITL |
| Hungarian via gz truth | ✅ peer pos always fresh |
| Wall repulse + hard arena clamp | ✅ |
| Watchdog re-arm + AUTO_TAKEOFF | ✅ |
| PX4 disarm-on-land disabled | ✅ COM_DISARM_LAND=-1 |
| Webui: NEW TRACKING + collapsible | ✅ |
| 48 pytest tests | ✅ all pass |
| **PX4 macOS multi-instance** | ⚠️ **75% drone success — BOTTLENECK** |

**Next move**: migrate to Ubuntu + train PPO neural policy.
See `UBUNTU_SETUP.md`, `TRAINING_GUIDE.md`, `MIGRATION_CHECKLIST.md`.

## North Star

N quadrotors spawn at unknown positions in unknown world. Each runs identical code. Within ~10s they:
1. Solve common reference frame via visual rendezvous
2. Elect cluster leader via Raft (pose-weighted)
3. Replicate pose + map_delta over event-triggered channel
4. Split frontier exploration via energy-aware CBBA
5. Avoid each other via 3D ORCA + flocking
6. Tolerate Byzantine drones, dropouts, jam, spoof

No GPS. No external infrastructure. Only mono RGB + IMU + comm radio.

## Layer stack

```
L5 MISSION    LLM intent (optional NIM)
L4 TASK       CBBA-energy-async + preempt
L3 STATE      Raft (pose-weighted + ET-gated) + Byzantine stream filter
L2 LOCALIZE   Mono-VIO (Depth Anything V2 + ORB + IMU) + frame_solver
L1 MOTION     3D ORCA + adaptive flocking + APF goal
L0 TRANSPORT  ROS2 DDS sim / MAVLink mesh real
```

## Bug fixes vs source algos (novelty per layer)

| Source | Bug | OtoSwarm fix |
|---|---|---|
| SwarmRaft | Election storm, fixed heartbeat | Pose-weighted election + ET-gated replication |
| SwarmRaft | Discrete Byzantine vote only | Streaming median+3σ pose filter |
| CBBA | O(n²) sync, Euclidean bid | Async cluster gossip, energy bid, preempt stuck |
| ORCA | 2D, head-on deadlock, perfect sensing | 3D cone, asymmetry inject, σ-inflated half-plane |
| Vásárhelyi | Hard gains | Speed-adaptive gains, time-decayed neighbor weight |
| APF | Local minima | Tangent escape after ε-grad stall |
| Kimera-Multi | False loop closures, hard merge jump | Semantic+geom gate, lerp SE(3) soft merge |
| Mono depth | Scale drift, sky/dynamic hallucinate | Ground anchor + VIO scale lock, semantic mask |
| PX4 | OFFBOARD speed unlimited, port 14540 empty | Vel setpoints only, bind 14550, heartbeat 0.8s |

## File map

```
otoswarm/
├── core/
│   ├── raft_node.py            pose-weighted ET-gated Raft
│   ├── byzantine_stream.py     rolling median+3σ pose gate
│   ├── cbba.py                 async energy-aware CBBA
│   └── cluster_partition.py    k-medoids TLC partition
├── sense/
│   ├── vio.py                  mono-VIO (ORB + DA-V2 + IMU)
│   ├── frame_solver.py         SE(3) rendezvous + g2o soft merge
│   ├── visual_peer_range.py    bearing+depth peer detect
│   └── loop_close_semantic.py  YOLO+desc+IoU gate
├── perception/
│   ├── mono_depth.py           Depth Anything V2 wrapper
│   ├── sky_mask.py             HSV+semantic sky reject
│   ├── dynamic_mask.py         YOLO-World moving class mask
│   └── frontier.py             frontier extractor for CBBA tasks
├── motion/
│   ├── orca3d.py               3D cone VO + asymmetry breaker
│   ├── flocking.py             adaptive Vásárhelyi
│   └── apf.py                  goal-attract + tangent escape
├── px4/
│   ├── offboard.py             vel setpoint 25Hz, heartbeat keepalive
│   └── arm_helper.py
├── comms/
│   ├── transport.py            abstract pub/sub
│   ├── ros2_dds.py             sim transport
│   ├── mavlink_mesh.py         real transport
│   └── et_gate.py              event-trigger gating
├── sim/
│   ├── models/quad_mono/       x500 + mono_cam + IMU
│   ├── worlds/swarm_yard.sdf   spawn ground
│   └── launch/                 multi-drone PX4 SITL launch
├── scripts/
│   ├── spawn_swarm.sh          launch N drones
│   ├── kill_all.sh
│   └── run_drone.py            per-drone entrypoint
├── webui/                      C++ multi-drone view (port slam_rover)
├── tests/                      regression per bug fix
├── configs/swarm.yaml          tuning knobs
└── docs/MASTER_PLAN.md         this file
```

## Build order

| Phase | Drones | Add | Validate |
|---|---|---|---|
| P0 | 1 | mono depth + VIO works | drone hovers, depth map sane |
| P1 | 2 | ROS2 DDS pose share | both in same map ±0.5m |
| P2 | 2 | AprilTag rendezvous + frame solver | common origin lock <10s |
| P3 | 3 | Raft pose-weighted election | kill leader → re-elect <2s |
| P4 | 4 | CBBA energy-async | no two on same frontier |
| P5 | 4 | 3D ORCA + flocking | no collisions @ crossover |
| P6 | 6 | ET-gate transport | msg rate −50%+ |
| P7 | 6 | Byzantine pose inject | spoofed drone rejected <500ms |
| P8 | 8+ | TLC cluster partition | scale test |

## Validation truth set

- World walls @ ±10m → reconstructed within ±0.5m
- Cloud points capped, decay 12s, raycast erase
- Drone pose error < 1m after 60s flight (no GPS)
- Loop closure recall >90%, precision >95% (semantic gate)
- Comm msg rate < 50/drone/s after ET gate
- Survives 30% drone dropout

## PX4-specific lessons (from ROBOTICS_LESSONS.md)

- OFFBOARD velocity setpoints only (not position → unlimited speed)
- Bind `udpin:0.0.0.0:14550` (not 14540)
- Stream GCS heartbeat every 0.8s or PX4 demotes OFFBOARD
- Force-arm magic `21196` to bypass health check
- gz sim server (`-s`) and GUI (`-g`) in separate processes on macOS
- YOLO-World in isolated venv `/tmp/yoloenv` (brew Python ABI mismatch)
- httplib needs `-framework Security -framework CoreFoundation` on macOS
