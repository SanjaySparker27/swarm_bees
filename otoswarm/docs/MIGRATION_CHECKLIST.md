# OtoSwarm — Mac → Ubuntu Migration Checklist

What to copy, what to skip, what to rewrite.

---

## 1. Code to copy (100% portable, no changes)

```
otoswarm/core/                  # all core modules
  ├── swarm_lanes.py            # Routa lane state machine
  ├── swarm_choreographer.py    # deterministic central planner
  ├── trajectory_predictor.py   # Skybrush-style target predictor + ShowClock
  ├── control_state.py
  ├── swarm_command.py          # NL command parser
  ├── sync_barrier.py
  └── ...

otoswarm/motion/                # all motion modules
  ├── spline_planner.py         # quintic min-jerk spline + geofence
  ├── orca3d.py
  ├── vasarhelyi_full.py
  ├── flocking.py
  ├── apf.py
  ├── formation.py
  ├── shape_formation.py
  ├── slot_assign.py            # Hungarian
  ├── patrol.py
  └── wall_repulse.py

otoswarm/px4/                   # MAVLink + watchdog
  ├── offboard.py               # PX4Offboard
  └── watchdog.py               # ground/escape/low-alt recovery

otoswarm/webui/                 # Flask + ThreeJS frontend
  ├── server.py
  ├── gz_pose_bridge.py
  ├── gz_image_bridge.py
  └── static/index.html

otoswarm/scripts/               # launchers
  ├── start_all.sh
  ├── run_sitl_5drones.sh
  ├── run_team_agents.sh
  ├── run_drone.py              # main agent entry
  ├── run_webui.sh
  ├── run_gt_bridge.sh
  ├── run_image_bridge.sh
  ├── run_vision.sh
  └── kill_all.sh

otoswarm/tests/                 # 48 pytest tests
  ├── test_lanes.py
  ├── test_choreographer.py
  ├── test_spline_planner.py
  ├── test_wall_repulse.py
  ├── train_spline_sweep.py
  └── ...

otoswarm/docs/                  # all markdown + sweep JSONs

# PX4 custom assets (REAL paths verified on Mac repo)
otoswarm/sim/worlds/swarm_yard.sdf          # custom 22×22m walled arena
otoswarm/sim/models/                         # any otoswarm-local models
Tools/simulation/gz/models/x500_mono_cam/
Tools/simulation/gz/models/x500_mono_cam_360/
Tools/simulation/gz/models/x500_mono_cam_down/
ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_x500_mono_cam_360
ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_rover_360cam
```

**Copy command (run on Mac, already done — file at `/tmp/otoswarm_ubuntu_export.tar.gz` 52MB):**
```bash
cd ~/PX4-Autopilot
tar --exclude='*.bak.*' --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
    -czf /tmp/otoswarm_ubuntu_export.tar.gz \
    otoswarm/ \
    Tools/simulation/gz/models/x500_mono_cam/ \
    Tools/simulation/gz/models/x500_mono_cam_360/ \
    Tools/simulation/gz/models/x500_mono_cam_down/ \
    ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_x500_mono_cam_360 \
    ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_rover_360cam
scp /tmp/otoswarm_ubuntu_export.tar.gz user@ubuntu-box:/tmp/
```

## 2. Files to LEAVE BEHIND on Mac

| File | Reason |
|---|---|
| `/tmp/yoloenv/` | macOS-specific brew Python venv — rebuild on Ubuntu |
| `*.bak.*` files | Old debug states |
| `/tmp/otoswarm_*.log` | Logs from old runs |
| `/tmp/otoswarm_agents_*/` | Per-session log dirs |
| `build/px4_sitl_default/` | Will rebuild on Ubuntu |
| `~/.claude/ROBOTICS_LESSONS.md` | Mac-specific quirks doc |

## 3. Mac-specific code to **rewrite or delete** on Ubuntu

| Mac quirk | Ubuntu replacement |
|---|---|
| `httplib + Security framework` CMake hack | Drop — Linux doesn't need it |
| `/tmp/yoloenv` isolated venv | Use main project venv — no ABI clash on Linux |
| gz/cv2 split into separate procs | Optional — Ubuntu handles same proc fine |
| `gz_image_bridge.py` PIL-only hack | Can use cv2 directly |
| Sequential 8s PX4 handshake retry | Reduce to 2s — Linux PX4 connects fast |

## 4. New Ubuntu-only files to ADD

```
otoswarm/sim/                   # NEW: RL training env
  ├── env_genesis.py            # Genesis quadrotor env
  ├── env_pybullet.py           # Pybullet fallback
  ├── reward.py
  └── observation.py

otoswarm/rl/                    # NEW: PPO training stack
  ├── train_ppo.py
  ├── policy_net.py
  ├── eval_policy.py
  └── export_onnx.py

otoswarm/scripts/
  ├── start_all_ubuntu.sh       # Ubuntu version (no PX4 retry loop)
  └── train_swarm.sh            # one-shot training launcher
```

## 5. Config diffs

### `otoswarm/px4/offboard.py` adjustments on Ubuntu

| Param | Mac | Ubuntu | Why |
|---|---|---|---|
| Handshake timeout | 8s | 2s | Linux PX4 connects in <1s |
| `COM_DISARM_LAND` | -1 (disabled) | -1 (same) | OK |
| Multi-instance retry | 15 attempts | 3 attempts | Linux rarely needs retry |
| Sequential spawn delay | 1.0s | 0.3s | Linux PX4 boots fast |

### `otoswarm/scripts/run_sitl_5drones.sh` — sequential vs parallel

```bash
# Mac (sequential, 8s gap per drone = 40s total)
for i in 0 1 2 3 4; do
  ./build/px4_sitl_default/bin/px4 -i $i -d ... &
  sleep 8
done

# Ubuntu (parallel-safe)
for i in 0 1 2 3 4; do
  ./build/px4_sitl_default/bin/px4 -i $i -d ... &
  sleep 0.3
done
```

## 6. Pre-flight checklist on Ubuntu

```bash
# 0. System ready
nvidia-smi                                                       # GPU visible
nvcc --version                                                   # CUDA installed
gz sim --version                                                 # Harmonic
python3 --version                                                # ≥ 3.10

# 1. PX4 builds
cd ~/PX4-Autopilot && make px4_sitl_default
ls build/px4_sitl_default/bin/px4                                # exists

# 2. Custom airframes registered
grep -r "4001_gz_x500_mono_cam" ROMFS/px4fmu_common/init.d-posix/airframes/
grep -r "4022_gz_rover_360cam" ROMFS/px4fmu_common/init.d-posix/airframes/

# 3. Custom world + model exist
ls Tools/simulation/gz/worlds/otoswarm_arena.sdf
ls Tools/simulation/gz/models/x500_mono_cam/model.sdf

# 4. Python env
source otoswarm/.venv/bin/activate
python3 -c "import pymavlink, gz.transport13, flask, numpy, scipy; print('OK')"
python3 -m pytest otoswarm/tests/ -q                             # 48 passed

# 5. Smoke launch
bash otoswarm/scripts/start_all.sh
# Expected:
#   gz sim GUI opens
#   webui at http://localhost:8088 shows 5 drones
#   /tmp/otoswarm_lanes.json shows 5/5 in CRUISE or MISSION lane

# 6. RL prereq
python3 -c "import genesis as gs; gs.init(backend=gs.gpu); print('Genesis OK')"
python3 -c "from stable_baselines3 import PPO; print('SB3 OK')"
```

## 7. First training run

```bash
# 30-second smoke test (1k steps)
python3 -m otoswarm.rl.train_ppo --total-timesteps 1000 --n-envs 4

# If reward goes from ~-50 to ~-30 → reward shaping correct → scale up
python3 -m otoswarm.rl.train_ppo --total-timesteps 5000000 --n-envs 64
```

## 8. Save sweep results from Mac

Already in `otoswarm/docs/*.json` — copy entire docs folder.

Key files:
- `iter_tune_raw.json` (2.9M) — 7160-sim search results
- `mega_sweep_raw.json` (2.4M) — 5760-sim sweep
- `big_sweep_raw.json` (435K) — 1296-sim sweep
- Latest spline_sweep results in /tmp/otoswarm_spline_sweep.json (125 cfg, winner: horizon=8s replan=0.3s lookahead=2.5s)

## 9. Latest verified state to reproduce on Ubuntu

```
ARCHITECTURE (all 48 tests passing on Mac):
├── Routa lanes      — SPAWN→PREFLIGHT→ARMED→TAKEOFF→CRUISE→MISSION→RECOVER
├── Skybrush spline  — quintic min-jerk + geofence clip
├── Choreographer    — deterministic central plan, Hungarian via gz truth
├── Wall repulse     — 10m soft, 10m hard clamp
├── Watchdog         — re-arm + AUTO_TAKEOFF + lane sync
├── PX4 params       — COM_DISARM_LAND=-1, COM_RCL_EXCEPT=4
├── Tracking session — /new_tracking endpoint bumps sid
└── Webui            — collapsible CONTROLS, NEW TRACKING button, lane chips

LAST MAC VERIFIED METRICS:
├── 4/5 drones in MISSION (d1 stuck = PX4 fault)
├── 0 collisions, min_pair 6.4m
├── 4/4 unique slot goals (Hungarian working)
├── Z stagger working (4, 5.5, 7, 8.5)
└── Mean slot error: 6-8m (target moving)

UBUNTU TARGET:
├── 5/5 drones in MISSION (PX4 stable)
├── 0 collisions
├── Mean slot error < 3m (RL policy)
└── 5M PPO training steps in ~2h on RTX 4070
```

## 10. Quick start on Ubuntu (TL;DR)

```bash
# 1. Setup (one-time, ~30min)
cd ~ && git clone https://github.com/PX4/PX4-Autopilot --recursive
cd PX4-Autopilot && bash Tools/setup/ubuntu.sh
tar xzf /tmp/otoswarm_export.tar.gz
make px4_sitl_default

# 2. Python env (~5min)
cd otoswarm && python3 -m venv .venv && source .venv/bin/activate
pip install numpy scipy pymavlink Pillow flask opencv-python \
            gz-transport gz-msgs pyapriltags \
            stable-baselines3 gymnasium torch genesis-world

# 3. Smoke test (5min)
python3 -m pytest tests/ -q                          # 48 passed
bash scripts/start_all.sh                            # 5 drones up
curl localhost:8088/lanes.json                       # all in MISSION

# 4. RL training (overnight, 2-12h)
python3 -m otoswarm.rl.train_ppo --total-timesteps 5000000

# 5. Eval trained policy in SITL
python3 -m otoswarm.rl.eval_policy --policy /tmp/otoswarm_ckpt/best_model.zip
```

---

See `UBUNTU_SETUP.md` for install detail.
See `TRAINING_GUIDE.md` for RL architecture.
See `ALGORITHM_FINAL.md` for current hand-tuned baseline.
