# swarm_bees — GPS-denied multi-UAV swarm

PX4 SITL + gz Harmonic, 5-drone two-team coordination (4 chasers + 1 target),
deterministic Skybrush-style spline planner, Routa lane state machine,
WebUI + QGC integration.

> Originally developed on macOS arm64 as `otoswarm`. This repo is the Ubuntu
> training fork — primary platform target is **Ubuntu 22.04 + CUDA GPU**
> for RL training.

---

## Status

| layer | state |
|---|---|
| Routa lanes + audit JSONL | ✅ |
| Skybrush quintic spline + geofence | ✅ |
| Deterministic choreographer (Hungarian via gz truth) | ✅ |
| Wall repulse + hard arena clamp (10m) | ✅ |
| Watchdog: re-arm + AUTO_TAKEOFF + lane sync | ✅ |
| PX4 disarm-on-land disabled (`COM_DISARM_LAND=-1`) | ✅ |
| Webui: NEW TRACKING button + collapsible CONTROLS + lane chips | ✅ |
| 48 pytest tests | ✅ pass |
| RL training infra (Genesis + PPO) | 🚧 docs ready, code TBD |

---

## Quickstart on Ubuntu 22.04

```bash
# 1. Clone repo
git clone https://github.com/SanjaySparker27/swarm_bees.git
cd swarm_bees

# 2. PX4 setup (one-time, ~30min)
cd ~ && git clone https://github.com/PX4/PX4-Autopilot --recursive
cd PX4-Autopilot && bash Tools/setup/ubuntu.sh

# 3. Drop otoswarm + assets into PX4 tree
cp -r ~/swarm_bees/otoswarm ./
cp -r ~/swarm_bees/px4_assets/models/* Tools/simulation/gz/models/
cp ~/swarm_bees/px4_assets/airframes/* ROMFS/px4fmu_common/init.d-posix/airframes/
make px4_sitl_default

# 4. Python venv
cd otoswarm
python3 -m venv .venv && source .venv/bin/activate
pip install numpy scipy pymavlink Pillow flask opencv-python \
            gz-transport gz-msgs pyapriltags pytest

# 5. Test
python3 -m pytest tests/ -q          # expect 48 passed
bash scripts/start_all.sh            # 5 drones up, webui :8088
```

---

## Docs

| file | what |
|---|---|
| `otoswarm/docs/MASTER_PLAN.md` | architecture north star + current state |
| `otoswarm/docs/UBUNTU_SETUP.md` | full Ubuntu install — PX4, gz, CUDA, ROS2 |
| `otoswarm/docs/TRAINING_GUIDE.md` | PPO RL stack design — Genesis env, reward, curriculum |
| `otoswarm/docs/MIGRATION_CHECKLIST.md` | what to copy, what to skip from Mac repo |
| `otoswarm/docs/ALGORITHM_FINAL.md` | hand-tuned baseline algorithm reference |
| `otoswarm/docs/ADR-*.md` | architecture decisions |
| `otoswarm/docs/*_SWEEP*.md` | parameter sweep result summaries |

---

## Architecture

```
L5 MISSION    NL command bar (parse_command)
L4 TASK       Routa lanes (SPAWN→PREFLIGHT→ARMED→TAKEOFF→CRUISE→MISSION→RECOVER)
L3 PLAN       SwarmChoreographer (deterministic, Hungarian via gz truth)
L2 TRAJECTORY SplineFollower (quintic min-jerk, geofence baked-in)
L1 SAFETY     wall_repulse + hard arena clamp + ORCA + watchdog
L0 TRANSPORT  PX4 OFFBOARD (MAVLink) + multicast UDP intel + gz truth
```

## Repo layout

```
swarm_bees/
├── README.md
├── otoswarm/
│   ├── core/                    # lanes, choreographer, predictor, control_state
│   ├── motion/                  # spline, ORCA, vasarhelyi, APF, wall_repulse
│   ├── px4/                     # PX4Offboard + watchdog
│   ├── perception/              # CV pipeline (ORB + AprilTag)
│   ├── webui/                   # Flask + ThreeJS frontend
│   ├── scripts/                 # start_all.sh, run_drone.py, run_*.sh
│   ├── sim/worlds/              # gz world SDF
│   ├── tests/                   # 48 pytest + sweep harnesses
│   ├── configs/                 # YAML config
│   └── docs/                    # all markdown + sweep JSONs
└── px4_assets/
    ├── models/                  # x500_mono_cam, x500_mono_cam_360, x500_mono_cam_down
    └── airframes/               # 4022_gz_x500_mono_cam_360, 4022_gz_rover_360cam
```

---

## Test

```bash
python3 -m pytest otoswarm/tests/ -q
```

## License

See `LICENSE` — defaults to author's choice (add MIT/BSD).
