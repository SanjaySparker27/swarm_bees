# OtoSwarm — Ubuntu 22.04 Setup Guide

Full install path to run + train OtoSwarm on Ubuntu (PX4 SITL is **massively** more
stable on Linux than macOS arm64). Tested on Ubuntu 22.04 LTS, x86_64 + arm64.

---

## 0. Why Ubuntu over macOS?

| Issue | macOS arm64 | Ubuntu 22.04 |
|---|---|---|
| PX4 multi-instance heartbeat | Race conditions every restart | Rock-solid |
| `gz sim` single-proc | Segfault (need PX4 wrapper) | Just works |
| ROS2 Humble | Manual brew chaos | `apt install` |
| Genesis GPU accel | Metal (limited) | CUDA (full) |
| Crazyswarm2 | Unsupported | Native |
| Headless training | Hard | Easy via Xvfb |

**Target: 100% PX4 stability, GPU-accelerated RL training.**

---

## 1. System install (one-time)

```bash
# Base toolchain
sudo apt update && sudo apt upgrade -y
sudo apt install -y build-essential cmake ninja-build git \
    python3 python3-pip python3-venv python3-dev \
    libgtest-dev libopencv-dev pkg-config \
    libgz-transport13-dev libgz-msgs10-dev \
    curl wget unzip net-tools

# Add Open Robotics apt repo for gz Harmonic
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
    --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
    http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic
```

## 2. PX4 clone + build

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh
# build SITL
make px4_sitl gz_x500
# Confirm gz Harmonic GUI appears
```

If first launch fails: `sudo apt install -y libfuse2` + retry.

## 3. Copy OtoSwarm code from Mac

On Mac:
```bash
cd ~/PX4-Autopilot
tar czf /tmp/otoswarm_export.tar.gz \
    otoswarm/ \
    Tools/simulation/gz/worlds/otoswarm_arena.sdf \
    Tools/simulation/gz/models/x500_mono_cam/ \
    ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500_mono_cam \
    ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_rover_360cam
scp /tmp/otoswarm_export.tar.gz user@ubuntu-box:/tmp/
```

On Ubuntu:
```bash
cd ~/PX4-Autopilot
tar xzf /tmp/otoswarm_export.tar.gz
# Rebuild PX4 to pick up the new airframe
make px4_sitl gz_x500
```

## 4. Python deps (venv)

```bash
cd ~/PX4-Autopilot/otoswarm
python3 -m venv .venv
source .venv/bin/activate
pip install -U pip wheel
pip install -r requirements.txt   # if present, else manual:
pip install numpy scipy pymavlink Pillow flask opencv-python \
            gz-transport gz-msgs pyapriltags \
            stable-baselines3 gymnasium torch genesis-world
```

## 5. Cuda / GPU check (for RL)

```bash
nvidia-smi          # confirm GPU visible
python3 -c "import torch; print('cuda:', torch.cuda.is_available(), torch.cuda.get_device_name(0))"
python3 -c "import genesis as gs; gs.init(backend=gs.gpu)"
```

If no GPU: Genesis still runs on CPU (slower, ~50x realtime instead of 1000x).

## 6. Headless display (server-only Ubuntu)

```bash
sudo apt install -y xvfb x11-utils
Xvfb :99 -screen 0 1920x1080x24 &
export DISPLAY=:99
# Now `gz sim` runs without a real monitor
```

## 7. ROS2 Humble (optional, for Crazyswarm2 + advanced multi-drone)

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y ros-humble-desktop python3-colcon-common-extensions
source /opt/ros/humble/setup.bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

## 8. Smoke-test full stack

```bash
cd ~/PX4-Autopilot
bash otoswarm/scripts/start_all.sh
# Watch:
#   gz sim window opens
#   webui at http://localhost:8088 shows 5 drones
#   tail -f /tmp/otoswarm_agents.log
```

Expected on Ubuntu: 5/5 drones airborne, 0 crashes over 5min, lanes flow
`SPAWN → PREFLIGHT → ARMED → TAKEOFF → CRUISE → MISSION`.

## 9. Common Ubuntu-specific tweaks

| Symptom | Fix |
|---|---|
| `gz transport` "no node found" | `export GZ_PARTITION=otoswarm` before launch |
| MAVLink ports refused | `sudo ufw allow 14550:14584/udp` |
| Spawn segfault | `sudo sysctl -w vm.max_map_count=262144` |
| Headless RViz | Use `xvfb-run -a python3 train.py` |

---

## 10. Performance reference

| Sim | macOS (M-series) | Ubuntu + RTX 4070 |
|---|---|---|
| PX4 SITL 1 drone | ~realtime | 4x realtime |
| PX4 SITL 5 drones | 0.7x (unstable) | 3x (stable) |
| Genesis pure | 100x | 1500x |
| Pybullet pure | 50x | 200x |
| RL PPO 1M steps (5 drones) | ~24h | **~2h** |

---

See `TRAINING_GUIDE.md` for the RL pipeline.
See `MIGRATION_CHECKLIST.md` for what to copy and what to skip.
