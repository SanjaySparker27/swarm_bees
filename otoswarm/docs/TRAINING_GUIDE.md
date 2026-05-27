# OtoSwarm — RL Training Guide (Ubuntu + GPU)

Train a neural swarm-coordination policy that beats the hand-tuned spline +
choreographer stack. Target: deploy as drop-in replacement in `run_drone.py`.

---

## 0. Why train?

Current hand-tuned stack (spline + Hungarian + choreographer):
- 0 collisions, 0 duplicate goals, 4/4 unique slots ✓
- Mean slot error 6-8m (drones lag moving target by ~1s)
- d1 stuck on PX4 macOS multi-instance bug (firmware fault)

**RL policy can learn:**
- Better anticipation (no fixed lookahead)
- Adaptive separation under evasive target
- Soft collision-avoidance learnt from reward, not hard ORCA
- Robustness to PX4 timing jitter
- Coordination under partial communication loss

---

## 1. Architecture

```
┌──────────────────────────────────────────────────────────┐
│  PPO Policy (3-layer MLP, 256-256-256)                   │
│  Input:  obs (N_drones × obs_dim)                        │
│  Output: per-drone 3D vel setpoint                       │
└──────────────────────────────────────────────────────────┘
            ▲                              │
            │ reward                       │ action
            │                              ▼
┌──────────────────────────────────────────────────────────┐
│  GenesisEnv (gymnasium env, vectorized N_envs)            │
│  - 5 drones x 13-dim state                                │
│  - Physics: Genesis quadrotor (1500 Hz)                   │
│  - Target patrol: figure8/circle/evasive                  │
│  - Reward shaped from spline target distance              │
└──────────────────────────────────────────────────────────┘
```

## 2. Observation (per drone, 32-dim)

```
own_pos_xyz (3) +
own_vel_xyz (3) +
own_yaw (1) +
target_pos_xyz (3) +
target_vel_xyz (3) +
slot_offset_xyz (3) — Hungarian-assigned slot relative to target
peer_relative_xyz × 3 (9) — nearest 3 peers, relative coords
arena_distances (4) — distance to ±x/±y walls
lane_one_hot (3) — TAKEOFF / MISSION / RECOVER
```

## 3. Action (per drone, 3-dim continuous)

```
action ∈ [-1, 1]^3 → scaled to ±max_vel (3.0 m/s)
sent as vx_world_enu, vy_world_enu, vz_world_enu
```

## 4. Reward (per drone, per step dt=0.05s)

```
r = - 0.5 * ||pos - slot||          # slot tracking
    - 100  * (out_of_arena)         # geofence
    - 50   * (z < 0.5)              # ground avoidance
    + 10   * (||pos - slot|| < 1)   # in-slot bonus
    - 5    * min(peer_dist - 1.5, 0) # separation
    - 0.02 * ||action||²            # energy
    + 1    * (target_in_field_of_view)  # situational awareness
```

Episode termination: `t > 60s` OR all chasers locked-on for 3s.

## 5. Repo layout (new files needed)

```
otoswarm/
├── sim/
│   ├── __init__.py
│   ├── env_genesis.py        # Genesis-backed gymnasium env
│   ├── env_pybullet.py       # Pybullet fallback (no GPU)
│   ├── reward.py             # shared reward shaping
│   └── observation.py        # obs builder
├── rl/
│   ├── train_ppo.py          # stable-baselines3 PPO trainer
│   ├── policy_net.py         # custom MLP w/ residual blocks
│   ├── eval_policy.py        # run trained policy in SITL
│   └── export_onnx.py        # export for inference in agent
└── tests/
    ├── test_env_smoke.py     # env step + reset + space check
    └── test_reward.py
```

## 6. Install training stack

```bash
source ~/PX4-Autopilot/otoswarm/.venv/bin/activate
pip install genesis-world stable-baselines3[extra] gymnasium torch tensorboard
# Verify:
python3 -c "import genesis as gs; gs.init(backend=gs.gpu); print('OK')"
python3 -c "from stable_baselines3 import PPO; print('SB3 OK')"
```

## 7. Quick env template (drop in `otoswarm/sim/env_genesis.py`)

```python
import gymnasium as gym
import numpy as np
import genesis as gs

class SwarmEnv(gym.Env):
    metadata = {"render_modes": ["human", "rgb_array"]}

    def __init__(self, n_drones=5, n_chasers=4, arena=10.0, dt=0.05):
        self.n_drones = n_drones
        self.n_chasers = n_chasers
        self.arena = arena
        self.dt = dt
        self.obs_dim = 32
        self.action_space = gym.spaces.Box(
            low=-1, high=1, shape=(n_chasers, 3), dtype=np.float32)
        self.observation_space = gym.spaces.Box(
            low=-np.inf, high=np.inf, shape=(n_chasers, self.obs_dim), dtype=np.float32)
        self._build_scene()

    def _build_scene(self):
        if not gs.scene_built:
            gs.init(backend=gs.gpu)
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=self.dt),
            show_viewer=False,
        )
        self.drones = []
        for i in range(self.n_drones):
            d = self.scene.add_entity(gs.morphs.Drone(file="urdf/drone/cf2x.urdf"))
            self.drones.append(d)
        self.scene.build()

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        # spawn drones in 4 corners + target center
        # reset target patrol phase
        return self._obs(), {}

    def step(self, action):
        # apply vel commands to chaser drones
        for i, d in enumerate(self.drones[:self.n_chasers]):
            v = np.array(action[i]) * 3.0
            d.set_velocity(v)
        # advance target patrol
        self._step_target()
        self.scene.step()
        obs = self._obs()
        rew = self._reward()
        done = self._done()
        return obs, rew, done, False, {}

    def _obs(self): ...
    def _reward(self): ...
    def _done(self): ...
    def _step_target(self): ...
```

## 8. PPO train script

```bash
python3 -m otoswarm.rl.train_ppo \
    --n-envs 64 \
    --total-timesteps 5000000 \
    --learning-rate 3e-4 \
    --batch-size 4096 \
    --tensorboard-log /tmp/otoswarm_tb
```

Expected:
- 5M steps, 64 parallel envs = ~2h on RTX 4070
- Episode reward should converge from ~-2000 to ~+200

## 9. Curriculum (gradual difficulty)

| Phase | Steps | Target behavior | n_drones |
|---|---|---|---|
| 1 | 0-500k | Hover at fixed slot | 1 |
| 2 | 500k-1.5M | Track stationary target | 4 |
| 3 | 1.5M-3M | Track patrol target (figure8) | 4 |
| 4 | 3M-5M | Track evasive target, peer occlusion | 4 |

Implement via `env.set_difficulty(level)` called from train script.

## 10. Sim-to-real (back to PX4 SITL)

```python
# In run_drone.py — add neural-policy fallback after choreographer
import torch
from otoswarm.rl.policy_net import SwarmPolicy

policy = SwarmPolicy.load("/tmp/policy_5M.pt")
policy.eval()

# In control loop, when lane == MISSION:
obs = build_obs(pos, vel, target, peers, slot)
with torch.no_grad():
    action = policy(torch.tensor(obs).float()).numpy()
safe_vel = action * max_vel
px4.set_velocity_world_enu(*safe_vel)
```

Run both side-by-side: drones 0,1 use spline+choreographer, drones 2,3 use
trained policy. Compare metrics in webui.

## 11. Eval metrics (auto-collected)

| Metric | Target |
|---|---|
| Mean slot error | < 1.5 m |
| Collision events | 0 |
| Arena exits | 0 |
| Mean episode reward | > +150 |
| Recovery time (after fault) | < 3 s |
| Capture distance (chase) | < 2 m sustained |

## 12. Comparison ground truth

Hand-tuned baseline (current spline + choreographer) achieved:
- Mean slot error: 6.4m (target moving, lookahead 1.5s)
- Collisions: 0
- Arena exits: 0
- 75% drone success rate (PX4 macOS fault)

**Pass criterion for RL: ≥ 50% slot-error improvement (≤ 3.2m) on Ubuntu.**

---

## 13. Recommended training schedule

| Day | Task |
|---|---|
| 1 | Build env_genesis.py, smoke-test reset/step |
| 2 | Reward shaping + curriculum phase 1 (1M steps) |
| 3 | Curriculum phases 2-4 (4M steps) |
| 4 | Eval policy in pure sim — verify > 50% improvement |
| 5 | Drop into PX4 SITL via export_onnx → run_drone.py |
| 6-7 | Side-by-side comparison + final tuning |

## 14. Saving / loading checkpoints

Stable-baselines3 auto-saves every `--save-freq` steps to `/tmp/otoswarm_ckpt/`.
Best model (max eval reward) saved separately.

```bash
# Resume training
python3 -m otoswarm.rl.train_ppo \
    --resume-from /tmp/otoswarm_ckpt/best_model.zip \
    --total-timesteps 5000000
```

## 15. Distributed training (optional, multi-GPU)

```bash
# Use SB3 SubprocVecEnv with N workers per GPU
CUDA_VISIBLE_DEVICES=0,1 python3 -m otoswarm.rl.train_ppo \
    --n-envs 128 --n-gpus 2
```

---

## TL;DR launch

```bash
cd ~/PX4-Autopilot
source otoswarm/.venv/bin/activate
# Build scaffolding once
python3 -m otoswarm.tests.test_env_smoke
# Train
python3 -m otoswarm.rl.train_ppo --total-timesteps 5000000
# Eval in SITL
python3 -m otoswarm.rl.eval_policy --policy /tmp/otoswarm_ckpt/best_model.zip
# Watch tensorboard
tensorboard --logdir /tmp/otoswarm_tb
```
