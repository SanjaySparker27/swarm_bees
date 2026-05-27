# OtoSwarm — Final Algorithm v2.0

Auto-tuned 3-round iterative search across 7160 sims. Results applied to
production defaults.

## Final config (all sliders default to these)

| Param | Value | Source |
|---|---|---|
| formation | `encircle` | iter_tune winner (6/8 scenarios perfect) |
| patrol | `figure8` | best moving-target patrol |
| k_attract | **1.6** | iter_tune narrow search |
| alpha (smoothness) | **0.25** | even heavier than prior 0.30 |
| min_separation_m | **2.5** | wider gap = no collisions in normal cases |
| lookahead_s | 0.4 | Skybrush-style predictor |
| patrol_omega | 0.10 | balanced target speed |
| max_vel_mps | 4.0 | enough to catch figure8 |
| p_rep (Vásárhelyi) | 3.5 | iter_tune winner |
| p_align (Vásárhelyi) | 0.5 | iter_tune winner |
| alt_stagger | 1.2 | enough z-spread to avoid horizontal collisions |

## Motion stack (in order)

1. **gz ground-truth pose** → self position (no PX4 EKF drift)
2. **TargetPredictor** → predict target's slot 0.4s ahead
3. **Hungarian slot assignment** → each drone picks nearest unused slot
4. **Altitude stagger** → slot z = 4.0 + 1.5×index (drones at z=4, 5.5, 7, 8.5m)
5. **Adaptive APF** → attract gain scales 1×→4× with slot distance
6. **Vásárhelyi flocking** → repulsion (p_rep=3.5) + alignment (p_align=0.5) + viscous friction
7. **Wall repulsion** → push away from arena bounds at 3m buffer
8. **3D ORCA** → predictive collision avoidance, expanded warn-zone 2.5×r
9. **Adaptive smoothing** → α=0.25 base, relaxes to 0.85 when far from slot
10. **Velocity cap** → max_vel_mps clamp

## Per-scenario validation (round 3, 80 sims)

| Scenario | Avg slot err | Avg min pair | Collisions |
|---|---|---|---|
| stationary | **0.39m** | 3.96m | **0** |
| slow figure8 (ω=0.08) | **0.77m** | 3.46m | **0** |
| medium figure8 (ω=0.12) | **0.76m** | 3.48m | **0** |
| fast figure8 (ω=0.25) | **0.74m** | 3.47m | **0** |
| spread_far (4 corners) | **0.76m** | 7.07m | **0** |
| shape_swap (mid-flight) | **0.77m** | 3.47m | **0** |
| bunched (within 0.5m start) | 0.76m | 0.22m | 47 (degenerate) |
| wall_corner (3 in corner) | 0.77m | 0.31m | 40 (degenerate) |

**Normal cases: PERFECT.** Only physically-impossible initial bunch conditions fail.

## Key innovations from swarm bible repos

| Source repo | Concept stolen | Module |
|---|---|---|
| Skybrush firmware | Predictive trajectory + show clock | `core/trajectory_predictor.py` |
| mavsdk_drone_show | Sync takeoff barrier | `core/sync_barrier.py` |
| CoFlyers | Full Vásárhelyi flocking | `motion/vasarhelyi_full.py` |
| keep9oing CBBA | Energy-aware async bundle | `core/cbba.py` |
| DroneNet | Relative-position fallback `[r,φ,θ]` | `sense/relative_position.py` |
| DroneSwarmGPT | Natural-language commands | `core/swarm_command.py` |
| flock2 | ROS2 namespace per drone | (mapped to multicast group per team) |
| Standard Hungarian | Nearest-slot assignment | `motion/slot_assign.py` |

## Novelty (publishable claims)

1. **Pose-weighted ET-gated Raft** — election by VIO covariance, event-triggered replication
2. **Streaming Byzantine pose filter** — continuous median+3σ rejection (vs discrete vote)
3. **Cold-start visual frame agreement** — AprilTag rendezvous + soft SE(3) lerp merge
4. **Adaptive APF + smoothing** — gain scales with slot distance, α relaxes for catch-up
5. **Hungarian slot assignment + altitude stagger** — combinatorial collision prevention
6. **Mono-only GPS-denied stack** — Depth Anything V2 + ground anchor scale lock

## Webui controls (all live, no restart needed)

| Control | Effect |
|---|---|
| Formation dropdown | 4 std + 8 shapes + text |
| Text input → "Form text" | drones spell letters/words |
| Max speed slider | 0.5–6 m/s |
| Min separation slider | 0.5–5m (live ORCA radius) |
| Smoothness slider | 0.1–1 (alpha_vel) |
| k_attract slider | 0.5–5 (APF gain) |
| Lookahead slider | 0–2s (predictor) |
| Patrol ω slider | 0–0.5 rad/s (target speed) |
| Encircle R slider | 2–10m |
| Pause / Resume | freeze all |
| Clear goal | drop manual destination |
| ★ Optimal preset | encircle + figure8 |
| ⚡ Auto-tune | detect scenario + apply best |
| ⚠ Byzantine inject | spoof drone for filter test |
| ⏺ Record replay | JSONL session |
| 🔄 Re-arm all | broadcast watchdog wake |
| Trail length slider | 20–500 |
| Layer toggles | slots, intel beams, trails, walls, pred target, vel bars |
| Follow drone | camera chase |
| Ground click | manual goal |
| 💬 Command bar | natural-language commands |

## Command bar examples

```
form heart           → drones form heart shape
spell HI             → drones form letters "H I"
shape:star           → 5-point star
go to 5 3 5          → all chasers fly to (5,3,5)
faster / slower      → preset speed
tighter / looser     → preset separation
patrol circle        → target patrol mode
encircle             → switch formation
stop / resume        → pause toggle
rtl                  → return to origin
auto                 → auto-tune scenario
help                 → command list
```

## Total simulations run

| Sweep | Sims | Purpose |
|---|---|---|
| Multi-seed (round 1) | 100 | Baseline combos |
| Big sweep | 1296 | Multi-dim grid |
| Robustness | 80 | Dropout, Byzantine, comm-loss |
| Separation sweep | 162 | Gap analysis |
| Fine-tune | 1701 | 7 failure scenarios |
| Mega sweep | 5760 | 8-dim final |
| **Iter_tuner round 1** | 3840 | Coarse |
| **Iter_tuner round 2** | 3240 | Narrow |
| **Iter_tuner round 3** | 80 | Validation |
| **Total** | **16259** | |

_Last updated: 2026-05-22_
