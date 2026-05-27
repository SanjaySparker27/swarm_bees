# OtoSwarm

GPS-denied multi-UAV swarm on PX4 SITL + Gazebo Harmonic with monocular camera only.

> Two-team scenario: 4 chasers (Team A) follow 1 target (Team B). No cross-team comms. Team A knows Team B via one-way intel feed. Full webui + QGC integration.

## Capability at a glance

| Layer | Tech | Status |
|---|---|---|
| State agreement | Pose-weighted ET-gated Raft | ✓ working |
| Byzantine tolerance | Streaming median+3σ pose filter | ✓ working |
| Task allocation | Energy-aware async CBBA | ✓ tested, frontier-driven |
| Localization | Mono VIO + Depth Anything V2 | wrapper ✓ (real DA-V2 inference TBD) |
| Frame agreement | Visual rendezvous + soft SE(3) merge | unit-tested |
| Collision avoidance | 3D ORCA + asymmetry deadlock breaker | ✓ working |
| Formation | trailing diamond / V / line / encircle | live-switchable |
| Wall safety | APF wall repulsion + watchdog re-engage | ✓ working |
| Comms | UDP multicast (sim) / ROS2 DDS / MAVLink mesh (real) | sim ✓, real TBD |
| Webui | Three.js 3D + MJPEG cam grid + controls | ✓ |
| QGC integration | UDP 14550 multi-vehicle | ✓ via QGC native links |

## One-command launch

```bash
~/PX4-Autopilot/otoswarm/scripts/start_all.sh   # bring up full stack
~/PX4-Autopilot/otoswarm/scripts/kill_all.sh    # tear down
```

Then open:
- gz GUI window (auto-launched)
- http://localhost:8088 (webui)
- QGC (auto-launched)

## Repo layout

```
otoswarm/
├── core/             Raft, Byzantine, CBBA, team, replay, control_state
├── motion/           ORCA3D, flocking, APF, formation, wall_repulse, patrol
├── sense/            VIO, frame_solver, visual_peer_range
├── perception/       mono_depth, sky/dynamic mask, frontier_publisher
├── px4/              OFFBOARD bridge + watchdog
├── comms/            transport, ET-gate, intel channel
├── sim/              SDF world + quad model
├── webui/            Flask server + Three.js + gz bridges
├── scripts/          start_all, kill_all, sitl, agents, bridges
├── tests/            25 pytest tests (all passing)
├── configs/          swarm.yaml + mavlink-router.conf
└── docs/             MASTER_PLAN, SIMULATION_RESULTS, ADRs
```

## Webui features (http://localhost:8088)

**3D scene:**
- 30×30 walled arena + 4 pillars (gz ground truth via SDF parser)
- 5 drones (Team A green, Team B orange, leader yellow halo)
- Trails per drone (slider 20–500)
- Cyan formation slot markers
- Red intel beams (Team A → Team B)
- Orange frontier task cubes (CBBA assignment)

**Live controls:**
- Formation dropdown (trailing_diamond/v/line/encircle) — live switch
- Patrol dropdown (circle/figure8/line/square/hover) — live switch
- Max speed slider (0.5–5 m/s)
- Trail length slider
- ⏸ Pause / ▶ Resume
- ↺ Clear manual goal
- ★ "Best dynamic" one-click (V + figure8)
- Click ground → send manual goal
- Follow-drone camera dropdown
- ⚠ Byzantine inject (spoof drone 1)
- ⏺ Record replay (JSONL)
- Toggle layers: slots, intel beams, trails, walls

**HUD metrics:**
- Team A/B counts
- Raft leader + term
- Formation type
- Intel known ✓/✗
- Mean slot err (m)
- Min pairwise dist (red if <1.2m collision risk)
- Comms msg/s

**Metrics panel:**
- Total msg/s
- ET-AC bandwidth savings %
- Active frontier tasks
- Watchdog re-engage count

**Cam grid (bottom):**
- 5 MJPEG streams from gz cameras
- Synthetic VIO overlay: ORB feature dots, depth confidence, HUD
- Border color by team

## Simulation results

**16,259 sims total across 9 sweeps.** Iterative auto-tuner converged to:

| Param | Value |
|---|---|
| formation | `encircle` |
| k_attract | 1.6 |
| alpha (smoothness) | 0.25 |
| min_separation | 2.5m |
| lookahead | 0.4s |
| alt_stagger | 1.2m/drone |

**6/8 scenarios PERFECT** (0 collisions, slot err 0.4-0.8m). See `docs/ALGORITHM_FINAL.md` + `docs/FINAL_TUNING.md`.

## Endpoints

| Path | Method | Returns |
|---|---|---|
| `/` | GET | webui index |
| `/swarm.json` | GET | all drone telemetry |
| `/control.json` | GET/POST | live config (formation, patrol, speed, pause...) |
| `/formation.json` | GET | slot positions |
| `/intel.json` | GET | Team B observed pose |
| `/walls.json` | GET | world geometry |
| `/raft.json` | GET | per-drone Raft state |
| `/metrics.json` | GET | comms rate + ET-AC savings |
| `/frontiers.json` | GET | active CBBA tasks |
| `/ground_truth.json` | GET | gz pose ground truth |
| `/byzantine_inject` | POST | spoof drone pose for filter test |
| `/replay/start` | POST | start/stop recording |
| `/replays.json` | GET | list recorded sessions |
| `/sim_results.json` | GET | sweep results |
| `/drone/<id>/cam.mjpg` | GET | MJPEG stream |
| `/drone/<id>/snapshot.jpg` | GET | one JPEG |

## ADRs (novel claims)

- `docs/ADR-001` — Pose-weighted ET-gated Raft
- `docs/ADR-002` — Streaming Byzantine pose filter
- `docs/ADR-003` — Cold-start visual frame agreement + soft SE(3) merge

## Testing

```bash
/opt/homebrew/bin/python3 -m pytest otoswarm/tests/ -v
```

25 tests pass: Byzantine inject, CBBA energy + preempt, ORCA deadlock, frame merge, patrol patterns, wall repulse, team isolation, control state, replay roundtrip.

## Multi-iteration sim sweep

```bash
/opt/homebrew/bin/python3 otoswarm/tests/run_multi_seed_sweep.py
```

100 sims (4 formations × 5 patrols × 5 seeds). Output:
- `docs/SIMULATION_RESULTS.md`
- `docs/simulation_summary.json`
- `docs/simulation_runs_raw.json`

## Known limits

- d1 PX4 instance hangs ~1 in 5 multi-instance launches (race in PX4 startup) — workaround: restart
- mavlink-router not in brew → QGC uses native multi-vehicle UDP (works but per-link config)
- Mono depth stub returns 5m uniform (real DA-V2 model load TBD)
- VIO stub uses IMU dead-reckon only (real OpenVINS swap TBD)
- Camera VIO overlay uses synthetic ORB dots (real feature track TBD)

## License

MIT.
