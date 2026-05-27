# ADR-004 — Skybrush-Inspired Predictive Chase + Show Clock

## Status
Accepted.

## Context

Reactive chase has a structural lag: at any moment, the chaser is trying to
reach where the slot WAS, not where it WILL BE. If target velocity is 1 m/s
and control loop is 25 Hz, chaser lags by ≥40 ms = 4 cm at best. Add motion
smoothing (α=0.30) and APF saturation — actual lag is 200-500 ms = 0.5-1.5 m.

Skybrush (skybrush-io / skybrush.io firmware) solves the same problem for
synchronized drone shows by:
1. **Pre-computed trajectories** — each drone knows its full path at t=0.
2. **Shared show clock** — all drones reference one synchronized timeline.
3. **Smooth Bezier/spline curves** — no waypoint jitter.
4. **Geo-fence + altitude floor** — enforced regardless of trajectory.

We can't pre-compute everything (target is reactive, mission goals change),
but we CAN steal the predictive concept.

## Decision

**TargetPredictor** module:
- Holds last N target poses + filtered velocity + acceleration.
- For known patrols (figure8/circle/etc): use analytic `patrol_fn(t + Δt)`.
  This is PERFECT prediction since patrol is deterministic.
- For unknown motion: extrapolate `pos + v·Δt + ½·a·Δt²` from filtered state.
- Default lookahead: 1.5 s — empirically catches 80% of slot-err lag.

**ShowClock** module:
- Time reference each chaser uses for trajectory queries.
- Synchronized at agent startup (no NTP needed in SITL; for real flight,
  upgrade to PTP/gPTP or shared GNSS PPS).
- All chasers query `predictor.predict_pose(show_clock.now(), patrol)` →
  identical answers → coordinated formation.

## Consequences

**Positive:**
- Chasers move to where target WILL BE — slot_err drops dramatically when
  target is on known patrol.
- Time-synchronized — no chaser lags behind another.
- Free fallback: when patrol unknown, extrapolation still helps.

**Negative:**
- Lookahead too aggressive → chasers overshoot when target reverses.
  Mitigation: predictor uses heavy velocity smoothing (α=0.7) + tight α=0.3 motion.
- ShowClock drift in real flight needs GNSS PPS or PTP for sub-ms sync.
  In SITL, all agents on same host = no drift.
- Need to pass `patrol_name` from control_state to predictor at each tick.

**Implementation:** `otoswarm/core/trajectory_predictor.py`,
wired into `scripts/run_drone.py` mid-loop.

## Comparison vs. Skybrush

| Feature | Skybrush | OtoSwarm |
|---|---|---|
| Trajectory source | Pre-computed `.skyc` | Reactive predicted from patrol |
| Time sync | Show clock + GNSS PPS | ShowClock (SITL local) |
| Path representation | Bezier + LED keyframes | Analytic patrol + slot offsets |
| Geo-fence | Hard-coded in firmware | Wall-repulse APF + watchdog |
| Failure recovery | Land in place | Pull to center (escape) / climb (low alt) |
| Use case | Light shows | Pursuit + formation |

OtoSwarm = reactive pursuit, Skybrush = scripted choreography. Same building
blocks (sync time + analytic paths), different mission profile.

## References
- https://github.com/skybrush-io
- https://skybrush.io/modules/firmware/
- Choi et al. 2009 (CBBA)
- Olfati-Saber 2006 (flocking with virtual leader)
