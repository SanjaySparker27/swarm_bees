# ADR-002 — Streaming Byzantine Pose Filter

## Status
Accepted.

## Context

Classical Byzantine fault tolerance (PBFT, Paxos variants) operates on discrete votes. SwarmRaft inherits this — Byzantine consensus runs at election time only.

But drone pose is a continuous stream at 25Hz. A spoofed GPS or compromised drone reports false positions every tick. Discrete vote BFT can't filter that.

## Decision

**Streaming median + N-sigma rejection** on per-drone pose stream:

```
sigma_est = max(1.4826 * MAD(swarm_poses), σ_floor)
z = |pose - median| / sigma_est
accept = all(z < N)
```

- Window: rolling 7 most-recent poses per peer
- σ floor: 0.1m to prevent over-tight gate in calm swarms
- Reject threshold: 3σ default
- Min peers for filter: 3 (need ≥3 honest peers for median to be robust)

## Consequences

**Positive:**
- Rejects spoofed pose within 1-2 ticks (<100ms)
- No protocol overhead — runs locally on each drone
- Tunable per-mission via config

**Negative:**
- 2 honest drones + 1 spoof can't be filtered (min_peers gate)
- Slow-drift attacks (within σ band) pass through
- σ_floor tuning trade-off: too low → false reject in calm; too high → miss small offsets

**Implementation:** `otoswarm/core/byzantine_stream.py`
