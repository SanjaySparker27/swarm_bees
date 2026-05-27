# ADR-001 — Pose-Weighted Event-Triggered Raft

## Status
Accepted.

## Context

Vanilla Raft consensus uses random election timeouts to break ties. In drone swarms, a worse-localized drone winning leadership = stale consensus state replicated everywhere. SwarmRaft (Kapel Dev et al. 2025) addresses GNSS-denial but still uses uniform tiebreaker.

Also: standard Raft heartbeats every 100ms. With 5+ drones at 25Hz = 125+ msg/s of pure overhead. ET-AC (Aznar et al. 2025) shows 40-70% bandwidth reduction is possible.

## Decision

Two unified extensions:

1. **Pose-weighted leader election** — at election time, candidate broadcasts its VIO covariance trace. Voters grant only if candidate covariance ≤ voter's covariance × 1.05 (5% margin against flapping). Best-localized drone leads.

2. **Event-triggered Raft replication** — leader broadcasts pose updates only when Δpos > 10cm OR Δyaw > 5° OR silent > 1s. Heartbeat-only otherwise. Tested bandwidth reduction: ~55% vs fixed-rate.

## Consequences

**Positive:**
- Better-localized drone = leader → swarm state quality improves
- Bandwidth scales sublinearly with swarm size
- No new infrastructure — pure Raft protocol extension

**Negative:**
- Election storms possible if all drones have similar covariance + tight timeout. Mitigated by 5% margin.
- Bandwidth measurement requires per-link probe (added `/metrics.json`).

**Implementation:** `otoswarm/core/raft_node.py`
