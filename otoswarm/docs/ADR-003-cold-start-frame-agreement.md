# ADR-003 — Cold-Start Visual Frame Agreement with Soft SE(3) Merge

## Status
Accepted (design); partial implementation (tested unit, not wired to flight).

## Context

Multi-robot SLAM (Kimera-Multi, COVINS) typically assumes known initial frames OR uses centralized merge. GPS-denied swarms with random spawn need:
1. Self-localize without prior frame
2. Discover peers + solve relative SE(3)
3. Optimize global pose graph
4. Apply transforms without abrupt position jumps

Kimera-Multi hard-merges on first co-frame link — produces visible "teleport" in trajectory. Bad for control + bad for visualization.

## Decision

**Three-step cold-start:**

1. **VIO-only** — each drone runs mono-VIO in its own local frame. No global.
2. **Visual rendezvous** — when 2 drones see each other (AprilTag on chassis OR ORB descriptor match), solve relative SE(3) via PnP or essential matrix.
3. **Anchor election** — lowest drone_id becomes frame anchor. BFS propagates SE(3) through link graph.

**Soft merge:**
- Each pending transform applied via SE(3) slerp over 2s (lerp pos linearly, slerp quaternion).
- Avoids visible position jumps.
- Weighted by link confidence (descriptor match count + IoU + landmark count).

**Loop closure gate:**
- Visual descriptor match ≥ 20 ORB inliers
- Geometric IoU ≥ 0.4 on co-visible YOLO landmarks
- At least 3 co-visible objects

## Consequences

**Positive:**
- Drones can start ANYWHERE — no prior calibration
- No abrupt position jumps when new co-frame link found
- Semantic + geometric gate kills hallucinated loop closures (Kimera-Multi failure mode)

**Negative:**
- Frame agreement requires ≥2 drones with line-of-sight
- Single-drone swarm has no global frame (degenerate but accepted)
- Soft merge introduces 2s lag for transforms to settle

**Implementation:** `otoswarm/sense/frame_solver.py` (unit-tested); wiring to live flight pending.
