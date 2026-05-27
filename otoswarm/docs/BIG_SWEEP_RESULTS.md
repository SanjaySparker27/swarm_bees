# OtoSwarm — Big Sweep Results

Multi-dimensional sweep: 1296 sims in 165.8s

- Formations: ['trailing_diamond', 'v', 'line', 'encircle']
- Patrols: ['circle', 'figure8', 'line', 'square']
- Swarm sizes: [4, 6, 8]
- Target ω (rad/s): [0.05, 0.1, 0.2]
- k_attract: [1.2, 2.0, 3.0]
- Seeds: 3

## Score = slot_err + 8*max(0,1.2-min_pair) + 0.03*walls + 0.04*catch + 1.5*jerk

Lower = better.

## Top 10 absolute best runs

| # | Formation | Patrol | N | ω | k_atr | Score | Slot | MinPair | Catch | Jerk |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | v | line | 4 | 0.05 | 1.2 | 0.95 | 0.74 | 2.03 | 0.0 | 0.142 |
| 2 | v | line | 4 | 0.05 | 1.2 | 0.96 | 0.75 | 1.80 | 0.0 | 0.141 |
| 3 | trailing_diamond | line | 4 | 0.05 | 1.2 | 0.96 | 0.77 | 2.10 | 0.0 | 0.126 |
| 4 | v | line | 4 | 0.05 | 1.2 | 0.96 | 0.75 | 1.57 | 0.0 | 0.140 |
| 5 | line | line | 4 | 0.05 | 2.0 | 0.98 | 0.75 | 1.92 | 0.0 | 0.151 |
| 6 | line | line | 4 | 0.05 | 2.0 | 0.98 | 0.75 | 1.87 | 0.0 | 0.153 |
| 7 | line | line | 4 | 0.05 | 2.0 | 0.98 | 0.75 | 1.87 | 0.0 | 0.152 |
| 8 | trailing_diamond | line | 4 | 0.05 | 2.0 | 0.99 | 0.74 | 1.62 | 0.0 | 0.172 |
| 9 | trailing_diamond | line | 4 | 0.05 | 2.0 | 0.99 | 0.74 | 1.91 | 0.0 | 0.173 |
| 10 | trailing_diamond | line | 4 | 0.05 | 2.0 | 1.00 | 0.74 | 1.38 | 0.0 | 0.173 |

## Per (formation × patrol) — averaged across all sizes/speeds/gains

| Rank | Formation | Patrol | Avg score | Avg slot | Avg minPair | Avg catch | N runs |
|---|---|---|---|---|---|---|---|
| 1 | encircle | figure8 | 1.42 | 0.80 | 2.28 | 0.9 | 81 |
| 2 | encircle | square | 3.24 | 2.60 | 2.27 | 1.5 | 81 |
| 3 | line | figure8 | 3.74 | 1.03 | 1.13 | 3.1 | 81 |
| 4 | encircle | circle | 4.15 | 2.77 | 1.54 | 7.1 | 81 |
| 5 | trailing_diamond | figure8 | 4.17 | 0.94 | 1.24 | 9.9 | 81 |
| 6 | v | figure8 | 4.42 | 0.89 | 1.04 | 3.0 | 81 |
| 7 | v | square | 5.05 | 2.85 | 1.14 | 0.8 | 81 |
| 8 | trailing_diamond | square | 5.06 | 2.90 | 1.22 | 0.8 | 81 |
| 9 | line | square | 5.95 | 2.94 | 0.95 | 0.8 | 81 |
| 10 | encircle | line | 6.05 | 2.78 | 1.20 | 0.0 | 81 |

## Best per swarm size

| Size | Best combo | Score | Slot | MinPair |
|---|---|---|---|---|
| 4 chasers | v+line | 0.95 | 0.74 | 2.03 |
| 6 chasers | encircle+line | 1.04 | 0.78 | 2.22 |
| 8 chasers | encircle+line | 1.04 | 0.78 | 1.38 |

## Best per target speed

| ω (rad/s) | Best combo | Score | Catch | Slot |
|---|---|---|---|---|
| 0.05 | v+line | 0.95 | 0.0s | 0.74m |
| 0.1 | encircle+figure8 | 1.14 | 1.2s | 0.77m |
| 0.2 | encircle+figure8 | 1.03 | 1.2s | 0.86m |

## k_attract sensitivity

Does APF gain matter? (averaged over all combos)

| k_attract | Avg score | Avg slot err | Avg jerk |
|---|---|---|---|
| 1.2 | 4.57 | 3.24m | 0.086 |
| 2.0 | 5.19 | 2.15m | 0.219 |
| 3.0 | 6.40 | 1.66m | 0.346 |

**Best k_attract: 1.2**

## Recommended defaults

- Formation: `v`
- Patrol: `line`
- Swarm size: 4 chasers
- Target ω: 0.05 rad/s
- k_attract: 1.2
- Expected: slot_err 0.74m, min_pair 2.03m, catch 0.0s

_Generated: 2026-05-22 04:17:37_
