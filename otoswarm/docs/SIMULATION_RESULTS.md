# OtoSwarm Simulation Results

Multi-seed sweep across all (formation × patrol) combos.

- Combos: 20 (4 formations × 5 patrols)
- Seeds per combo: 5
- Total simulations: 100
- Sim duration: 30.0s each
- Sweep wall time: 8.0s

## Score formula (lower = better)

```
score = slot_err + 10*max(0, 1.5-min_pair) + 0.05*walls + 0.05*settle + 0.02*catch + 2*jerk
```

## Ranked combos (best → worst)

| Rank | Formation | Patrol | Score | Slot err (m) | Min pair (m) | Settle (s) | Catch (s) | Jerk |
|---|---|---|---|---|---|---|---|---|
| 1 | trailing_diamond | hover | 0.75 ± 0.16 | 0.49 | 2.17 | 4.2 | 1.4 | 0.010 |
| 2 | v | hover | 0.78 ± 0.32 | 0.49 | 2.10 | 3.2 | 1.3 | 0.010 |
| 3 | line | hover | 1.72 ± 1.01 | 0.66 | 1.57 | 5.1 | 7.1 | 0.020 |
| 4 | v | figure8 | 1.77 ± 0.49 | 0.75 | 1.87 | 5.2 | 12.9 | 0.177 |
| 5 | encircle | hover | 2.18 ± 2.53 | 0.69 | 2.22 | 3.4 | 1.6 | 0.015 |
| 6 | line | circle | 2.45 ± 0.67 | 0.80 | 1.73 | 7.2 | 24.4 | 0.255 |
| 7 | v | line | 2.52 ± 2.24 | 0.77 | 1.96 | 4.8 | 1.6 | 0.190 |
| 8 | line | figure8 | 2.57 ± 1.85 | 0.81 | 1.52 | 7.0 | 13.0 | 0.155 |
| 9 | trailing_diamond | figure8 | 2.57 ± 1.63 | 0.76 | 1.94 | 6.3 | 18.7 | 0.194 |
| 10 | v | circle | 2.61 ± 1.11 | 0.77 | 1.76 | 5.9 | 24.4 | 0.276 |
| 11 | line | line | 2.66 ± 1.53 | 0.76 | 1.48 | 6.7 | 2.2 | 0.174 |
| 12 | encircle | circle | 2.83 ± 0.86 | 0.76 | 1.60 | 6.1 | 3.5 | 0.259 |
| 13 | trailing_diamond | line | 2.99 ± 3.16 | 0.75 | 1.93 | 5.8 | 1.8 | 0.179 |
| 14 | encircle | square | 3.64 ± 0.70 | 2.54 | 1.74 | 4.8 | 3.9 | 0.217 |
| 15 | v | square | 3.69 ± 2.12 | 1.20 | 1.38 | 4.4 | 1.0 | 0.334 |
| 16 | encircle | line | 3.74 ± 3.08 | 0.77 | 1.52 | 3.9 | 7.2 | 0.211 |
| 17 | trailing_diamond | circle | 3.78 ± 2.95 | 0.77 | 1.83 | 6.9 | 30.0 | 0.302 |
| 18 | trailing_diamond | square | 4.20 ± 1.84 | 1.25 | 1.38 | 4.9 | 1.0 | 0.320 |
| 19 | encircle | figure8 | 4.27 ± 2.30 | 0.76 | 1.46 | 5.6 | 3.0 | 0.224 |
| 20 | line | square | 5.14 ± 3.68 | 1.36 | 1.23 | 5.2 | 0.7 | 0.313 |

## Best combo per patrol

| Patrol | Best formation | Score | Slot err | Min pair |
|---|---|---|---|---|
| circle | line | 2.45 | 0.80m | 1.73m |
| figure8 | v | 1.77 | 0.75m | 1.87m |
| line | v | 2.52 | 0.77m | 1.96m |
| square | encircle | 3.64 | 2.54m | 1.74m |
| hover | trailing_diamond | 0.75 | 0.49m | 2.17m |

## Recommended defaults

- **Formation:** `trailing_diamond`
- **Patrol:** `hover`
- Expected slot err: 0.49m
- Expected min pairwise: 2.17m
- Wall violations: 0

## Failures to avoid

Combos with avg `min_pair < 1.2m` (ORCA radius) — collision risk:

- (none — all combos respected ORCA radius)

_Generated: 2026-05-22 04:00:29_
