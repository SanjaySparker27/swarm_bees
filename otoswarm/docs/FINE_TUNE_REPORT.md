# OtoSwarm — Fine-Tune Report

Sims: 1701 (7 scenarios × 3 formations × 3 k_attract × 3 alpha × 3 separations × 3 seeds)

Wall time: 98.1s

## Scenarios tested

- **S1_stationary** — {'omega': 0.0, 'wall_target': False, 'bunch_start': False, 'wall_start': False, 'big_offset': False}
- **S2_slow** — {'omega': 0.05, 'wall_target': False, 'bunch_start': False, 'wall_start': False, 'big_offset': False}
- **S3_fast** — {'omega': 0.3, 'wall_target': False, 'bunch_start': False, 'wall_start': False, 'big_offset': False}
- **S4_wall_tgt** — {'omega': 0.12, 'wall_target': True, 'bunch_start': False, 'wall_start': False, 'big_offset': False}
- **S5_bunched** — {'omega': 0.1, 'wall_target': False, 'bunch_start': True, 'wall_start': False, 'big_offset': False}
- **S6_wall_start** — {'omega': 0.05, 'wall_target': False, 'bunch_start': False, 'wall_start': True, 'big_offset': False}
- **S7_big_offset** — {'omega': 0.1, 'wall_target': False, 'bunch_start': False, 'wall_start': False, 'big_offset': True}

## Best per scenario (failure-mode tuning)

| Scenario | Formation | k_atr | α | sep | Score | Slot | MinPair | Settle | Escapes | Floor |
|---|---|---|---|---|---|---|---|---|---|---|
| S1_stationary | v | 2.5 | 0.35 | 1.5 | 0.53 | 0.45 | 1.94 | 1.4s | 0 | 0 |
| S2_slow | encircle | 2.5 | 0.35 | 2.5 | 1.08 | 0.75 | 3.80 | 1.5s | 0 | 0 |
| S3_fast | encircle | 1.8 | 0.35 | 1.5 | 1.14 | 0.74 | 3.06 | 1.7s | 0 | 0 |
| S4_wall_tgt | trailing_diamond | 1.2 | 0.35 | 2.5 | 1.37 | 0.65 | 3.45 | 3.8s | 0 | 0 |
| S5_bunched | encircle | 1.2 | 0.35 | 2.5 | 1.61 | 0.77 | 0.38 | 5.0s | 0 | 0 |
| S6_wall_start | v | 1.2 | 0.35 | 2.0 | 1.51 | 0.74 | 0.46 | 6.2s | 0 | 0 |
| S7_big_offset | encircle | 2.5 | 0.35 | 1.5 | 1.36 | 0.76 | 1.70 | 4.5s | 0 | 0 |

## Top 10 configs (avg score across all scenarios)

| Rank | Formation | k_attract | α | separation | Avg | Worst | Avg violations |
|---|---|---|---|---|---|---|---|
| 1 | encircle | 1.8 | 0.35 | 1.5 | 1.42 | 2.12 | 1.7% |
| 2 | encircle | 1.8 | 0.35 | 2.0 | 1.52 | 2.84 | 2.3% |
| 3 | encircle | 2.5 | 0.35 | 1.5 | 1.54 | 2.21 | 1.7% |
| 4 | v | 1.8 | 0.35 | 2.0 | 1.55 | 2.66 | 2.0% |
| 5 | v | 1.2 | 0.35 | 1.5 | 1.57 | 2.03 | 0.9% |
| 6 | encircle | 1.8 | 0.55 | 1.5 | 1.58 | 2.31 | 1.6% |
| 7 | v | 1.8 | 0.35 | 1.5 | 1.58 | 2.78 | 1.6% |
| 8 | encircle | 2.5 | 0.35 | 2.0 | 1.59 | 2.20 | 2.2% |
| 9 | trailing_diamond | 1.8 | 0.35 | 1.5 | 1.61 | 2.61 | 1.3% |
| 10 | encircle | 1.2 | 0.35 | 1.5 | 1.62 | 2.06 | 1.8% |

## Top 10 by worst-case (robust optimization)

Best worst-case performance — works in adversarial scenarios.

| Rank | Formation | k_attract | α | separation | Worst | Avg |
|---|---|---|---|---|---|---|
| 1 | v | 1.2 | 0.35 | 1.5 | 2.03 | 1.57 |
| 2 | encircle | 1.2 | 0.35 | 1.5 | 2.06 | 1.62 |
| 3 | encircle | 1.8 | 0.35 | 1.5 | 2.12 | 1.42 |
| 4 | encircle | 1.2 | 0.55 | 1.5 | 2.17 | 1.71 |
| 5 | v | 1.2 | 0.55 | 1.5 | 2.19 | 1.67 |
| 6 | encircle | 2.5 | 0.35 | 2.0 | 2.20 | 1.59 |
| 7 | encircle | 1.2 | 0.35 | 2.0 | 2.20 | 1.70 |
| 8 | encircle | 2.5 | 0.35 | 1.5 | 2.21 | 1.54 |
| 9 | encircle | 2.5 | 0.55 | 1.5 | 2.28 | 1.75 |
| 10 | encircle | 2.5 | 0.55 | 2.0 | 2.28 | 1.80 |

## Parameter sensitivity


### k_attract

| value | avg score |
|---|---|
| 1.2 | 1.83 |
| 1.8 | 1.78 |
| 2.5 | 1.96 |

### alpha

| value | avg score |
|---|---|
| 0.35 | 1.69 |
| 0.55 | 1.85 |
| 0.75 | 2.03 |

### separation

| value | avg score |
|---|---|
| 1.5 | 1.77 |
| 2.0 | 1.81 |
| 2.5 | 1.99 |

### formation

| formation | avg score |
|---|---|
| v | 1.91 |
| encircle | 1.76 |
| trailing_diamond | 1.91 |

## Recommended global defaults

- **Formation:** `encircle`
- **k_attract:** 1.8
- **alpha (smoothness):** 0.35
- **min_separation_m:** 1.5
- Avg score: 1.42, worst-case: 2.12
- Avg settle: 3.5s
- Avg violations: 1.7%

## Robust (worst-case minimized) defaults

- **Formation:** `v`
- **k_attract:** 1.2
- **alpha:** 0.35
- **min_separation_m:** 1.5
- Worst score: 2.03

_Generated: 2026-05-22 08:43:21_
