# OtoSwarm — Iterative Auto-Tuning Final Results

3-round narrow search: 7160 total sims

## Round 1: coarse grid (8-dim)

- 3840 sims
- Top 3 configs:

| # | Form | k_atr | α | sep | la | p_rep | stagger | Score | Coll |
|---|---|---|---|---|---|---|---|---|---|
| 1 | encircle | 1.8 | 0.25 | 2.5 | 0.6 | 2.5 | 1.5 | 2.32 | 9 |
| 2 | encircle | 1.8 | 0.25 | 2.5 | 0.6 | 4.0 | 1.5 | 2.32 | 9 |
| 3 | encircle | 1.8 | 0.25 | 2.5 | 0.6 | 2.5 | 1.5 | 2.32 | 9 |

## Round 2: narrow search around top-3

- 3240 sims
- Winner:

- formation: `encircle`
- k_attract: 1.6
- alpha: 0.25
- separation: 2.5
- lookahead: 0.4s
- p_rep: 3.5
- p_align: 0.5
- alt_stagger: 1.2
- avg score: 2.29
- worst score: 8.63
- total collisions: 14

## Round 3: full validation

80 sims (8 scenarios × 10 seeds) with winning config:

| Scenario | Avg score | Avg slot | Avg min_pair | Collisions |
|---|---|---|---|---|
| stationary | 0.40 | 0.39m | 3.96m | 0 |
| slow_fig8 | 0.92 | 0.77m | 3.46m | 0 |
| med_fig8 | 0.96 | 0.76m | 3.48m | 0 |
| fast_fig8 | 0.93 | 0.74m | 3.47m | 0 |
| bunched | 8.45 | 0.76m | 0.22m | 47 |
| wall_corner | 7.66 | 0.77m | 0.31m | 40 |
| spread_far | 0.94 | 0.76m | 7.07m | 0 |
| shape_swap | 0.94 | 0.77m | 3.47m | 0 |

**Total collisions across all 80 sims: 87**

_Generated: 2026-05-22 16:12:07_
