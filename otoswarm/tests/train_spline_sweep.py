"""Spline planner parameter sweep — find best (horizon, replan, lookahead) combo.

Pure numerical sim: 4 chasers + 1 target patrolling figure-8 inside ±10m arena.
Score: weighted sum of (1) mean target-capture distance,
                       (2) arena violation count,
                       (3) ground-touch count,
                       (4) min pairwise distance penalty.

Run: python3 -m otoswarm.tests.train_spline_sweep
"""
from __future__ import annotations
import itertools
import json
import time
import numpy as np
from otoswarm.motion.spline_planner import SplineFollower, clip_to_arena
from otoswarm.core.trajectory_predictor import TargetPredictor

ARENA = 10.0
Z_MIN = 2.0
Z_MAX = 8.0
DT = 0.1
SIM_T = 60.0
N_CHASERS = 4
SPAWNS = np.array([[-3, -3, 0], [-3, 3, 0], [3, -3, 0], [3, 3, 0]], dtype=float)


def target_patrol(t: float) -> np.ndarray:
    """Figure-8 target inside arena."""
    R = 5.0
    return np.array([R * np.sin(0.3 * t),
                      R * np.sin(0.6 * t),
                      5.0])


def slot_offsets() -> np.ndarray:
    """4 slots around target at 2m radius, 1.5m alt stagger."""
    angles = np.linspace(0, 2 * np.pi, N_CHASERS, endpoint=False)
    return np.array([[2.0 * np.cos(a), 2.0 * np.sin(a), 1.5 * i]
                     for i, a in enumerate(angles)])


def run_sim(horizon: float, replan: float, lookahead: float,
             slot_radius: float = 2.0) -> dict:
    t = 0.0
    chaser_pos = SPAWNS.copy()
    chaser_pos[:, 2] = 3.0  # spawn at 3m alt
    chaser_vel = np.zeros((N_CHASERS, 3))
    followers = [SplineFollower(replan_period=replan, horizon=horizon)
                 for _ in range(N_CHASERS)]
    predictor = TargetPredictor(lookahead_s=lookahead)

    violations = 0
    ground_touches = 0
    capture_distances = []
    min_pair_history = []
    accel_total = 0.0
    last_vel = np.zeros((N_CHASERS, 3))
    slot_off = slot_offsets()

    while t < SIM_T:
        # Update target predictor
        tgt_now = target_patrol(t)
        predictor.update(tgt_now, t)
        tgt_future, _ = predictor.predict_pose(t)

        # Per chaser: replan + step
        for i in range(N_CHASERS):
            goal = tgt_future + slot_off[i]
            goal = clip_to_arena(goal)
            if followers[i].needs_replan(t):
                followers[i].replan(t, chaser_pos[i], chaser_vel[i],
                                     goal, np.zeros(3))
            pos_sp, vel_sp = followers[i].setpoint(t)
            # Crude PX4 simulation: 1st-order tracking, 0.3s lag
            tracking = 0.35
            chaser_pos[i] = (1 - tracking) * chaser_pos[i] + tracking * pos_sp
            new_vel = (chaser_pos[i] - (chaser_pos[i] - vel_sp * DT)) / DT
            accel_total += np.linalg.norm(new_vel - last_vel[i]) / DT
            last_vel[i] = new_vel
            chaser_vel[i] = new_vel

            # Arena violation
            if abs(chaser_pos[i][0]) > ARENA or abs(chaser_pos[i][1]) > ARENA:
                violations += 1
            if chaser_pos[i][2] < 0.5:
                ground_touches += 1
            # Capture distance to target slot
            capture_distances.append(np.linalg.norm(chaser_pos[i] - (tgt_now + slot_off[i])))

        # Pairwise min
        pairs = []
        for i in range(N_CHASERS):
            for j in range(i + 1, N_CHASERS):
                pairs.append(np.linalg.norm(chaser_pos[i] - chaser_pos[j]))
        if pairs:
            min_pair_history.append(min(pairs))
        t += DT

    mean_cap = float(np.mean(capture_distances))
    min_pair = float(np.min(min_pair_history)) if min_pair_history else 0
    # Score: lower is better. Heavy penalty for violations/ground.
    score = (mean_cap
              + 100.0 * violations
              + 50.0 * ground_touches
              + max(0, 1.5 - min_pair) * 30.0
              + 0.01 * accel_total / N_CHASERS)
    return dict(horizon=horizon, replan=replan, lookahead=lookahead,
                 mean_capture=mean_cap, violations=violations,
                 ground_touches=ground_touches, min_pair=min_pair,
                 accel_sum=accel_total, score=score)


def main():
    horizons = [2.0, 3.0, 4.0, 6.0, 8.0]
    replans = [0.3, 0.5, 1.0, 1.5, 2.0]
    lookaheads = [0.5, 1.0, 1.5, 2.5, 4.0]
    combos = list(itertools.product(horizons, replans, lookaheads))
    print(f"running {len(combos)} sim configs ({SIM_T}s each, dt={DT})...")
    results = []
    t0 = time.time()
    for n, (h, r, l) in enumerate(combos):
        res = run_sim(h, r, l)
        results.append(res)
        if (n + 1) % 25 == 0:
            print(f"  [{n+1}/{len(combos)}]  best so far: "
                  f"score={min(r['score'] for r in results):.2f}")
    elapsed = time.time() - t0
    results.sort(key=lambda x: x['score'])
    print(f"\ndone in {elapsed:.1f}s. top 8 configs:")
    print(f"{'horizon':>7} {'replan':>7} {'look':>5} "
          f"{'capture':>8} {'viol':>5} {'gnd':>4} {'minpair':>7} {'score':>8}")
    for r in results[:8]:
        print(f"{r['horizon']:>7.1f} {r['replan']:>7.2f} {r['lookahead']:>5.1f} "
              f"{r['mean_capture']:>8.2f} {r['violations']:>5} "
              f"{r['ground_touches']:>4} {r['min_pair']:>7.2f} {r['score']:>8.2f}")
    winner = results[0]
    out = {"winner": winner, "all": results[:50]}
    with open("/tmp/otoswarm_spline_sweep.json", "w") as f:
        json.dump(out, f, indent=2)
    print(f"\nwinner: horizon={winner['horizon']} replan={winner['replan']} "
          f"lookahead={winner['lookahead']}  score={winner['score']:.2f}")
    print("saved /tmp/otoswarm_spline_sweep.json")


if __name__ == "__main__":
    main()
