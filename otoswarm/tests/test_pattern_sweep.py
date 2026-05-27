"""Sweep all (formation × patrol) combos in pure-Python virtual sim.

Measures per combo:
  - mean_slot_err     average drone distance from its formation slot
  - min_pairwise_dist closest any two Team A drones get (collision risk)
  - wall_violations   #ticks any drone outside walls
  - settle_time_s     when mean_slot_err first stayed < 1.5m for 3s

Picks combo with best composite score: small slot_err + large min_pairwise.
"""
from __future__ import annotations
import itertools
import time
from pathlib import Path
import numpy as np
import yaml

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from otoswarm.motion.orca3d import orca_3d
from otoswarm.motion.flocking import AdaptiveFlocker
from otoswarm.motion.apf import APFGoal
from otoswarm.motion.formation import slot_position
from otoswarm.motion.wall_repulse import wall_repulse_vel
from otoswarm.motion.patrol import get_patrol


FORMATIONS = ["trailing_diamond", "v", "line", "encircle"]
PATROLS = ["circle", "figure8", "line", "square", "hover"]
SIM_DURATION = 30.0   # s
DT = 0.05             # 20 Hz
ARENA = 14.0


def simulate(formation: str, patrol: str, cfg: dict, seed: int = 0) -> dict:
    """Single combo sim. Returns metrics dict."""
    rng = np.random.default_rng(seed)
    # Team A spawn: 4 drones at corners
    team_a = {0: np.array([-3.0, -3.0, 5.0]),
              1: np.array([-3.0,  3.0, 5.0]),
              2: np.array([ 3.0, -3.0, 5.0]),
              3: np.array([ 3.0,  3.0, 5.0])}
    team_a_vel = {k: np.zeros(3) for k in team_a}

    patrol_fn = get_patrol(patrol)
    apf = APFGoal(k_attract=2.5, goal_region_m=0.6)
    flock = AdaptiveFlocker(k_sep=1.5, k_align=0.3, k_coh=0.0, tau_s=0.5)

    slot_errs = []
    min_pairs = []
    wall_violations = 0
    settle_t: float | None = None
    settle_run_start: float | None = None

    members = sorted(team_a.keys())
    n_members = len(members)

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        # Team B target patrol
        target_pos, target_yaw = patrol_fn(t)
        # Each chaser
        new_positions = {}
        for idx, mid in enumerate(members):
            pos = team_a[mid]
            vel = team_a_vel[mid]
            goal = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=n_members)
            attract = apf.force(pos, goal)
            neighbors = [{"id": k, "pos": team_a[k], "vel": team_a_vel[k],
                          "sigma_pos": 0.1, "last_ts": time.time()}
                         for k in members if k != mid]
            flock_acc = flock.cmd(pos, vel, neighbors)
            wall = wall_repulse_vel(pos, x_max=ARENA, y_max=ARENA,
                                     buffer_m=3.0, k_push=3.0)
            pref = attract + flock_acc + wall
            safe = orca_3d(pos, vel, neighbors, pref,
                           tau=2.0, radius=0.6, max_speed=2.5,
                           asymmetry_deg=5.0, my_id=mid)
            new_positions[mid] = pos + safe * DT
            team_a_vel[mid] = safe
        team_a.update(new_positions)

        # Metrics this step
        err_now = []
        for idx, mid in enumerate(members):
            slot = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=n_members)
            err_now.append(np.linalg.norm(team_a[mid] - slot))
        mean_err = float(np.mean(err_now))
        slot_errs.append(mean_err)
        # Pairwise
        pair_dists = []
        for a, b in itertools.combinations(members, 2):
            pair_dists.append(float(np.linalg.norm(team_a[a] - team_a[b])))
        min_pairs.append(min(pair_dists))
        # Wall
        for mid in members:
            p = team_a[mid]
            if abs(p[0]) > ARENA or abs(p[1]) > ARENA or p[2] < 0.5:
                wall_violations += 1

        # Settle detect
        if mean_err < 1.5:
            if settle_run_start is None:
                settle_run_start = t
            elif t - settle_run_start > 3.0 and settle_t is None:
                settle_t = settle_run_start
        else:
            settle_run_start = None

    return {
        "formation": formation,
        "patrol": patrol,
        "mean_slot_err_steady": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pairwise_dist": float(np.min(min_pairs)),
        "wall_violations": int(wall_violations),
        "settle_time_s": settle_t if settle_t is not None else SIM_DURATION,
    }


def score(m: dict) -> float:
    """Composite: lower is better.
    Penalize slot err, collisions, wall hits, slow settle.
    """
    slot = m["mean_slot_err_steady"]
    collision_pen = max(0, 1.5 - m["min_pairwise_dist"]) * 10.0
    wall_pen = m["wall_violations"] * 0.05
    settle = m["settle_time_s"]
    return slot + collision_pen + wall_pen + settle * 0.05


def main():
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "configs/swarm.yaml").read_text())
    rows = []
    for formation, patrol in itertools.product(FORMATIONS, PATROLS):
        print(f"  sim: formation={formation:<18} patrol={patrol:<8} ...", end="", flush=True)
        m = simulate(formation, patrol, cfg)
        m["score"] = score(m)
        rows.append(m)
        print(f"  slot_err={m['mean_slot_err_steady']:.2f}m  min_pair={m['min_pairwise_dist']:.2f}m  walls={m['wall_violations']}  settle={m['settle_time_s']:.1f}s  score={m['score']:.2f}")
    rows.sort(key=lambda r: r["score"])
    print("\n=== TOP 5 BEST COMBOS ===")
    for r in rows[:5]:
        print(f"  {r['formation']:<18} + {r['patrol']:<8}  score={r['score']:.2f}  "
              f"err={r['mean_slot_err_steady']:.2f}m  min_pair={r['min_pairwise_dist']:.2f}m  walls={r['wall_violations']}")
    print("\n=== WORST 3 ===")
    for r in rows[-3:]:
        print(f"  {r['formation']:<18} + {r['patrol']:<8}  score={r['score']:.2f}  "
              f"err={r['mean_slot_err_steady']:.2f}m  min_pair={r['min_pairwise_dist']:.2f}m  walls={r['wall_violations']}")
    print(f"\nRecommended: formation={rows[0]['formation']}  patrol={rows[0]['patrol']}")


if __name__ == "__main__":
    main()
