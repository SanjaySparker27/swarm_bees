"""Multi-seed pattern sweep.

Runs every (formation × patrol) combo across N seeds. Aggregates metrics,
saves results to docs/SIMULATION_RESULTS.md + raw JSON.

Metrics per run:
  - mean_slot_err           steady-state slot tracking error
  - min_pairwise_dist       closest two-chaser distance (collision risk)
  - wall_violations         tick count outside arena
  - settle_time_s           when mean_slot_err first held <1.5m for 3s
  - time_to_catch_s         when any chaser within 2m of target
  - max_speed               peak drone speed
  - jerk_index              avg vel-delta magnitude (smoothness proxy)
"""
from __future__ import annotations
import itertools
import json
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
SEEDS = [0, 1, 2, 3, 4]
SIM_DURATION = 30.0
DT = 0.05
ARENA = 14.0


def simulate(formation: str, patrol: str, cfg: dict, seed: int = 0) -> dict:
    rng = np.random.default_rng(seed)
    # Randomize Team A spawn corners (per seed)
    corners = [(-3, -3), (-3, 3), (3, -3), (3, 3)]
    rng.shuffle(corners)
    team_a = {i: np.array([corners[i][0] + rng.normal(0, 0.3),
                            corners[i][1] + rng.normal(0, 0.3),
                            5.0]) for i in range(4)}
    team_a_vel = {k: np.zeros(3) for k in team_a}
    prev_vel = {k: np.zeros(3) for k in team_a}

    patrol_fn = get_patrol(patrol)
    apf = APFGoal(k_attract=2.0, goal_region_m=0.8)
    flock = AdaptiveFlocker(k_sep=0.8, k_align=0.2, k_coh=0.0, tau_s=0.5)

    slot_errs, min_pairs, max_speeds, jerk_vals = [], [], [], []
    wall_violations = 0
    settle_t = None
    settle_start = None
    catch_t = None
    members = sorted(team_a.keys())

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        target_pos, target_yaw = patrol_fn(t)

        new_positions = {}
        for idx, mid in enumerate(members):
            pos, vel = team_a[mid], team_a_vel[mid]
            goal = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(members))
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
            # Vel low-pass (matches runtime)
            safe = 0.6 * vel + 0.4 * safe
            new_positions[mid] = pos + safe * DT
            jerk_vals.append(float(np.linalg.norm(safe - prev_vel[mid])))
            prev_vel[mid] = safe.copy()
            team_a_vel[mid] = safe
            max_speeds.append(float(np.linalg.norm(safe)))
        team_a.update(new_positions)

        # Metrics this step
        err_now = []
        for idx, mid in enumerate(members):
            slot = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(members))
            err_now.append(np.linalg.norm(team_a[mid] - slot))
        mean_err = float(np.mean(err_now))
        slot_errs.append(mean_err)

        pair_dists = [float(np.linalg.norm(team_a[a] - team_a[b]))
                       for a, b in itertools.combinations(members, 2)]
        min_pairs.append(min(pair_dists))

        for mid in members:
            p = team_a[mid]
            if abs(p[0]) > ARENA or abs(p[1]) > ARENA or p[2] < 0.5:
                wall_violations += 1

        # Time-to-catch (any chaser within 2m of target)
        if catch_t is None:
            for mid in members:
                if np.linalg.norm(team_a[mid] - target_pos) < 2.0:
                    catch_t = t
                    break

        if mean_err < 1.5:
            if settle_start is None:
                settle_start = t
            elif t - settle_start > 3.0 and settle_t is None:
                settle_t = settle_start
        else:
            settle_start = None

    return {
        "seed": seed,
        "formation": formation,
        "patrol": patrol,
        "mean_slot_err": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pairwise_dist": float(np.min(min_pairs)),
        "wall_violations": int(wall_violations),
        "settle_time_s": settle_t if settle_t is not None else SIM_DURATION,
        "time_to_catch_s": catch_t if catch_t is not None else SIM_DURATION,
        "max_speed_mps": float(np.max(max_speeds)),
        "jerk_index": float(np.mean(jerk_vals)),
    }


def score(m: dict) -> float:
    slot = m["mean_slot_err"]
    collision = max(0, 1.5 - m["min_pairwise_dist"]) * 10.0
    wall = m["wall_violations"] * 0.05
    settle = m["settle_time_s"] * 0.05
    catch = m["time_to_catch_s"] * 0.02
    jerk = m["jerk_index"] * 2.0
    return slot + collision + wall + settle + catch + jerk


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo / "configs/swarm.yaml").read_text())
    docs = repo / "docs"
    docs.mkdir(exist_ok=True)

    all_runs = []
    combos = list(itertools.product(FORMATIONS, PATROLS))
    print(f"running {len(combos)} combos × {len(SEEDS)} seeds = {len(combos)*len(SEEDS)} sims")
    start = time.time()
    for combo_i, (formation, patrol) in enumerate(combos):
        for seed in SEEDS:
            m = simulate(formation, patrol, cfg, seed)
            m["score"] = score(m)
            all_runs.append(m)
        # Per-combo summary
        sub = [r for r in all_runs if r["formation"] == formation and r["patrol"] == patrol]
        mean_score = np.mean([r["score"] for r in sub])
        print(f"  [{combo_i+1:>2}/{len(combos)}] {formation:<18} + {patrol:<8}  "
              f"avg_score={mean_score:.2f}  "
              f"slot={np.mean([r['mean_slot_err'] for r in sub]):.2f}m  "
              f"min_pair={np.mean([r['min_pairwise_dist'] for r in sub]):.2f}m")
    dur = time.time() - start
    print(f"\n  total sims: {len(all_runs)}  duration: {dur:.1f}s")

    # Aggregate by combo
    combo_summary = []
    for formation, patrol in combos:
        sub = [r for r in all_runs if r["formation"] == formation and r["patrol"] == patrol]
        combo_summary.append({
            "formation": formation,
            "patrol": patrol,
            "n_seeds": len(sub),
            "avg_score": float(np.mean([r["score"] for r in sub])),
            "std_score": float(np.std([r["score"] for r in sub])),
            "avg_slot_err": float(np.mean([r["mean_slot_err"] for r in sub])),
            "avg_min_pair": float(np.mean([r["min_pairwise_dist"] for r in sub])),
            "avg_settle_s": float(np.mean([r["settle_time_s"] for r in sub])),
            "avg_catch_s": float(np.mean([r["time_to_catch_s"] for r in sub])),
            "avg_jerk": float(np.mean([r["jerk_index"] for r in sub])),
            "max_walls": int(np.max([r["wall_violations"] for r in sub])),
        })
    combo_summary.sort(key=lambda x: x["avg_score"])

    # Save raw JSON
    raw_path = docs / "simulation_runs_raw.json"
    raw_path.write_text(json.dumps(all_runs, indent=2))

    summary_path = docs / "simulation_summary.json"
    summary_path.write_text(json.dumps(combo_summary, indent=2))

    # Save markdown
    md_path = docs / "SIMULATION_RESULTS.md"
    with md_path.open("w") as f:
        f.write("# OtoSwarm Simulation Results\n\n")
        f.write(f"Multi-seed sweep across all (formation × patrol) combos.\n\n")
        f.write(f"- Combos: {len(combos)} ({len(FORMATIONS)} formations × {len(PATROLS)} patrols)\n")
        f.write(f"- Seeds per combo: {len(SEEDS)}\n")
        f.write(f"- Total simulations: {len(all_runs)}\n")
        f.write(f"- Sim duration: {SIM_DURATION}s each\n")
        f.write(f"- Sweep wall time: {dur:.1f}s\n\n")
        f.write("## Score formula (lower = better)\n\n")
        f.write("```\n")
        f.write("score = slot_err + 10*max(0, 1.5-min_pair) + 0.05*walls + 0.05*settle + 0.02*catch + 2*jerk\n")
        f.write("```\n\n")
        f.write("## Ranked combos (best → worst)\n\n")
        f.write("| Rank | Formation | Patrol | Score | Slot err (m) | Min pair (m) | Settle (s) | Catch (s) | Jerk |\n")
        f.write("|---|---|---|---|---|---|---|---|---|\n")
        for i, c in enumerate(combo_summary):
            f.write(f"| {i+1} | {c['formation']} | {c['patrol']} | "
                    f"{c['avg_score']:.2f} ± {c['std_score']:.2f} | "
                    f"{c['avg_slot_err']:.2f} | {c['avg_min_pair']:.2f} | "
                    f"{c['avg_settle_s']:.1f} | {c['avg_catch_s']:.1f} | "
                    f"{c['avg_jerk']:.3f} |\n")
        f.write("\n## Best combo per patrol\n\n")
        best_per_patrol = {}
        for c in combo_summary:
            p = c["patrol"]
            if p not in best_per_patrol or c["avg_score"] < best_per_patrol[p]["avg_score"]:
                best_per_patrol[p] = c
        f.write("| Patrol | Best formation | Score | Slot err | Min pair |\n")
        f.write("|---|---|---|---|---|\n")
        for p in PATROLS:
            c = best_per_patrol.get(p)
            if c:
                f.write(f"| {p} | {c['formation']} | {c['avg_score']:.2f} | {c['avg_slot_err']:.2f}m | {c['avg_min_pair']:.2f}m |\n")
        f.write("\n## Recommended defaults\n\n")
        best = combo_summary[0]
        f.write(f"- **Formation:** `{best['formation']}`\n")
        f.write(f"- **Patrol:** `{best['patrol']}`\n")
        f.write(f"- Expected slot err: {best['avg_slot_err']:.2f}m\n")
        f.write(f"- Expected min pairwise: {best['avg_min_pair']:.2f}m\n")
        f.write(f"- Wall violations: {best['max_walls']}\n\n")
        f.write("## Failures to avoid\n\n")
        f.write("Combos with avg `min_pair < 1.2m` (ORCA radius) — collision risk:\n\n")
        risky = [c for c in combo_summary if c["avg_min_pair"] < 1.2]
        if risky:
            for c in risky:
                f.write(f"- ⚠ `{c['formation']} + {c['patrol']}` — min_pair {c['avg_min_pair']:.2f}m\n")
        else:
            f.write("- (none — all combos respected ORCA radius)\n")
        f.write(f"\n_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    print(f"\n=== saved ===")
    print(f"  {md_path}")
    print(f"  {summary_path}")
    print(f"  {raw_path}")
    print(f"\n=== top 5 ===")
    for c in combo_summary[:5]:
        print(f"  {c['formation']:<18} + {c['patrol']:<8}  score={c['avg_score']:.2f}  "
              f"slot={c['avg_slot_err']:.2f}m  min_pair={c['avg_min_pair']:.2f}m  jerk={c['avg_jerk']:.3f}")


if __name__ == "__main__":
    main()
