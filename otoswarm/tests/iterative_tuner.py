"""Iterative auto-tuner — narrow search to find globally best config.

Runs 3 rounds:
  Round 1: Coarse 5-dim grid (~600 sims)
  Round 2: Narrow search around top-3 winners (~300 sims)
  Round 3: Validate top config over 10 seeds × 8 scenarios (~80 sims)

Outputs FINAL_TUNING.md with convergence history + recommendation.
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
from otoswarm.motion.vasarhelyi_full import vasarhelyi_acc
from otoswarm.motion.apf import APFGoal
from otoswarm.motion.formation import slot_position
from otoswarm.motion.wall_repulse import wall_repulse_vel
from otoswarm.motion.slot_assign import assign_slots
from otoswarm.core.trajectory_predictor import TargetPredictor


SIM_DURATION = 18.0
DT = 0.05
ARENA = 13.0


SCENARIOS = {
    "stationary":   {"omega": 0.0, "init": "corners"},
    "slow_fig8":    {"omega": 0.08, "init": "corners"},
    "med_fig8":     {"omega": 0.12, "init": "corners"},
    "fast_fig8":    {"omega": 0.25, "init": "corners"},
    "bunched":      {"omega": 0.10, "init": "bunched"},
    "wall_corner":  {"omega": 0.05, "init": "wall"},
    "spread_far":   {"omega": 0.10, "init": "far"},
    "shape_swap":   {"omega": 0.10, "init": "corners", "shape_swap": True},
}


def target_pose(t, omega):
    if omega == 0.0:
        return np.array([0.0, 0.0, 5.0]), 0.0
    a = 7
    s, c = np.sin(omega*t), np.cos(omega*t)
    denom = 1 + s*s
    return np.array([a*c/denom, a*s*c/denom, 5.0]), 0.0


def init_team(scn, seed):
    rng = np.random.default_rng(seed)
    n = 4
    if scn["init"] == "bunched":
        return {i: np.array([0.5+rng.normal(0,0.15), 0.5+rng.normal(0,0.15), 5.0]) for i in range(n)}
    if scn["init"] == "wall":
        return {i: np.array([11.5+rng.normal(0,0.2), -10.5+rng.normal(0,0.2), 5.0]) for i in range(n)}
    if scn["init"] == "far":
        return {0:np.array([-12.,-12.,5.]),1:np.array([-12.,12.,5.]),
                 2:np.array([12.,-12.,5.]),3:np.array([12.,12.,5.])}
    return {i: np.array([3*np.cos(2*np.pi*i/n) + rng.normal(0,0.2),
                          3*np.sin(2*np.pi*i/n) + rng.normal(0,0.2), 5.0]) for i in range(n)}


def simulate(formation, k_attract, alpha, sep, lookahead, p_rep, p_align, alt_stagger,
              scn_name, seed, cfg):
    scn = SCENARIOS[scn_name]
    team = init_team(scn, seed)
    vels = {k: np.zeros(3) for k in team}
    prev = {k: np.zeros(3) for k in team}
    apf = APFGoal(k_attract=k_attract, goal_region_m=0.8)
    orca_r = max(0.5, sep / 2.0)
    members = sorted(team.keys())
    predictor = TargetPredictor(lookahead_s=lookahead)
    smoothed = {k: np.zeros(3) for k in team}

    slot_errs, min_pairs, jerks = [], [], []
    collision_n = 0
    cur_formation = formation

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        if scn.get("shape_swap") and step == int((SIM_DURATION/DT) / 2):
            cur_formation = "shape:star" if formation != "shape:star" else "encircle"

        tgt, tyaw = target_pose(t, scn["omega"])
        predictor.update(tgt, t)
        pred_pos, _ = predictor.predict_pose(t)

        # Slots
        all_slots = []
        for idx, mid in enumerate(members):
            sp = slot_position(cur_formation if not cur_formation.startswith("shape:") else "encircle",
                                mid, pred_pos, tyaw,
                                cfg["formation"], member_index=idx, total_members=len(members))
            sp = np.array(sp, dtype=np.float64)
            sp[2] = 4.0 + alt_stagger * idx
            all_slots.append(sp)
        asg = assign_slots(team, all_slots)

        for idx, mid in enumerate(members):
            pos = team[mid]
            vel = vels[mid]
            goal = all_slots[asg.get(mid, idx)]
            slot_d = float(np.linalg.norm(goal - pos))
            scale = min(4.0, 1.0 + 0.3 * slot_d)
            attract = apf.force(pos, goal) * scale
            ns = [{"id":k, "pos":team[k], "vel":vels[k], "sigma_pos":0.1, "last_ts":t}
                  for k in members if k != mid]
            flock = vasarhelyi_acc(pos, vel, ns, r_rep=sep, r_align=6.0,
                                     p_rep=p_rep, p_align=p_align, p_visc=0.6, v_max=4.0)
            wall = wall_repulse_vel(pos, x_max=ARENA, y_max=ARENA, z_min=1.0, z_max=12.0,
                                     buffer_m=3.0, k_push=4.0)
            pref = attract + flock + wall
            safe = orca_3d(pos, vel, ns, pref, tau=2.0, radius=orca_r,
                           max_speed=4.0, asymmetry_deg=5.0, my_id=mid)
            ad_alpha = min(0.85, alpha + 0.05 * max(0, slot_d - 2.0))
            safe = (1 - ad_alpha) * vel + ad_alpha * safe
            vels[mid] = safe
            jerks.append(float(np.linalg.norm(safe - prev[mid])))
            prev[mid] = safe.copy()

        for mid in members:
            team[mid] = team[mid] + vels[mid] * DT

        errs = [np.linalg.norm(team[mid] - all_slots[asg.get(mid, i)]) for i, mid in enumerate(members)]
        slot_errs.append(float(np.mean(errs)))
        pairs = [float(np.linalg.norm(team[a] - team[b]))
                  for a, b in itertools.combinations(members, 2)]
        mp = min(pairs) if pairs else 10
        min_pairs.append(mp)
        if mp < 1.0:
            collision_n += 1

    return {
        "formation": formation, "k_attract": k_attract, "alpha": alpha,
        "separation": sep, "lookahead": lookahead, "p_rep": p_rep, "p_align": p_align,
        "alt_stagger": alt_stagger, "seed": seed, "scenario": scn_name,
        "slot_err": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pair": float(np.min(min_pairs)),
        "collisions": collision_n,
        "jerk": float(np.mean(jerks)),
    }


def score(r):
    return (r["slot_err"]
            + 0.5 * r["collisions"]                # heavy collision penalty
            + 4.0 * max(0, 1.5 - r["min_pair"])    # near-collision pressure
            + 1.0 * r["jerk"])


def round1_coarse(cfg):
    """600 sims across coarse parameter grid."""
    formations = ["encircle", "v"]
    k_attracts = [1.0, 1.8, 2.5]
    alphas = [0.25, 0.40]
    seps = [1.5, 2.5]
    lookaheads = [0.2, 0.6]
    p_reps = [2.5, 4.0]
    p_aligns = [0.3, 0.6]
    alt_staggers = [0.8, 1.5]
    seeds = [0, 1]
    scns = list(SCENARIOS.keys())[:5]   # 5 scenarios for speed

    combos = list(itertools.product(formations, k_attracts, alphas, seps, lookaheads,
                                     p_reps, p_aligns, alt_staggers, scns, seeds))
    return _run_batch(combos, cfg, "round1")


def round2_narrow(cfg, top_configs):
    """Narrow around top winners."""
    formations = list({c["formation"] for c in top_configs})
    ks_set = set()
    for c in top_configs:
        for delta in (-0.2, 0, 0.2):
            ks_set.add(round(c["k_attract"] + delta, 2))
    k_attracts = sorted(ks_set)
    alphas = sorted(set([round(c["alpha"], 2) for c in top_configs]) | {0.30, 0.35})
    seps = sorted(set([c["separation"] for c in top_configs]) | {2.0, 2.5})
    lookaheads = sorted(set([c["lookahead"] for c in top_configs]) | {0.4})
    p_reps = sorted(set([c["p_rep"] for c in top_configs]) | {3.5})
    p_aligns = [0.5]
    alt_staggers = sorted(set([c["alt_stagger"] for c in top_configs]) | {1.2})
    seeds = [0, 1, 2]
    scns = list(SCENARIOS.keys())[:5]

    combos = list(itertools.product(formations, k_attracts, alphas, seps, lookaheads,
                                     p_reps, p_aligns, alt_staggers, scns, seeds))
    return _run_batch(combos, cfg, "round2")


def round3_validate(cfg, best_config):
    """Full validation over all 8 scenarios × 10 seeds with best config."""
    seeds = list(range(10))
    scns = list(SCENARIOS.keys())
    combos = [(best_config["formation"], best_config["k_attract"], best_config["alpha"],
                best_config["separation"], best_config["lookahead"], best_config["p_rep"],
                best_config["p_align"], best_config["alt_stagger"], scn, sd)
               for scn in scns for sd in seeds]
    return _run_batch(combos, cfg, "round3")


def _run_batch(combos, cfg, label):
    t0 = time.time()
    runs = []
    for i, args in enumerate(combos):
        r = simulate(*args, cfg=cfg)
        r["score"] = score(r)
        runs.append(r)
        if (i + 1) % 200 == 0:
            print(f"  {label} {i+1}/{len(combos)} elapsed {time.time()-t0:.0f}s")
    print(f"  {label} done: {len(runs)} in {time.time()-t0:.1f}s")
    return runs


def _aggregate(runs):
    by = {}
    for r in runs:
        key = (r["formation"], r["k_attract"], r["alpha"], r["separation"],
                r["lookahead"], r["p_rep"], r["p_align"], r["alt_stagger"])
        by.setdefault(key, []).append(r)
    summary = []
    for k, rs in by.items():
        summary.append({
            "formation": k[0], "k_attract": k[1], "alpha": k[2], "separation": k[3],
            "lookahead": k[4], "p_rep": k[5], "p_align": k[6], "alt_stagger": k[7],
            "avg_score": float(np.mean([r["score"] for r in rs])),
            "worst_score": float(np.max([r["score"] for r in rs])),
            "avg_slot": float(np.mean([r["slot_err"] for r in rs])),
            "avg_pair": float(np.mean([r["min_pair"] for r in rs])),
            "tot_collisions": int(sum(r["collisions"] for r in rs)),
            "n_runs": len(rs),
        })
    summary.sort(key=lambda x: x["avg_score"])
    return summary


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo / "configs/swarm.yaml").read_text())
    docs = repo / "docs"

    print("─── ROUND 1: coarse grid ───")
    r1 = round1_coarse(cfg)
    r1_sum = _aggregate(r1)
    top3 = r1_sum[:3]
    print("Top 3 from round 1:")
    for c in top3:
        print(f"  {c['formation']} k={c['k_attract']} α={c['alpha']} sep={c['separation']} "
              f"la={c['lookahead']} prep={c['p_rep']} stagger={c['alt_stagger']} → "
              f"score={c['avg_score']:.2f} collisions={c['tot_collisions']}")

    print("\n─── ROUND 2: narrow search ───")
    r2 = round2_narrow(cfg, top3)
    r2_sum = _aggregate(r2)
    best = r2_sum[0]
    print(f"Winner: {best['formation']} k={best['k_attract']} α={best['alpha']} "
          f"sep={best['separation']} la={best['lookahead']} prep={best['p_rep']} "
          f"palign={best['p_align']} stagger={best['alt_stagger']}")
    print(f"  score={best['avg_score']:.2f}  worst={best['worst_score']:.2f}  "
          f"collisions={best['tot_collisions']}")

    print("\n─── ROUND 3: full validation (80 sims) ───")
    r3 = round3_validate(cfg, best)
    r3_sum_by_scn = {}
    for r in r3:
        r3_sum_by_scn.setdefault(r["scenario"], []).append(r)

    # Docs
    md = docs / "FINAL_TUNING.md"
    with md.open("w") as f:
        f.write("# OtoSwarm — Iterative Auto-Tuning Final Results\n\n")
        f.write(f"3-round narrow search: {len(r1)+len(r2)+len(r3)} total sims\n\n")
        f.write("## Round 1: coarse grid (8-dim)\n\n")
        f.write(f"- {len(r1)} sims\n- Top 3 configs:\n\n")
        f.write("| # | Form | k_atr | α | sep | la | p_rep | stagger | Score | Coll |\n")
        f.write("|---|---|---|---|---|---|---|---|---|---|\n")
        for i, c in enumerate(top3):
            f.write(f"| {i+1} | {c['formation']} | {c['k_attract']} | {c['alpha']} | "
                    f"{c['separation']} | {c['lookahead']} | {c['p_rep']} | "
                    f"{c['alt_stagger']} | {c['avg_score']:.2f} | {c['tot_collisions']} |\n")
        f.write("\n## Round 2: narrow search around top-3\n\n")
        f.write(f"- {len(r2)} sims\n- Winner:\n\n")
        f.write(f"- formation: `{best['formation']}`\n- k_attract: {best['k_attract']}\n")
        f.write(f"- alpha: {best['alpha']}\n- separation: {best['separation']}\n")
        f.write(f"- lookahead: {best['lookahead']}s\n- p_rep: {best['p_rep']}\n")
        f.write(f"- p_align: {best['p_align']}\n- alt_stagger: {best['alt_stagger']}\n")
        f.write(f"- avg score: {best['avg_score']:.2f}\n- worst score: {best['worst_score']:.2f}\n")
        f.write(f"- total collisions: {best['tot_collisions']}\n\n")
        f.write("## Round 3: full validation\n\n")
        f.write("80 sims (8 scenarios × 10 seeds) with winning config:\n\n")
        f.write("| Scenario | Avg score | Avg slot | Avg min_pair | Collisions |\n")
        f.write("|---|---|---|---|---|\n")
        for scn, rs in r3_sum_by_scn.items():
            sc = float(np.mean([r["score"] for r in rs]))
            sl = float(np.mean([r["slot_err"] for r in rs]))
            mp = float(np.mean([r["min_pair"] for r in rs]))
            coll = sum(r["collisions"] for r in rs)
            f.write(f"| {scn} | {sc:.2f} | {sl:.2f}m | {mp:.2f}m | {coll} |\n")
        all_collisions = sum(r["collisions"] for r in r3)
        f.write(f"\n**Total collisions across all 80 sims: {all_collisions}**\n\n")
        f.write(f"_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    # Raw json
    (docs / "iter_tune_raw.json").write_text(json.dumps({
        "round1": r1, "round2": r2, "round3": r3, "winner": best,
    }, indent=2))

    print(f"\n=== saved {md.name} ===")
    print(f"=== WINNER ===")
    print(f"  formation: {best['formation']}")
    print(f"  k_attract: {best['k_attract']}")
    print(f"  alpha: {best['alpha']}")
    print(f"  separation: {best['separation']}")
    print(f"  lookahead: {best['lookahead']}")
    print(f"  p_rep: {best['p_rep']}")
    print(f"  alt_stagger: {best['alt_stagger']}")
    print(f"  round-3 total collisions over 80 sims: {sum(r['collisions'] for r in r3)}")

    return best


if __name__ == "__main__":
    main()
