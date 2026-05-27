"""Mega sweep — final tune pass.

Expands fine_tune: adds wall_k_push, asymmetry_deg, tau_horizon dimensions.
Tests 10 scenarios. Reports Pareto-best.
"""
from __future__ import annotations
import itertools, json, time
from pathlib import Path
import numpy as np
import yaml

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from otoswarm.motion.orca3d import orca_3d
from otoswarm.motion.apf import APFGoal
from otoswarm.motion.formation import slot_position
from otoswarm.motion.wall_repulse import wall_repulse_vel


SIM_DURATION = 18.0
DT = 0.05
ARENA = 13.0

SCENARIOS = {
    "stationary":      {"omega": 0.0,  "phase": "normal"},
    "slow_circle":     {"omega": 0.05, "phase": "normal"},
    "med_circle":      {"omega": 0.12, "phase": "normal"},
    "fast_circle":     {"omega": 0.30, "phase": "normal"},
    "very_fast":       {"omega": 0.50, "phase": "normal"},
    "wall_chase":      {"omega": 0.12, "phase": "wall"},
    "bunched":         {"omega": 0.10, "phase": "bunched"},
    "wall_start":      {"omega": 0.05, "phase": "wall_start"},
    "big_offset":      {"omega": 0.10, "phase": "big_offset"},
    "reversal":        {"omega": 0.15, "phase": "reversal"},
}


def target_pose(t, scn):
    om = scn["omega"]
    if scn["phase"] == "wall":
        R = 2.5
        return np.array([10 + R*np.cos(om*t), R*np.sin(om*t), 5]), 0.0
    if scn["phase"] == "reversal":
        # Target reverses direction every 5s
        side = 1.0 if (int(t / 5) % 2) == 0 else -1.0
        a = 7
        s, c = np.sin(side*om*t), np.cos(side*om*t)
        denom = 1+s*s
        return np.array([a*c/denom, a*s*c/denom, 5]), 0.0
    if om == 0.0:
        return np.array([0, 0, 5]), 0.0
    a = 7
    s, c = np.sin(om*t), np.cos(om*t)
    denom = 1+s*s
    return np.array([a*c/denom, a*s*c/denom, 5]), 0.0


def init_team(scn, seed):
    rng = np.random.default_rng(seed)
    n = 4
    if scn["phase"] == "bunched":
        return {i: np.array([0.5+rng.normal(0,0.2), 0.5+rng.normal(0,0.2), 5]) for i in range(n)}
    if scn["phase"] == "wall_start":
        return {i: np.array([11.5+rng.normal(0,0.3), -10.5+rng.normal(0,0.3), 5]) for i in range(n)}
    if scn["phase"] == "big_offset":
        return {0:np.array([-12.,-12.,5.]),1:np.array([-12.,12.,5.]),2:np.array([12.,-12.,5.]),3:np.array([12.,12.,5.])}
    return {i: np.array([3*np.cos(2*np.pi*i/n)+rng.normal(0,0.3),
                         3*np.sin(2*np.pi*i/n)+rng.normal(0,0.3), 5]) for i in range(n)}


def simulate(formation, k_attract, alpha, sep, wall_k, asym, tau, seed, scn_name, cfg):
    scn = SCENARIOS[scn_name]
    team = init_team(scn, seed)
    vels = {k: np.zeros(3) for k in team}
    prev = {k: np.zeros(3) for k in team}
    apf = APFGoal(k_attract=k_attract, goal_region_m=0.8)
    members = sorted(team.keys())
    orca_r = max(0.5, sep/2.0)

    slot_errs, min_pairs, jerks = [], [], []
    settle_t = None
    settle_start = None
    escape_n = floor_n = violation_n = 0

    for step in range(int(SIM_DURATION/DT)):
        t = step*DT
        tgt, tyaw = target_pose(t, scn)
        for idx, mid in enumerate(members):
            pos, vel = team[mid], vels[mid]
            goal = slot_position(formation, mid, tgt, tyaw, cfg["formation"],
                                  member_index=idx, total_members=len(members))
            slot_d = float(np.linalg.norm(goal-pos))
            scale = min(2.5, 1.0 + 0.15*slot_d)
            attract = apf.force(pos, goal) * scale
            ns = [{"id":k, "pos":team[k], "vel":vels[k], "sigma_pos":0.1, "last_ts":t}
                  for k in members if k != mid]
            wall = wall_repulse_vel(pos, x_max=ARENA, y_max=ARENA,
                                     z_min=1.0, z_max=12.0,
                                     buffer_m=3.0, k_push=wall_k)
            pref = attract + wall
            safe = orca_3d(pos, vel, ns, pref, tau=tau, radius=orca_r,
                           max_speed=5.0, asymmetry_deg=asym, my_id=mid)
            safe = (1-alpha)*vel + alpha*safe
            vels[mid] = safe
            jerks.append(float(np.linalg.norm(safe-prev[mid])))
            prev[mid] = safe.copy()
        for mid in members:
            team[mid] += vels[mid]*DT
            p = team[mid]
            if abs(p[0])>ARENA or abs(p[1])>ARENA: escape_n += 1
            if p[2] < 1.0: floor_n += 1

        errs = []
        for idx, mid in enumerate(members):
            slot = slot_position(formation, mid, tgt, tyaw, cfg["formation"],
                                  member_index=idx, total_members=len(members))
            errs.append(np.linalg.norm(team[mid]-slot))
        me = float(np.mean(errs))
        slot_errs.append(me)
        pair = [float(np.linalg.norm(team[a]-team[b]))
                for a,b in itertools.combinations(members,2)]
        md = min(pair) if pair else 1
        min_pairs.append(md)
        if md < sep: violation_n += 1
        if me < 1.5:
            if settle_start is None: settle_start = t
            elif t-settle_start>2 and settle_t is None: settle_t = settle_start
        else: settle_start = None

    return {
        "scenario": scn_name, "formation": formation,
        "k_attract": k_attract, "alpha": alpha, "separation": sep,
        "wall_k": wall_k, "asymmetry": asym, "tau": tau, "seed": seed,
        "slot_err": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pair": float(np.min(min_pairs)),
        "violation_pct": 100*violation_n/len(min_pairs),
        "escape_n": escape_n, "floor_n": floor_n,
        "settle_s": settle_t if settle_t else SIM_DURATION,
        "jerk": float(np.mean(jerks)),
    }


def score(r):
    return (r["slot_err"]
            + 0.1*r["violation_pct"]
            + 0.01*r["escape_n"]
            + 0.01*r["floor_n"]
            + 0.03*r["settle_s"]
            + 1.5*r["jerk"])


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo/"configs/swarm.yaml").read_text())
    docs = repo/"docs"

    # Compact sweep — focused on top combos from prior sweeps
    FORMATIONS = ["encircle", "v"]
    K_ATTRACTS = [1.5, 1.8, 2.2]
    ALPHAS = [0.30, 0.35, 0.45]
    SEPS = [1.5, 2.0]
    WALL_KS = [4.0, 8.0]
    ASYMS = [3.0, 5.0]
    TAUS = [2.0, 3.0]
    SEEDS = [0, 1]

    combos = list(itertools.product(SCENARIOS.keys(), FORMATIONS, K_ATTRACTS, ALPHAS,
                                     SEPS, WALL_KS, ASYMS, TAUS, SEEDS))
    print(f"mega sweep: {len(combos)} sims")
    t0 = time.time()
    runs = []
    for i, args in enumerate(combos):
        scn, f, k, a, sep, wk, asy, tau, sd = args
        r = simulate(f, k, a, sep, wk, asy, tau, sd, scn, cfg)
        r["score"] = score(r)
        runs.append(r)
        if (i+1) % 500 == 0:
            print(f"  {i+1}/{len(combos)} elapsed {time.time()-t0:.0f}s")
    dur = time.time()-t0
    print(f"\n  total {len(runs)} in {dur:.1f}s")

    # Per-config avg score
    by_cfg = {}
    for r in runs:
        key = (r["formation"], r["k_attract"], r["alpha"], r["separation"],
                r["wall_k"], r["asymmetry"], r["tau"])
        by_cfg.setdefault(key, []).append(r)
    summary = []
    for k, rs in by_cfg.items():
        summary.append({
            "formation": k[0], "k_attract": k[1], "alpha": k[2], "separation": k[3],
            "wall_k": k[4], "asymmetry": k[5], "tau": k[6],
            "avg_score": float(np.mean([r["score"] for r in rs])),
            "worst_score": float(np.max([r["score"] for r in rs])),
            "avg_slot": float(np.mean([r["slot_err"] for r in rs])),
            "avg_violation": float(np.mean([r["violation_pct"] for r in rs])),
            "n": len(rs),
        })
    summary.sort(key=lambda x: x["avg_score"])

    md = docs/"MEGA_SWEEP_REPORT.md"
    with md.open("w") as f:
        f.write("# Mega Sweep Report\n\n")
        f.write(f"Sims: {len(runs)}  Duration: {dur:.1f}s\n\n")
        f.write(f"Scenarios: {list(SCENARIOS.keys())}\n\n")
        f.write("## Top 15 configs (avg)\n\n")
        f.write("| # | F | k_atr | α | sep | wall_k | asym | τ | Avg | Worst | Slot | Viol% |\n")
        f.write("|---|---|---|---|---|---|---|---|---|---|---|---|\n")
        for i, c in enumerate(summary[:15]):
            f.write(f"| {i+1} | {c['formation']} | {c['k_attract']} | {c['alpha']} | "
                    f"{c['separation']} | {c['wall_k']} | {c['asymmetry']} | "
                    f"{c['tau']} | {c['avg_score']:.2f} | {c['worst_score']:.2f} | "
                    f"{c['avg_slot']:.2f} | {c['avg_violation']:.1f} |\n")

        f.write("\n## Per-scenario best\n\n")
        f.write("| Scenario | F | k | α | sep | wk | asy | τ | Score |\n")
        f.write("|---|---|---|---|---|---|---|---|---|\n")
        for scn in SCENARIOS:
            sub = [r for r in runs if r["scenario"] == scn]
            best = min(sub, key=lambda r: r["score"])
            f.write(f"| {scn} | {best['formation']} | {best['k_attract']} | "
                    f"{best['alpha']} | {best['separation']} | {best['wall_k']} | "
                    f"{best['asymmetry']} | {best['tau']} | {best['score']:.2f} |\n")

        b = summary[0]
        f.write("\n## Recommended\n\n")
        f.write(f"- formation: `{b['formation']}`\n- k_attract: {b['k_attract']}\n")
        f.write(f"- alpha: {b['alpha']}\n- min_separation: {b['separation']}\n")
        f.write(f"- wall_k_push: {b['wall_k']}\n- asymmetry_deg: {b['asymmetry']}\n")
        f.write(f"- orca_tau: {b['tau']}\n- Avg score: {b['avg_score']:.2f}\n")
        f.write(f"\n_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    (docs/"mega_sweep_raw.json").write_text(json.dumps(runs, indent=2))
    print(f"\n=== saved {md.name} ===\n")
    print("=== TOP 5 ===")
    for c in summary[:5]:
        print(f"  {c['formation']:<10} k={c['k_attract']} α={c['alpha']} sep={c['separation']} "
              f"wk={c['wall_k']} asy={c['asymmetry']} τ={c['tau']} → avg={c['avg_score']:.2f}")


if __name__ == "__main__":
    main()
