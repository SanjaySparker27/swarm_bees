"""Sweep min_separation vs other params — find best safety/tracking trade-off.

For each (formation × separation × max_vel × seeds) → measure:
  - min_pair (should ≥ separation)
  - violation_count (ticks where any pair < separation)
  - slot_err (tracking quality)
  - smoothness (jerk)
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


FORMATIONS = ["v", "encircle", "line"]
SEPARATIONS = [1.0, 1.5, 2.0, 2.5, 3.0, 4.0]
MAX_VELS = [2.0, 3.5, 5.0]
SEEDS = [0, 1, 2]
SIM_DURATION = 25.0
DT = 0.05
ARENA = 14.0


def figure8(t, omega=0.12):
    a = 7.0
    s, c = np.sin(omega*t), np.cos(omega*t)
    denom = 1 + s*s
    return np.array([a*c/denom, a*s*c/denom, 5.0]), 0.0


def simulate(formation, separation, max_vel, seed, cfg):
    rng = np.random.default_rng(seed)
    n = 4
    team_a = {i: np.array([3*np.cos(2*np.pi*i/n) + rng.normal(0, 0.2),
                            3*np.sin(2*np.pi*i/n) + rng.normal(0, 0.2),
                            5.0]) for i in range(n)}
    team_a_vel = {k: np.zeros(3) for k in team_a}
    prev_vel = {k: np.zeros(3) for k in team_a}
    apf = APFGoal(k_attract=2.0, goal_region_m=0.8)
    flock = AdaptiveFlocker(k_sep=0.8, k_align=0.2, k_coh=0.0, tau_s=0.5)
    orca_radius = max(0.5, separation / 2.0)

    slot_errs, min_pairs, jerk_vals = [], [], []
    violation_count = 0
    members = sorted(team_a.keys())

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        target_pos, target_yaw = figure8(t)
        for idx, mid in enumerate(members):
            pos, vel = team_a[mid], team_a_vel[mid]
            goal = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=n)
            attract = apf.force(pos, goal)
            neighbors = [{"id": k, "pos": team_a[k], "vel": team_a_vel[k],
                          "sigma_pos": 0.1, "last_ts": t}
                         for k in members if k != mid]
            flock_acc = flock.cmd(pos, vel, neighbors)
            wall = wall_repulse_vel(pos, x_max=13, y_max=13, buffer_m=4, k_push=8)
            pref = attract + flock_acc + wall
            safe = orca_3d(pos, vel, neighbors, pref, tau=2.0,
                           radius=orca_radius, max_speed=max_vel,
                           asymmetry_deg=5.0, my_id=mid)
            safe = 0.55 * vel + 0.45 * safe
            team_a_vel[mid] = safe
            jerk_vals.append(float(np.linalg.norm(safe - prev_vel[mid])))
            prev_vel[mid] = safe.copy()
        for mid in members:
            team_a[mid] = team_a[mid] + team_a_vel[mid] * DT

        errs = []
        for idx, mid in enumerate(members):
            slot = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=n)
            errs.append(np.linalg.norm(team_a[mid] - slot))
        slot_errs.append(float(np.mean(errs)))

        pair_dists = [float(np.linalg.norm(team_a[a] - team_a[b]))
                       for a, b in itertools.combinations(members, 2)]
        min_d = min(pair_dists) if pair_dists else float('inf')
        min_pairs.append(min_d)
        if min_d < separation:
            violation_count += 1

    return {
        "formation": formation,
        "separation": separation,
        "max_vel": max_vel,
        "seed": seed,
        "slot_err": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pair": float(np.min(min_pairs)),
        "violations": violation_count,
        "violation_pct": 100.0 * violation_count / len(min_pairs),
        "jerk": float(np.mean(jerk_vals)),
    }


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo / "configs/swarm.yaml").read_text())
    docs = repo / "docs"
    combos = list(itertools.product(FORMATIONS, SEPARATIONS, MAX_VELS, SEEDS))
    print(f"separation sweep: {len(combos)} sims")
    t0 = time.time()
    runs = []
    for i, (f, sep, mv, s) in enumerate(combos):
        runs.append(simulate(f, sep, mv, s, cfg))
        if (i+1) % 30 == 0:
            print(f"  {i+1}/{len(combos)} done, {time.time()-t0:.1f}s")
    print(f"\n  total: {len(runs)} sims in {time.time()-t0:.1f}s")

    # Aggregate
    by = {}
    for r in runs:
        k = (r["formation"], r["separation"], r["max_vel"])
        by.setdefault(k, []).append(r)
    summary = []
    for (f, sep, mv), rs in by.items():
        summary.append({
            "formation": f, "separation": sep, "max_vel": mv,
            "avg_slot_err": float(np.mean([r["slot_err"] for r in rs])),
            "avg_min_pair": float(np.mean([r["min_pair"] for r in rs])),
            "avg_violation_pct": float(np.mean([r["violation_pct"] for r in rs])),
            "avg_jerk": float(np.mean([r["jerk"] for r in rs])),
        })

    md = docs / "SEPARATION_SWEEP.md"
    with md.open("w") as f:
        f.write("# Separation Distance Sweep\n\n")
        f.write(f"Sims: {len(runs)} ({len(FORMATIONS)}×{len(SEPARATIONS)}×{len(MAX_VELS)}×{len(SEEDS)})\n\n")
        f.write("## How violation% varies with separation setting\n\n")
        f.write("(% of ticks where any pair < separation threshold)\n\n")
        f.write("| Formation | sep=1m | 1.5m | 2m | 2.5m | 3m | 4m |\n")
        f.write("|---|---|---|---|---|---|---|\n")
        for form in FORMATIONS:
            row = [form]
            for sep in SEPARATIONS:
                rs = [r for r in runs if r["formation"] == form and r["separation"] == sep]
                pct = float(np.mean([r["violation_pct"] for r in rs])) if rs else 0
                row.append(f"{pct:.1f}%")
            f.write("| " + " | ".join(row) + " |\n")

        f.write("\n## Best separation setting per formation\n\n")
        f.write("| Formation | Best sep | Slot err | Violation % | Notes |\n")
        f.write("|---|---|---|---|---|\n")
        for form in FORMATIONS:
            cands = [s for s in summary if s["formation"] == form]
            best = min(cands, key=lambda x: x["avg_violation_pct"] * 10 + x["avg_slot_err"])
            f.write(f"| {form} | {best['separation']}m | {best['avg_slot_err']:.2f}m | "
                    f"{best['avg_violation_pct']:.1f}% | "
                    f"{'✓ no collisions' if best['avg_violation_pct'] < 1 else 'minor risk'} |\n")

        f.write("\n## Max speed × separation\n\n")
        f.write("Higher speed = harder to maintain separation. Slot_err shown.\n\n")
        f.write("| Speed | sep=1m | 2m | 3m | 4m |\n")
        f.write("|---|---|---|---|---|\n")
        for mv in MAX_VELS:
            row = [f"{mv} m/s"]
            for sep in [1.0, 2.0, 3.0, 4.0]:
                rs = [r for r in runs if r["max_vel"] == mv and r["separation"] == sep]
                err = float(np.mean([r["slot_err"] for r in rs])) if rs else 0
                row.append(f"{err:.2f}m")
            f.write("| " + " | ".join(row) + " |\n")

        f.write(f"\n_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    (docs / "separation_raw.json").write_text(json.dumps(runs, indent=2))
    print(f"\n=== saved {md.name} ===")
    print("\n=== violation % per (form, sep) ===")
    for form in FORMATIONS:
        for sep in SEPARATIONS:
            rs = [r for r in runs if r["formation"] == form and r["separation"] == sep]
            pct = float(np.mean([r["violation_pct"] for r in rs])) if rs else 0
            print(f"  {form:<10} sep={sep}m → violations {pct:.1f}%")


if __name__ == "__main__":
    main()
