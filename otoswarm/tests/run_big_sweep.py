"""Expanded swarm sweep — find best across many dims.

Dimensions tested:
  - formations: 4
  - patrols: 5
  - swarm size: [4, 6, 8]
  - target speed (omega): [0.05, 0.10, 0.20]
  - k_attract: [1.2, 2.0, 3.0]
  - seeds: 3

Metrics aggregated and ranked. Multi-dim winners surfaced.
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


FORMATIONS = ["trailing_diamond", "v", "line", "encircle"]
PATROLS = ["circle", "figure8", "line", "square"]    # drop hover (static)
SWARM_SIZES = [4, 6, 8]
OMEGAS = [0.05, 0.10, 0.20]
K_ATTRACTS = [1.2, 2.0, 3.0]
SEEDS = [0, 1, 2]
SIM_DURATION = 25.0
DT = 0.05
ARENA = 14.0


def patrol_pos(name: str, t: float, omega: float) -> tuple[np.ndarray, float]:
    if name == "circle":
        R = 10.0
        return np.array([R * np.cos(omega * t), R * np.sin(omega * t), 5.0]), omega * t + np.pi/2
    if name == "figure8":
        a = 7.0
        s, c = np.sin(omega * t), np.cos(omega * t)
        denom = 1 + s*s
        return np.array([a*c/denom, a*s*c/denom, 5.0]), 0.0
    if name == "line":
        phase = (omega * 2 * t) % (2 * np.pi)
        if phase < np.pi:
            x = 10.0 * (phase / np.pi) - 5
            yaw = 0.0
        else:
            x = 10.0 * (1 - (phase - np.pi) / np.pi) - 5
            yaw = np.pi
        return np.array([x, 0.0, 5.0]), yaw
    if name == "square":
        period = 2 * np.pi / omega
        phase = (t % period) / period
        s = 5
        if phase < 0.25:
            x, y = -s + 4*s*(phase/0.25), -s
        elif phase < 0.5:
            x, y = s, -s + 4*s*((phase-0.25)/0.25)
        elif phase < 0.75:
            x, y = s - 4*s*((phase-0.5)/0.25), s
        else:
            x, y = -s, s - 4*s*((phase-0.75)/0.25)
        return np.array([x, y, 5.0]), 0.0
    return np.array([0, 0, 5.0]), 0.0


def simulate(formation: str, patrol: str, n_chasers: int,
              omega: float, k_attract: float, seed: int,
              cfg: dict) -> dict:
    rng = np.random.default_rng(seed * 1000)
    # Random spawn around (0,0) circle
    team_a = {}
    for i in range(n_chasers):
        theta = 2 * np.pi * i / n_chasers + rng.uniform(-0.2, 0.2)
        team_a[i] = np.array([3 * np.cos(theta) + rng.normal(0, 0.2),
                                3 * np.sin(theta) + rng.normal(0, 0.2),
                                5.0])
    team_a_vel = {k: np.zeros(3) for k in team_a}

    apf = APFGoal(k_attract=k_attract, goal_region_m=0.8)
    flock = AdaptiveFlocker(k_sep=0.8, k_align=0.2, k_coh=0.0, tau_s=0.5)

    slot_errs, min_pairs, max_speeds, jerk_vals = [], [], [], []
    wall_violations = 0
    catch_t = None
    members = sorted(team_a.keys())
    prev_vel = {k: np.zeros(3) for k in team_a}

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        target_pos, target_yaw = patrol_pos(patrol, t, omega)

        new_positions = {}
        for idx, mid in enumerate(members):
            pos, vel = team_a[mid], team_a_vel[mid]
            goal = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(members))
            attract = apf.force(pos, goal)
            neighbors = [{"id": k, "pos": team_a[k], "vel": team_a_vel[k],
                          "sigma_pos": 0.1, "last_ts": t}
                         for k in members if k != mid]
            flock_acc = flock.cmd(pos, vel, neighbors)
            wall = wall_repulse_vel(pos, x_max=ARENA, y_max=ARENA,
                                     buffer_m=3.0, k_push=3.0)
            pref = attract + flock_acc + wall
            safe = orca_3d(pos, vel, neighbors, pref, tau=2.0, radius=0.6,
                           max_speed=2.5, asymmetry_deg=5.0, my_id=mid)
            safe = 0.6 * vel + 0.4 * safe
            new_positions[mid] = pos + safe * DT
            jerk_vals.append(float(np.linalg.norm(safe - prev_vel[mid])))
            prev_vel[mid] = safe.copy()
            team_a_vel[mid] = safe
            max_speeds.append(float(np.linalg.norm(safe)))
        team_a.update(new_positions)

        # Per-step metrics
        err_now = []
        for idx, mid in enumerate(members):
            slot = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(members))
            err_now.append(np.linalg.norm(team_a[mid] - slot))
        slot_errs.append(float(np.mean(err_now)))

        pair_dists = [float(np.linalg.norm(team_a[a] - team_a[b]))
                       for a, b in itertools.combinations(members, 2)]
        min_pairs.append(min(pair_dists) if pair_dists else 1.5)

        for mid in members:
            p = team_a[mid]
            if abs(p[0]) > ARENA or abs(p[1]) > ARENA:
                wall_violations += 1

        if catch_t is None:
            for mid in members:
                if np.linalg.norm(team_a[mid] - target_pos) < 2.5:
                    catch_t = t
                    break

    return {
        "formation": formation,
        "patrol": patrol,
        "n": n_chasers,
        "omega": omega,
        "k_attract": k_attract,
        "seed": seed,
        "slot_err": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pair": float(np.min(min_pairs)),
        "wall_viol": int(wall_violations),
        "catch_s": catch_t if catch_t is not None else SIM_DURATION,
        "max_speed": float(np.max(max_speeds)),
        "jerk": float(np.mean(jerk_vals)),
    }


def score(m: dict) -> float:
    return (m["slot_err"]
            + 8 * max(0, 1.2 - m["min_pair"])
            + 0.03 * m["wall_viol"]
            + 0.04 * m["catch_s"]
            + 1.5 * m["jerk"])


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo / "configs/swarm.yaml").read_text())
    docs = repo / "docs"
    docs.mkdir(exist_ok=True)

    combos = list(itertools.product(FORMATIONS, PATROLS, SWARM_SIZES, OMEGAS, K_ATTRACTS, SEEDS))
    print(f"running {len(combos)} sims ({len(FORMATIONS)} formations × {len(PATROLS)} patrols × "
          f"{len(SWARM_SIZES)} sizes × {len(OMEGAS)} speeds × {len(K_ATTRACTS)} gains × {len(SEEDS)} seeds)")
    t0 = time.time()
    runs = []
    for i, (f, p, n, w, k, s) in enumerate(combos):
        m = simulate(f, p, n, w, k, s, cfg)
        m["score"] = score(m)
        runs.append(m)
        if (i + 1) % 50 == 0:
            print(f"  [{i+1}/{len(combos)}] elapsed {time.time()-t0:.1f}s")
    dur = time.time() - t0
    print(f"\n  total: {len(runs)} sims in {dur:.1f}s")

    # ─── aggregates ───
    runs.sort(key=lambda x: x["score"])

    # Per-formation × patrol best (averaged across other dims)
    by_combo = {}
    for r in runs:
        key = (r["formation"], r["patrol"])
        by_combo.setdefault(key, []).append(r)
    combo_summary = []
    for (f, p), rs in by_combo.items():
        combo_summary.append({
            "formation": f, "patrol": p,
            "avg_score": float(np.mean([r["score"] for r in rs])),
            "avg_slot": float(np.mean([r["slot_err"] for r in rs])),
            "avg_min_pair": float(np.mean([r["min_pair"] for r in rs])),
            "avg_catch": float(np.mean([r["catch_s"] for r in rs])),
            "n_runs": len(rs),
        })
    combo_summary.sort(key=lambda x: x["avg_score"])

    # Per-swarm-size best
    by_size = {n: [] for n in SWARM_SIZES}
    for r in runs:
        by_size[r["n"]].append(r)
    size_best = {n: min(rs, key=lambda x: x["score"]) for n, rs in by_size.items()}

    # Per-target-speed best
    by_omega = {w: [] for w in OMEGAS}
    for r in runs:
        by_omega[r["omega"]].append(r)
    omega_best = {w: min(rs, key=lambda x: x["score"]) for w, rs in by_omega.items()}

    # k_attract analysis — does gain matter?
    by_k = {k: [] for k in K_ATTRACTS}
    for r in runs:
        by_k[r["k_attract"]].append(r)
    k_summary = {k: {
        "avg_score": float(np.mean([r["score"] for r in rs])),
        "avg_slot": float(np.mean([r["slot_err"] for r in rs])),
        "avg_jerk": float(np.mean([r["jerk"] for r in rs])),
    } for k, rs in by_k.items()}

    # ─── save ───
    out_md = docs / "BIG_SWEEP_RESULTS.md"
    out_json = docs / "big_sweep_raw.json"
    out_json.write_text(json.dumps(runs, indent=2))

    with out_md.open("w") as f:
        f.write("# OtoSwarm — Big Sweep Results\n\n")
        f.write(f"Multi-dimensional sweep: {len(runs)} sims in {dur:.1f}s\n\n")
        f.write(f"- Formations: {FORMATIONS}\n")
        f.write(f"- Patrols: {PATROLS}\n")
        f.write(f"- Swarm sizes: {SWARM_SIZES}\n")
        f.write(f"- Target ω (rad/s): {OMEGAS}\n")
        f.write(f"- k_attract: {K_ATTRACTS}\n")
        f.write(f"- Seeds: {len(SEEDS)}\n\n")

        f.write("## Score = slot_err + 8*max(0,1.2-min_pair) + 0.03*walls + 0.04*catch + 1.5*jerk\n\n")
        f.write("Lower = better.\n\n")

        f.write("## Top 10 absolute best runs\n\n")
        f.write("| # | Formation | Patrol | N | ω | k_atr | Score | Slot | MinPair | Catch | Jerk |\n")
        f.write("|---|---|---|---|---|---|---|---|---|---|---|\n")
        for i, r in enumerate(runs[:10]):
            f.write(f"| {i+1} | {r['formation']} | {r['patrol']} | {r['n']} | {r['omega']} | "
                    f"{r['k_attract']} | {r['score']:.2f} | {r['slot_err']:.2f} | "
                    f"{r['min_pair']:.2f} | {r['catch_s']:.1f} | {r['jerk']:.3f} |\n")

        f.write("\n## Per (formation × patrol) — averaged across all sizes/speeds/gains\n\n")
        f.write("| Rank | Formation | Patrol | Avg score | Avg slot | Avg minPair | Avg catch | N runs |\n")
        f.write("|---|---|---|---|---|---|---|---|\n")
        for i, c in enumerate(combo_summary[:10]):
            f.write(f"| {i+1} | {c['formation']} | {c['patrol']} | {c['avg_score']:.2f} | "
                    f"{c['avg_slot']:.2f} | {c['avg_min_pair']:.2f} | {c['avg_catch']:.1f} | {c['n_runs']} |\n")

        f.write("\n## Best per swarm size\n\n")
        f.write("| Size | Best combo | Score | Slot | MinPair |\n")
        f.write("|---|---|---|---|---|\n")
        for n, r in size_best.items():
            f.write(f"| {n} chasers | {r['formation']}+{r['patrol']} | {r['score']:.2f} | "
                    f"{r['slot_err']:.2f} | {r['min_pair']:.2f} |\n")

        f.write("\n## Best per target speed\n\n")
        f.write("| ω (rad/s) | Best combo | Score | Catch | Slot |\n")
        f.write("|---|---|---|---|---|\n")
        for w, r in omega_best.items():
            f.write(f"| {w} | {r['formation']}+{r['patrol']} | {r['score']:.2f} | "
                    f"{r['catch_s']:.1f}s | {r['slot_err']:.2f}m |\n")

        f.write("\n## k_attract sensitivity\n\n")
        f.write("Does APF gain matter? (averaged over all combos)\n\n")
        f.write("| k_attract | Avg score | Avg slot err | Avg jerk |\n")
        f.write("|---|---|---|---|\n")
        for k in K_ATTRACTS:
            s = k_summary[k]
            f.write(f"| {k} | {s['avg_score']:.2f} | {s['avg_slot']:.2f}m | {s['avg_jerk']:.3f} |\n")
        best_k = min(K_ATTRACTS, key=lambda k: k_summary[k]['avg_score'])
        f.write(f"\n**Best k_attract: {best_k}**\n\n")

        f.write("## Recommended defaults\n\n")
        best = runs[0]
        f.write(f"- Formation: `{best['formation']}`\n")
        f.write(f"- Patrol: `{best['patrol']}`\n")
        f.write(f"- Swarm size: {best['n']} chasers\n")
        f.write(f"- Target ω: {best['omega']} rad/s\n")
        f.write(f"- k_attract: {best['k_attract']}\n")
        f.write(f"- Expected: slot_err {best['slot_err']:.2f}m, min_pair {best['min_pair']:.2f}m, "
                f"catch {best['catch_s']:.1f}s\n\n")

        f.write(f"_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    print(f"\n=== saved {out_md.name}, {out_json.name} ===")
    print(f"\n=== TOP 5 ABSOLUTE ===")
    for i, r in enumerate(runs[:5]):
        print(f"  {i+1}. {r['formation']:<18} + {r['patrol']:<7} n={r['n']} ω={r['omega']:.2f} k={r['k_attract']} "
              f"→ score={r['score']:.2f} slot={r['slot_err']:.2f}m pair={r['min_pair']:.2f}m")
    print(f"\n=== TOP COMBOS (averaged) ===")
    for c in combo_summary[:5]:
        print(f"  {c['formation']:<18} + {c['patrol']:<7} → score={c['avg_score']:.2f}")
    print(f"\n=== BEST k_attract: {best_k}")


if __name__ == "__main__":
    main()
