"""Fine-tune sweep — test multiple failure cases, find optimal gains.

7 scenarios stress different failure modes:
  S1  stationary target           → tracking precision
  S2  slow target (ω=0.05)        → smooth chase
  S3  fast target (ω=0.30)        → catch-up + overshoot
  S4  target near wall            → wall + chase interaction
  S5  bunched start (drones <1m)  → ORCA vs APF tension
  S6  inside-wall start           → wall recovery
  S7  big initial offset          → settle time

Each scenario × 5 (k_attract, alpha) × 3 (min_separation) × 3 (formation) × 3 seeds.
Find per-scenario Pareto winners + global weighted optimum.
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
from otoswarm.motion.apf import APFGoal
from otoswarm.motion.formation import slot_position
from otoswarm.motion.wall_repulse import wall_repulse_vel


SIM_DURATION = 20.0
DT = 0.05
ARENA = 13.0


SCENARIOS = {
    "S1_stationary": {"omega": 0.0, "wall_target": False, "bunch_start": False,
                       "wall_start": False, "big_offset": False},
    "S2_slow":       {"omega": 0.05, "wall_target": False, "bunch_start": False,
                       "wall_start": False, "big_offset": False},
    "S3_fast":       {"omega": 0.30, "wall_target": False, "bunch_start": False,
                       "wall_start": False, "big_offset": False},
    "S4_wall_tgt":   {"omega": 0.12, "wall_target": True,  "bunch_start": False,
                       "wall_start": False, "big_offset": False},
    "S5_bunched":    {"omega": 0.10, "wall_target": False, "bunch_start": True,
                       "wall_start": False, "big_offset": False},
    "S6_wall_start": {"omega": 0.05, "wall_target": False, "bunch_start": False,
                       "wall_start": True,  "big_offset": False},
    "S7_big_offset": {"omega": 0.10, "wall_target": False, "bunch_start": False,
                       "wall_start": False, "big_offset": True},
}

FORMATIONS = ["v", "encircle", "trailing_diamond"]
K_ATTRACTS = [1.2, 1.8, 2.5]
ALPHAS = [0.35, 0.55, 0.75]
SEPARATIONS = [1.5, 2.0, 2.5]
SEEDS = [0, 1, 2]


def target_path(scn: dict, t: float) -> tuple[np.ndarray, float]:
    if scn["omega"] == 0.0:
        return np.array([0.0, 0.0, 5.0]), 0.0
    if scn["wall_target"]:
        # Target loops near east wall at x=10
        R = 2.5
        return np.array([10.0 + R * np.cos(scn["omega"] * t),
                          R * np.sin(scn["omega"] * t), 5.0]), 0.0
    a = 7.0
    om = scn["omega"]
    s, c = np.sin(om * t), np.cos(om * t)
    denom = 1 + s*s
    return np.array([a*c/denom, a*s*c/denom, 5.0]), 0.0


def init_team(scn: dict, seed: int) -> dict:
    rng = np.random.default_rng(seed)
    n = 4
    if scn["bunch_start"]:
        # All 4 chasers within 0.8m
        return {i: np.array([0.5 + rng.normal(0, 0.2),
                              0.5 + rng.normal(0, 0.2),
                              5.0]) for i in range(n)}
    if scn["wall_start"]:
        # All near south-east wall
        return {i: np.array([11.5 + rng.normal(0, 0.3),
                              -10.5 + rng.normal(0, 0.3),
                              5.0]) for i in range(n)}
    if scn["big_offset"]:
        # Across arena
        return {0: np.array([-12, -12, 5]),
                1: np.array([-12,  12, 5]),
                2: np.array([ 12, -12, 5]),
                3: np.array([ 12,  12, 5])}
    return {i: np.array([3*np.cos(2*np.pi*i/n) + rng.normal(0, 0.3),
                          3*np.sin(2*np.pi*i/n) + rng.normal(0, 0.3),
                          5.0]) for i in range(n)}


def simulate(scn_name: str, scn: dict, formation: str,
              k_attract: float, alpha: float, separation: float,
              seed: int, cfg: dict) -> dict:
    team_a = init_team(scn, seed)
    team_a_vel = {k: np.zeros(3) for k in team_a}
    prev_vel = {k: np.zeros(3) for k in team_a}
    apf = APFGoal(k_attract=k_attract, goal_region_m=0.8)
    orca_radius = max(0.5, separation / 2.0)
    members = sorted(team_a.keys())

    slot_errs, min_pairs, jerk_vals = [], [], []
    settle_t = None
    settle_start = None
    escape_count = 0
    floor_count = 0
    violation_count = 0
    catch_t = None

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        tgt, tyaw = target_path(scn, t)
        for idx, mid in enumerate(members):
            pos, vel = team_a[mid], team_a_vel[mid]
            goal = slot_position(formation, mid, tgt, tyaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(members))
            slot_d = float(np.linalg.norm(goal - pos))
            scale = min(2.5, 1.0 + 0.15 * slot_d)
            attract = apf.force(pos, goal) * scale
            neighbors = [{"id": k, "pos": team_a[k], "vel": team_a_vel[k],
                          "sigma_pos": 0.1, "last_ts": t}
                         for k in members if k != mid]
            wall = wall_repulse_vel(pos, x_max=ARENA, y_max=ARENA,
                                     z_min=1.0, z_max=12.0,
                                     buffer_m=3.0, k_push=4.0)
            pref = attract + wall
            safe = orca_3d(pos, vel, neighbors, pref, tau=2.0,
                           radius=orca_radius, max_speed=5.0,
                           asymmetry_deg=5.0, my_id=mid)
            safe = (1 - alpha) * vel + alpha * safe
            team_a_vel[mid] = safe
            jerk_vals.append(float(np.linalg.norm(safe - prev_vel[mid])))
            prev_vel[mid] = safe.copy()
        for mid in members:
            team_a[mid] = team_a[mid] + team_a_vel[mid] * DT
            p = team_a[mid]
            if abs(p[0]) > ARENA or abs(p[1]) > ARENA:
                escape_count += 1
            if p[2] < 1.0:
                floor_count += 1

        errs = []
        for idx, mid in enumerate(members):
            slot = slot_position(formation, mid, tgt, tyaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(members))
            errs.append(np.linalg.norm(team_a[mid] - slot))
        mean_err = float(np.mean(errs))
        slot_errs.append(mean_err)

        pair_dists = [float(np.linalg.norm(team_a[a] - team_a[b]))
                       for a, b in itertools.combinations(members, 2)]
        min_d = min(pair_dists) if pair_dists else 1.0
        min_pairs.append(min_d)
        if min_d < separation:
            violation_count += 1

        if mean_err < 1.5:
            if settle_start is None:
                settle_start = t
            elif t - settle_start > 2.0 and settle_t is None:
                settle_t = settle_start
        else:
            settle_start = None

        if catch_t is None:
            for mid in members:
                if np.linalg.norm(team_a[mid] - tgt) < 2.0:
                    catch_t = t
                    break

    return {
        "scenario": scn_name,
        "formation": formation,
        "k_attract": k_attract,
        "alpha": alpha,
        "separation": separation,
        "seed": seed,
        "slot_err_final": float(np.mean(slot_errs[-int(3/DT):])),
        "slot_err_mean": float(np.mean(slot_errs[len(slot_errs)//3:])),
        "min_pair": float(np.min(min_pairs)),
        "violation_pct": 100.0 * violation_count / len(min_pairs),
        "escape_count": escape_count,
        "floor_count": floor_count,
        "settle_s": settle_t if settle_t is not None else SIM_DURATION,
        "catch_s": catch_t if catch_t is not None else SIM_DURATION,
        "jerk": float(np.mean(jerk_vals)),
        "max_pair_excess": float(np.max(min_pairs) - separation),
    }


def score(r: dict) -> float:
    """Composite. Lower = better."""
    return (r["slot_err_mean"]
            + 0.1 * r["violation_pct"]
            + 0.01 * r["escape_count"]
            + 0.01 * r["floor_count"]
            + 0.03 * r["settle_s"]
            + 0.02 * r["catch_s"]
            + 1.5 * r["jerk"])


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo / "configs/swarm.yaml").read_text())
    docs = repo / "docs"

    combos = list(itertools.product(SCENARIOS.items(), FORMATIONS, K_ATTRACTS,
                                     ALPHAS, SEPARATIONS, SEEDS))
    print(f"fine-tune sweep: {len(combos)} sims")
    t0 = time.time()
    runs = []
    for i, ((scn_name, scn), form, k, a, sep, seed) in enumerate(combos):
        r = simulate(scn_name, scn, form, k, a, sep, seed, cfg)
        r["score"] = score(r)
        runs.append(r)
        if (i + 1) % 200 == 0:
            print(f"  {i+1}/{len(combos)}  elapsed {time.time()-t0:.0f}s")
    print(f"\n  total {len(runs)} in {time.time()-t0:.1f}s")

    # ─── per-scenario best ───
    per_scn = {}
    for r in runs:
        per_scn.setdefault(r["scenario"], []).append(r)
    scn_best = {n: min(rs, key=lambda x: x["score"]) for n, rs in per_scn.items()}

    # ─── global best (averaged over scenarios) ───
    by_config = {}
    for r in runs:
        key = (r["formation"], r["k_attract"], r["alpha"], r["separation"])
        by_config.setdefault(key, []).append(r)
    config_summary = []
    for (f, k, a, sep), rs in by_config.items():
        # Per-config: avg score across scenarios
        avg_score = float(np.mean([r["score"] for r in rs]))
        worst_case = float(np.max([r["score"] for r in rs]))
        avg_settle = float(np.mean([r["settle_s"] for r in rs]))
        avg_violations = float(np.mean([r["violation_pct"] for r in rs]))
        config_summary.append({
            "formation": f, "k_attract": k, "alpha": a, "separation": sep,
            "avg_score": avg_score, "worst_score": worst_case,
            "avg_settle": avg_settle, "avg_violations": avg_violations,
            "n_runs": len(rs),
        })
    config_summary.sort(key=lambda x: x["avg_score"])

    # robust score = worst-case score (minimize worst)
    by_robust = sorted(config_summary, key=lambda x: x["worst_score"])

    # ─── write docs ───
    md = docs / "FINE_TUNE_REPORT.md"
    with md.open("w") as f:
        f.write("# OtoSwarm — Fine-Tune Report\n\n")
        f.write(f"Sims: {len(runs)} ({len(SCENARIOS)} scenarios × "
                f"{len(FORMATIONS)} formations × {len(K_ATTRACTS)} k_attract × "
                f"{len(ALPHAS)} alpha × {len(SEPARATIONS)} separations × "
                f"{len(SEEDS)} seeds)\n\n")
        f.write(f"Wall time: {time.time()-t0:.1f}s\n\n")

        f.write("## Scenarios tested\n\n")
        for n, s in SCENARIOS.items():
            f.write(f"- **{n}** — {s}\n")

        f.write("\n## Best per scenario (failure-mode tuning)\n\n")
        f.write("| Scenario | Formation | k_atr | α | sep | Score | Slot | MinPair | Settle | Escapes | Floor |\n")
        f.write("|---|---|---|---|---|---|---|---|---|---|---|\n")
        for n, r in scn_best.items():
            f.write(f"| {n} | {r['formation']} | {r['k_attract']} | {r['alpha']} | "
                    f"{r['separation']} | {r['score']:.2f} | {r['slot_err_mean']:.2f} | "
                    f"{r['min_pair']:.2f} | {r['settle_s']:.1f}s | "
                    f"{r['escape_count']} | {r['floor_count']} |\n")

        f.write("\n## Top 10 configs (avg score across all scenarios)\n\n")
        f.write("| Rank | Formation | k_attract | α | separation | Avg | Worst | Avg violations |\n")
        f.write("|---|---|---|---|---|---|---|---|\n")
        for i, c in enumerate(config_summary[:10]):
            f.write(f"| {i+1} | {c['formation']} | {c['k_attract']} | {c['alpha']} | "
                    f"{c['separation']} | {c['avg_score']:.2f} | "
                    f"{c['worst_score']:.2f} | {c['avg_violations']:.1f}% |\n")

        f.write("\n## Top 10 by worst-case (robust optimization)\n\n")
        f.write("Best worst-case performance — works in adversarial scenarios.\n\n")
        f.write("| Rank | Formation | k_attract | α | separation | Worst | Avg |\n")
        f.write("|---|---|---|---|---|---|---|\n")
        for i, c in enumerate(by_robust[:10]):
            f.write(f"| {i+1} | {c['formation']} | {c['k_attract']} | {c['alpha']} | "
                    f"{c['separation']} | {c['worst_score']:.2f} | {c['avg_score']:.2f} |\n")

        f.write("\n## Parameter sensitivity\n\n")
        for param, vals in [("k_attract", K_ATTRACTS), ("alpha", ALPHAS), ("separation", SEPARATIONS)]:
            f.write(f"\n### {param}\n\n| value | avg score |\n|---|---|\n")
            for v in vals:
                sub = [r for r in runs if r[param] == v]
                avg = float(np.mean([r["score"] for r in sub]))
                f.write(f"| {v} | {avg:.2f} |\n")

        f.write("\n### formation\n\n| formation | avg score |\n|---|---|\n")
        for fm in FORMATIONS:
            sub = [r for r in runs if r["formation"] == fm]
            avg = float(np.mean([r["score"] for r in sub]))
            f.write(f"| {fm} | {avg:.2f} |\n")

        # Recommendation
        best = config_summary[0]
        f.write("\n## Recommended global defaults\n\n")
        f.write(f"- **Formation:** `{best['formation']}`\n")
        f.write(f"- **k_attract:** {best['k_attract']}\n")
        f.write(f"- **alpha (smoothness):** {best['alpha']}\n")
        f.write(f"- **min_separation_m:** {best['separation']}\n")
        f.write(f"- Avg score: {best['avg_score']:.2f}, worst-case: {best['worst_score']:.2f}\n")
        f.write(f"- Avg settle: {best['avg_settle']:.1f}s\n")
        f.write(f"- Avg violations: {best['avg_violations']:.1f}%\n\n")

        robust = by_robust[0]
        f.write(f"## Robust (worst-case minimized) defaults\n\n")
        f.write(f"- **Formation:** `{robust['formation']}`\n")
        f.write(f"- **k_attract:** {robust['k_attract']}\n")
        f.write(f"- **alpha:** {robust['alpha']}\n")
        f.write(f"- **min_separation_m:** {robust['separation']}\n")
        f.write(f"- Worst score: {robust['worst_score']:.2f}\n\n")

        f.write(f"_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    (docs / "fine_tune_raw.json").write_text(json.dumps(runs, indent=2))

    print(f"\n=== saved {md.name} ===\n")
    print("=== TOP 5 configs (averaged) ===")
    for c in config_summary[:5]:
        print(f"  {c['formation']:<18} k={c['k_attract']} α={c['alpha']} sep={c['separation']} "
              f"→ avg={c['avg_score']:.2f} worst={c['worst_score']:.2f}")
    print("\n=== TOP 3 ROBUST configs (worst-case minimum) ===")
    for c in by_robust[:3]:
        print(f"  {c['formation']:<18} k={c['k_attract']} α={c['alpha']} sep={c['separation']} "
              f"→ worst={c['worst_score']:.2f} avg={c['avg_score']:.2f}")
    print("\n=== Per-scenario winners ===")
    for n, r in scn_best.items():
        print(f"  {n:<14} → {r['formation']}/{r['k_attract']}/{r['alpha']}/{r['separation']} "
              f"score={r['score']:.2f}")


if __name__ == "__main__":
    main()
