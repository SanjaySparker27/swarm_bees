"""Robustness sweep — stress tests.

Three scenarios:
  1. DROPOUT: drone N goes offline at t=10s. How does formation recover?
  2. BYZANTINE: drone N broadcasts spoofed pose. How fast filter rejects?
  3. PACKET LOSS: random packet drop %. Formation degradation curve.
"""
from __future__ import annotations
import itertools
import json
import random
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
from otoswarm.core.byzantine_stream import StreamingByzantineFilter


SIM_DURATION = 30.0
DT = 0.05
ARENA = 14.0


def patrol_figure8(t: float, omega: float = 0.1) -> tuple[np.ndarray, float]:
    a = 7.0
    s, c = np.sin(omega * t), np.cos(omega * t)
    denom = 1 + s*s
    return np.array([a*c/denom, a*s*c/denom, 5.0]), 0.0


def base_sim_step(team_a: dict, team_a_vel: dict, target_pos, target_yaw,
                  formation: str, cfg: dict, k_attract: float,
                  drop_set: set = None, comm_loss: float = 0.0,
                  rng=None):
    """One step of base sim. Returns updated positions."""
    drop_set = drop_set or set()
    members = sorted([m for m in team_a if m not in drop_set])
    apf = APFGoal(k_attract=k_attract, goal_region_m=0.8)
    flock = AdaptiveFlocker(k_sep=0.8, k_align=0.2, k_coh=0.0, tau_s=0.5)

    new = {}
    for idx, mid in enumerate(members):
        pos, vel = team_a[mid], team_a_vel[mid]
        goal = slot_position(formation, mid, target_pos, target_yaw,
                              cfg["formation"], member_index=idx,
                              total_members=len(members))
        # Comm loss: peer poses with prob (1 - loss) only
        visible = [k for k in members if k != mid and (rng is None or rng.random() > comm_loss)]
        neighbors = [{"id": k, "pos": team_a[k], "vel": team_a_vel[k],
                      "sigma_pos": 0.1, "last_ts": time.time()}
                     for k in visible]
        attract = apf.force(pos, goal)
        flock_acc = flock.cmd(pos, vel, neighbors)
        wall = wall_repulse_vel(pos, x_max=ARENA, y_max=ARENA, buffer_m=3.0, k_push=3.0)
        pref = attract + flock_acc + wall
        safe = orca_3d(pos, vel, neighbors, pref, tau=2.0, radius=0.6,
                       max_speed=2.5, asymmetry_deg=5.0, my_id=mid)
        safe = 0.6 * vel + 0.4 * safe
        new[mid] = pos + safe * DT
        team_a_vel[mid] = safe
    # Frozen drones
    for mid in drop_set:
        new[mid] = team_a[mid]  # stay put
    team_a.update(new)


def scenario_dropout(formation: str, n_chasers: int, drop_at_s: float,
                     drop_id: int, seed: int, cfg: dict) -> dict:
    rng = np.random.default_rng(seed)
    team_a = {i: np.array([3 * np.cos(2 * np.pi * i / n_chasers),
                            3 * np.sin(2 * np.pi * i / n_chasers),
                            5.0]) for i in range(n_chasers)}
    team_a_vel = {k: np.zeros(3) for k in team_a}

    slot_errs_before, slot_errs_after = [], []
    drop_set = set()

    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        target_pos, target_yaw = patrol_figure8(t)
        if t >= drop_at_s and drop_id not in drop_set:
            drop_set.add(drop_id)
        base_sim_step(team_a, team_a_vel, target_pos, target_yaw,
                      formation, cfg, k_attract=1.5, drop_set=drop_set, rng=rng)

        active = [m for m in team_a if m not in drop_set]
        errs = []
        for idx, mid in enumerate(active):
            slot = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(active))
            errs.append(np.linalg.norm(team_a[mid] - slot))
        mean_err = float(np.mean(errs)) if errs else 0
        if t < drop_at_s:
            slot_errs_before.append(mean_err)
        else:
            slot_errs_after.append(mean_err)

    # Recovery: time after drop for err to settle back within 1.5x pre-drop avg
    pre = float(np.mean(slot_errs_before[-20:])) if slot_errs_before else 1.0
    recovery_t = None
    for i, e in enumerate(slot_errs_after):
        if e < pre * 1.5:
            # Check held for 2s
            window = slot_errs_after[i:i + int(2/DT)]
            if all(x < pre * 1.5 for x in window):
                recovery_t = i * DT
                break
    return {
        "scenario": "dropout",
        "formation": formation,
        "n_chasers": n_chasers,
        "drop_id": drop_id,
        "seed": seed,
        "pre_err": pre,
        "post_err": float(np.mean(slot_errs_after[-20:])) if slot_errs_after else 0,
        "recovery_s": recovery_t if recovery_t is not None else SIM_DURATION - drop_at_s,
    }


def scenario_byzantine(n_chasers: int, spoof_id: int, spoof_offset: float,
                       seed: int) -> dict:
    """How fast does streaming Byzantine filter reject the spoofed pose?"""
    rng = np.random.default_rng(seed)
    filt = StreamingByzantineFilter(window=7, sigma=3.0, min_peers=3)
    # Warm up with honest poses
    for tick in range(10):
        for pid in range(n_chasers):
            honest = rng.normal(0, 0.1, 4)
            filt.update(pid, honest)
    # Now inject spoof
    spoofed = np.array([spoof_offset, spoof_offset, 5.0, 0.0])
    detect_tick = None
    for tick in range(50):
        ok = filt.is_consistent(spoof_id, spoofed)
        # Other peers continue normal
        for pid in range(n_chasers):
            if pid != spoof_id:
                filt.update(pid, rng.normal(0, 0.1, 4))
        if not ok and detect_tick is None:
            detect_tick = tick
            break
    return {
        "scenario": "byzantine",
        "n_chasers": n_chasers,
        "spoof_offset_m": spoof_offset,
        "seed": seed,
        "detect_tick": detect_tick,
        "detected": detect_tick is not None,
        "detect_ms": detect_tick * 40 if detect_tick is not None else None,
    }


def scenario_comm_loss(formation: str, loss_pct: float, seed: int, cfg: dict) -> dict:
    rng = np.random.default_rng(seed)
    n = 4
    team_a = {i: np.array([3 * np.cos(2 * np.pi * i / n),
                            3 * np.sin(2 * np.pi * i / n),
                            5.0]) for i in range(n)}
    team_a_vel = {k: np.zeros(3) for k in team_a}
    slot_errs = []
    for step in range(int(SIM_DURATION / DT)):
        t = step * DT
        target_pos, target_yaw = patrol_figure8(t)
        base_sim_step(team_a, team_a_vel, target_pos, target_yaw,
                      formation, cfg, k_attract=1.5,
                      comm_loss=loss_pct, rng=rng)
        errs = []
        for idx, mid in enumerate(sorted(team_a)):
            slot = slot_position(formation, mid, target_pos, target_yaw,
                                  cfg["formation"], member_index=idx,
                                  total_members=n)
            errs.append(np.linalg.norm(team_a[mid] - slot))
        slot_errs.append(float(np.mean(errs)))
    return {
        "scenario": "comm_loss",
        "formation": formation,
        "loss_pct": loss_pct,
        "seed": seed,
        "mean_err": float(np.mean(slot_errs[len(slot_errs)//3:])),
    }


def main():
    repo = Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((repo / "configs/swarm.yaml").read_text())
    docs = repo / "docs"

    formations = ["v", "encircle", "line"]
    seeds = [0, 1, 2]

    # ─── A. DROPOUT ───
    print("[1/3] dropout scenario...")
    dropout_runs = []
    for f, n, drop_id, sd in itertools.product(formations, [4, 6], [0, 1, 2], seeds):
        if drop_id >= n: continue
        m = scenario_dropout(f, n, drop_at_s=10.0, drop_id=drop_id, seed=sd, cfg=cfg)
        dropout_runs.append(m)

    # ─── B. BYZANTINE ───
    print("[2/3] byzantine scenario...")
    byz_runs = []
    for n, offset, sd in itertools.product([4, 6, 8], [2.0, 5.0, 10.0, 20.0], seeds):
        m = scenario_byzantine(n, spoof_id=0, spoof_offset=offset, seed=sd)
        byz_runs.append(m)

    # ─── C. COMM LOSS ───
    print("[3/3] comm loss scenario...")
    loss_runs = []
    for f, loss, sd in itertools.product(formations, [0.0, 0.1, 0.3, 0.5, 0.7], seeds):
        m = scenario_comm_loss(f, loss, sd, cfg)
        loss_runs.append(m)

    # ─── AGGREGATE ───
    dropout_by_form = {}
    for r in dropout_runs:
        dropout_by_form.setdefault(r["formation"], []).append(r)

    byz_by_offset = {}
    for r in byz_runs:
        byz_by_offset.setdefault(r["spoof_offset_m"], []).append(r)

    loss_by_form_and_loss = {}
    for r in loss_runs:
        loss_by_form_and_loss.setdefault((r["formation"], r["loss_pct"]), []).append(r)

    # ─── WRITE MARKDOWN ───
    md = docs / "ROBUSTNESS_RESULTS.md"
    with md.open("w") as f:
        f.write("# OtoSwarm — Robustness Results\n\n")
        f.write("Stress tests: drone dropout, Byzantine spoofing, comm packet loss.\n\n")

        f.write("## A. Dropout — drone disabled at t=10s\n\n")
        f.write("How fast does formation recover (within 1.5× pre-drop error)?\n\n")
        f.write("| Formation | Mean recovery (s) | Pre-drop err (m) | Post-drop err (m) |\n")
        f.write("|---|---|---|---|\n")
        for form, rs in dropout_by_form.items():
            rec = float(np.mean([r["recovery_s"] for r in rs]))
            pre = float(np.mean([r["pre_err"] for r in rs]))
            post = float(np.mean([r["post_err"] for r in rs]))
            f.write(f"| {form} | {rec:.1f} | {pre:.2f} | {post:.2f} |\n")
        best_drop = min(dropout_by_form.items(),
                        key=lambda x: np.mean([r["recovery_s"] for r in x[1]]))
        f.write(f"\n**Best dropout-resilient:** `{best_drop[0]}`\n\n")

        f.write("## B. Byzantine spoof detection\n\n")
        f.write("Spoofed drone reports offset N meters. How fast does streaming filter reject?\n\n")
        f.write("| Spoof offset (m) | Detect rate | Mean detect time (ms) |\n")
        f.write("|---|---|---|\n")
        for offset, rs in sorted(byz_by_offset.items()):
            n_det = sum(1 for r in rs if r["detected"])
            rate = n_det / len(rs) * 100
            times = [r["detect_ms"] for r in rs if r["detect_ms"] is not None]
            avg_t = float(np.mean(times)) if times else float("nan")
            f.write(f"| {offset} | {rate:.0f}% | {avg_t:.0f} |\n")

        f.write("\n## C. Comm packet loss\n\n")
        f.write("Random packet drop %. Mean slot err over 30s sim.\n\n")
        f.write("| Formation | Loss 0% | 10% | 30% | 50% | 70% |\n")
        f.write("|---|---|---|---|---|---|\n")
        for form in formations:
            row = [form]
            for loss in [0.0, 0.1, 0.3, 0.5, 0.7]:
                rs = loss_by_form_and_loss.get((form, loss), [])
                err = float(np.mean([r["mean_err"] for r in rs])) if rs else 0
                row.append(f"{err:.2f}m")
            f.write("| " + " | ".join(row) + " |\n")

        f.write(f"\n_Generated: {time.strftime('%Y-%m-%d %H:%M:%S')}_\n")

    # JSON dump
    (docs / "robustness_raw.json").write_text(json.dumps({
        "dropout": dropout_runs,
        "byzantine": byz_runs,
        "comm_loss": loss_runs,
    }, indent=2))

    print(f"\n=== saved {md.name}, robustness_raw.json ===")

    # ─── PRINT TOP-LEVEL ───
    print("\n=== DROPOUT recovery (lower = better) ===")
    for form, rs in dropout_by_form.items():
        rec = float(np.mean([r["recovery_s"] for r in rs]))
        print(f"  {form:<10} → recovery {rec:.1f}s")

    print("\n=== BYZANTINE detection ===")
    for offset, rs in sorted(byz_by_offset.items()):
        times = [r["detect_ms"] for r in rs if r["detect_ms"] is not None]
        rate = sum(1 for r in rs if r["detected"]) / len(rs) * 100
        avg = float(np.mean(times)) if times else float("nan")
        print(f"  offset {offset}m → detected {rate:.0f}%, avg {avg:.0f}ms")

    print("\n=== COMM LOSS impact (slot err in m) ===")
    print(f"  {'form':<10} loss=0%  10%   30%   50%   70%")
    for form in formations:
        row = [form]
        for loss in [0.0, 0.1, 0.3, 0.5, 0.7]:
            rs = loss_by_form_and_loss.get((form, loss), [])
            err = float(np.mean([r["mean_err"] for r in rs])) if rs else 0
            row.append(f"{err:.2f}")
        print("  " + "  ".join(f"{x:>6}" for x in row))


if __name__ == "__main__":
    main()
