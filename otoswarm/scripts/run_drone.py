#!/usr/bin/env python3
"""Per-drone entrypoint — REAL PX4-attached flight.

Truth source = PX4 LOCAL_POSITION_NED (from gz physics via PX4 EKF).
Agent reads pose, computes desired vel (chase formation or patrol), sends
SET_POSITION_TARGET_LOCAL_NED to PX4 → gz drone moves.

Webui telemetry reflects ACTUAL gz position, not virtual sim.

Team A: 4 chasers, mesh Raft, chase Team B in trailing diamond.
Team B: 1 target, slow circle patrol at 5m alt.
Intel: B→A one-way only.
"""
from __future__ import annotations
import argparse, sys, time
from pathlib import Path
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from otoswarm.core.raft_node import RaftNode, RaftConfig
from otoswarm.core.byzantine_stream import StreamingByzantineFilter
from otoswarm.core.team import parse_teams, team_of
from otoswarm.motion.orca3d import orca_3d
from otoswarm.motion.flocking import AdaptiveFlocker
from otoswarm.motion.vasarhelyi_full import vasarhelyi_acc
from otoswarm.motion.apf import APFGoal
from otoswarm.motion.formation import slot_position
from otoswarm.motion.spline_planner import SplineFollower, clip_to_arena
from otoswarm.motion.shape_formation import get_shape_points
from otoswarm.core.swarm_choreographer import SwarmChoreographer
from otoswarm.motion.slot_assign import assign_slots
from otoswarm.motion.wall_repulse import wall_repulse_vel
from otoswarm.motion.patrol import get_patrol
from otoswarm.core import control_state
from otoswarm.core import sync_barrier
from otoswarm.core.swarm_lanes import Lane, LaneTracker, Gate
from otoswarm.core.trajectory_predictor import TargetPredictor, ShowClock
from otoswarm.sense.gz_pose_source import GzPoseSource
from otoswarm.px4.offboard import PX4Offboard
from otoswarm.px4.watchdog import OffboardWatchdog
from otoswarm.comms.transport import UDPMulticastTransport
from otoswarm.comms.intel_channel import IntelPublisher, IntelSubscriber
from otoswarm.comms.et_gate import EventTriggeredGate


WEBUI_GROUP = "239.10.10.100"
WEBUI_PORT = 5559

# Spawn poses must match run_sitl_5drones.sh
SPAWN_POSES_ENU = {
    0: (-3.0, -3.0, 0.0),
    1: (-3.0,  3.0, 0.0),
    2: ( 3.0, -3.0, 0.0),
    3: ( 3.0,  3.0, 0.0),
    4: ( 8.0,  0.0, 0.0),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, required=True)
    ap.add_argument("--config", type=str,
                    default=str(Path(__file__).resolve().parents[1] / "configs/swarm.yaml"))
    ap.add_argument("--target-pattern", type=str, default="patrol")
    ap.add_argument("--no-px4", action="store_true",
                    help="Skip PX4 (no flight; pose stays at spawn)")
    args = ap.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text())
    teams, intel_spec = parse_teams(cfg)
    my_team = team_of(args.id, teams)
    spec = teams[my_team]
    print(f"[d{args.id}|{my_team}] starting, role={spec.role}", flush=True)

    # Comms
    tx = UDPMulticastTransport(group=spec.multicast_group, port=spec.multicast_port)
    webui_tx = UDPMulticastTransport(group=WEBUI_GROUP, port=WEBUI_PORT)
    et = EventTriggeredGate(tx.publish,
                            max_silent_s=cfg["raft"]["et_gate"]["max_silent_ms"] / 1000.0,
                            delta_thresh=cfg["raft"]["et_gate"]["pos_thresh_m"])

    intel_pub = None
    intel_sub = None
    target_obs: dict | None = None
    if my_team == intel_spec.publisher_team:
        intel_pub = IntelPublisher(intel_spec.multicast_group, intel_spec.multicast_port, args.id)
    if my_team in intel_spec.subscriber_teams:
        intel_sub = IntelSubscriber(intel_spec.multicast_group, intel_spec.multicast_port)

    # Raft (skip if team is solo)
    raft_active = len(spec.members) > 1
    rcfg = RaftConfig(
        election_timeout_ms=tuple(cfg["raft"]["election_timeout_ms"]),
        heartbeat_ms=cfg["raft"]["heartbeat_ms"],
        pose_pos_thresh_m=cfg["raft"]["et_gate"]["pos_thresh_m"],
        pose_yaw_thresh_deg=cfg["raft"]["et_gate"]["yaw_thresh_deg"],
        max_silent_ms=cfg["raft"]["et_gate"]["max_silent_ms"],
    )
    raft = RaftNode(args.id, spec.members, rcfg,
                    lambda peer, m: tx.publish(f"raft/{peer}", m))
    byzfilter = StreamingByzantineFilter(window=cfg["byzantine"]["window_size"],
                                          sigma=cfg["byzantine"]["reject_sigma"])

    # SIMPLIFIED motion stack — slots structure spacing, ORCA prevents collision.
    # Disable flocking sep (was fighting APF). APF alone drives drone to slot.
    k_attract = 1.6 if my_team == "A" else 1.0   # iter_tune 7160-sim winner
    flock = AdaptiveFlocker(k_sep=0.0, k_align=0.0, k_coh=0.0,
                            tau_s=cfg["flocking"]["neighbor_decay_tau_s"])
    apf = APFGoal(k_attract=k_attract,
                   goal_region_m=0.8)

    # Vel smoothing EMA (kills jitter, keeps responsiveness)
    smoothed_vel = np.zeros(3)
    alpha_vel = 0.25   # iter_tune — even heavier smoothing wins for stability

    # PX4 connect
    px4: PX4Offboard | None = None
    watchdog: OffboardWatchdog | None = None
    spawn = np.array(SPAWN_POSES_ENU.get(args.id, (0, 0, 0)), dtype=np.float64)
    if not args.no_px4:
        px4 = PX4Offboard(args.id, max_vel=cfg["px4"]["offboard"]["max_vel_mps"])
        px4.set_spawn_world_enu(*spawn)
        try:
            px4.connect()
            px4.force_arm()
            px4.start()
            # Watchdog for all drones. Team A tight arena, Team B wider (no premature teleport)
            # Tighter: matches new wall_repulse (10m) + hard clamp (10m). Wider catch zone past clamp.
            arena_max = 10.5 if my_team == "A" else 15.0
            watchdog = OffboardWatchdog(px4, arena_max=arena_max)
            watchdog.start()
            print(f"[d{args.id}|{my_team}] PX4 OFFBOARD + watchdog started, spawn={spawn.tolist()}", flush=True)
        except Exception as e:
            print(f"[d{args.id}|{my_team}] PX4 FAIL: {e} — falling back to virtual", flush=True)
            px4 = None

    # Sync barrier — fires for both PX4 and virtual mode (else deadlock)
    ctrl_initial = control_state.read()
    if ctrl_initial.get("sync_takeoff", True):
        sync_barrier.signal_ready(args.id)
        all_ids = sorted(set(teams["A"].members) | set(teams["B"].members))
        print(f"[d{args.id}|{my_team}] BARRIER: waiting for {all_ids} ...", flush=True)
        ok = sync_barrier.wait_all_ready(all_ids, timeout_s=60.0)
        print(f"[d{args.id}|{my_team}] BARRIER released ok={ok}", flush=True)

    # gz ground-truth pose source — bypasses PX4 EKF drift
    gz_pose = GzPoseSource(args.id)

    def my_world_pos() -> np.ndarray:
        # Prefer gz ground truth; fall back to PX4 EKF
        gz_pose.update()
        if gz_pose.is_fresh():
            return gz_pose.position
        if px4 is not None and px4.last_state_ts > 0:
            return px4.position_world_enu
        return spawn.copy()

    def my_world_vel() -> np.ndarray:
        if gz_pose.is_fresh():
            return gz_pose.velocity
        if px4 is not None and px4.last_state_ts > 0:
            return px4.velocity_world_enu
        return np.zeros(3)

    def my_yaw() -> float:
        if gz_pose.is_fresh():
            return gz_pose.yaw
        if px4 is not None:
            return px4.yaw_rad
        return 0.0

    # Subscribe to peer poses (own team only) + freshness tracking
    peer_poses: dict[int, np.ndarray] = {}
    peer_last_seen: dict[int, float] = {}

    def on_peer_pose(payload: dict) -> None:
        pid = int(payload["id"])
        if pid == args.id or pid not in spec.members:
            return
        p = np.array(payload["pose"])
        if byzfilter.is_consistent(pid, p):
            peer_poses[pid] = p
            peer_last_seen[pid] = time.time()
            byzfilter.update(pid, p)

    tx.subscribe("pose", on_peer_pose)

    def _raw_send(peer_id: int, m: dict) -> None:
        tx.publish(f"raft/{peer_id}", m)

    tx.subscribe(f"raft/{args.id}",
                 lambda m: _route_raft(raft, m, _raw_send))

    def on_intel(msg: dict) -> None:
        nonlocal target_obs
        target_obs = msg

    if intel_sub is not None:
        intel_sub.on_intel(on_intel)

    # ─── main loop ───
    period = 1.0 / 25.0
    tick = 0
    last_status = time.time()
    last_ctrl_poll = 0.0
    track_session_id = 0  # bumps via /new_tracking → reset spline + predictor
    formation_type = cfg["formation"]["type"]
    patrol_name = args.target_pattern
    formation_cfg = cfg["formation"]
    team_a_sorted = sorted(teams["A"].members) if "A" in teams else []
    my_idx_in_team = team_a_sorted.index(args.id) if args.id in team_a_sorted else 0
    paused = False
    max_vel_override = cfg["px4"]["offboard"]["max_vel_mps"]
    min_separation = 1.5
    smoothness_alpha = 0.30
    patrol_omega = 0.12
    manual_goal: list | None = None
    # Skybrush-style: predictor + shared clock
    # Skybrush-style: predictor lookahead 2.5s (winner of 125-config sweep)
    predictor = TargetPredictor(lookahead_s=2.5)
    show_clock = ShowClock()
    # Spline follower — winner: horizon=8s, replan=0.3s, 0 escape/0 ground in sim
    spline = SplineFollower(replan_period=0.3, horizon=8.0, enforce_arena=True)
    # Deterministic central choreographer — same plan computed on every drone
    choreographer = SwarmChoreographer(lookahead_s=1.5, radius=4.0,
                                         z_base=4.0, z_stagger=1.5)

    # Routa-inspired lane state machine
    lane_tracker = LaneTracker(args.id)
    # Promote SPAWN → PREFLIGHT once PX4 connect or virtual mode active
    preflight_ev = {"px4_ok": px4 is not None, "gz_pose_fresh": False}
    lane_tracker.transition(Lane.PREFLIGHT, evidence=preflight_ev, reason="init")
    last_lane_check = 0.0
    # Wire lane_tracker into watchdog so recover events sync to Routa lanes
    try:
        if watchdog is not None:
            watchdog.lane_tracker = lane_tracker
    except (NameError, AttributeError):
        pass

    try:
        while True:
            t0 = time.time()
            # Poll shared control state at 2 Hz
            if t0 - last_ctrl_poll > 0.5:
                last_ctrl_poll = t0
                try:
                    ctrl = control_state.read()
                    formation_type = ctrl.get("formation", formation_type)
                    patrol_name = ctrl.get("patrol", patrol_name)
                    paused = bool(ctrl.get("paused", False))
                    max_vel_override = float(ctrl.get("max_vel_mps", max_vel_override))
                    min_separation = float(ctrl.get("min_separation_m", min_separation))
                    smoothness_alpha = float(ctrl.get("smoothness", smoothness_alpha))
                    manual_goal = ctrl.get("manual_goal")
                    # New tracking session bump → reset spline + predictor for fresh chase
                    new_sid = int(ctrl.get("track_session_id", 0))
                    if new_sid != track_session_id:
                        track_session_id = new_sid
                        spline.segment = None
                        spline.last_plan_t = -1e9
                        predictor._last_pos = None
                        predictor._last_vel = None
                        predictor._vel_filt[:] = 0
                        predictor._acc_filt[:] = 0
                        show_clock.reset()
                        if lane_tracker.lane in (Lane.RECOVER, Lane.FAILED):
                            lane_tracker.transition(Lane.CRUISE,
                                                     evidence={"new_track": True},
                                                     reason=f"new_track sid={new_sid}")
                        print(f"[d{args.id}] NEW TRACK sid={new_sid} — spline reset", flush=True)
                    # Live tunables
                    new_k = float(ctrl.get("k_attract", apf.k))
                    if abs(new_k - apf.k) > 0.01:
                        apf.k = new_k
                    new_la = float(ctrl.get("lookahead_s", predictor.lookahead_s))
                    if abs(new_la - predictor.lookahead_s) > 0.01:
                        predictor.lookahead_s = new_la
                    patrol_omega = float(ctrl.get("patrol_omega", patrol_omega))
                except Exception:
                    pass

            pos = my_world_pos()
            vel = my_world_vel()
            yaw = my_yaw()

            if raft_active:
                raft.step()
                raft.submit_pose(np.array([*pos, yaw]), 0.01)

            et.maybe_publish("pose", {"id": args.id, "pose": [*pos.tolist(), float(yaw)]},
                              key="pose")

            # Load gz truth EARLY so goal block (Hungarian) sees fresh peer pos
            gt_data = {}
            try:
                import json as _json
                from pathlib import Path as _Path
                gt_file = _Path("/tmp/otoswarm_gt.json")
                if gt_file.exists():
                    gt_data = _json.loads(gt_file.read_text()).get("drones", {})
            except Exception:
                pass

            # ─── motion goal ───
            if my_team == "B":
                fn = get_patrol(patrol_name)
                try:
                    if patrol_name in ("circle", "figure8", "line"):
                        goal, _yaw_unused = fn(t0, omega=patrol_omega)
                    else:
                        goal, _yaw_unused = fn(t0)
                except TypeError:
                    goal, _yaw_unused = fn(t0)
            else:
                # Live formation type from webui
                if manual_goal is not None:
                    goal = np.array(manual_goal[:3], dtype=np.float64)
                elif formation_type.startswith("text:") or formation_type.startswith("shape:"):
                    # Choreography — text/shape. Use Hungarian assignment so each
                    # drone goes to its NEAREST slot (no crossing paths).
                    pts = get_shape_points(formation_type, len(team_a_sorted), alt=5.0)
                    base = np.array([0.0, 0.0, 0.0])
                    if target_obs is not None and "pose" in target_obs:
                        base = np.array(target_obs["pose"][:3])
                        base[2] = 0.0
                    # World-frame slot positions w/ BIG altitude stagger per slot — 1.5m gap
                    world_pts = [np.array([base[0]+p[0], base[1]+p[1], p[2] + 1.5 * idx_s])
                                  for idx_s, p in enumerate(pts)]
                    # Build drone pos dict: prefer gz truth (always fresh) over stale UDP peers
                    all_pos = {args.id: pos}
                    for pid in team_a_sorted:
                        if pid == args.id:
                            continue
                        gz_p = gt_data.get(str(pid))
                        if gz_p:
                            all_pos[pid] = np.array(gz_p["pos"], dtype=np.float64)
                        elif pid in peer_poses:
                            all_pos[pid] = np.array(peer_poses[pid][:3])
                    # Deterministic Hungarian — every drone computes SAME assignment
                    # since all_pos populated from same gz truth across all agents
                    asg = assign_slots(all_pos, world_pts)
                    slot_idx = asg.get(args.id, my_idx_in_team)
                    goal = world_pts[slot_idx]
                elif target_obs is not None and "pose" in target_obs:
                    # ────────── DETERMINISTIC CHOREOGRAPHER ──────────
                    # Skybrush-style: every drone computes SAME plan from SAME
                    # gz truth. No coordination protocol needed — all agree by
                    # construction. Replaces Hungarian-per-drone chaos.
                    tp = np.array(target_obs["pose"][:3])
                    tv = np.array(target_obs.get("vel", [0, 0, 0])[:3])
                    predictor.update(tp, show_clock.now())  # keep predictor for legacy
                    # Build positions dict from gz truth (every drone sees same)
                    chor_positions = {args.id: pos}
                    for pid in team_a_sorted:
                        if pid == args.id:
                            continue
                        gz_p = gt_data.get(str(pid))
                        if gz_p:
                            chor_positions[pid] = np.array(gz_p["pos"], dtype=np.float64)
                        elif pid in peer_poses:
                            chor_positions[pid] = np.array(peer_poses[pid][:3])
                    # Map formation_type → choreographer formation key
                    chor_form = "encircle"
                    if formation_type in ("v", "line", "trail", "diamond"):
                        chor_form = formation_type
                    elif formation_type in ("encircle", "trailing_diamond"):
                        chor_form = "encircle"
                    plan = choreographer.plan(
                        my_id=args.id, team_ids=team_a_sorted,
                        drone_positions=chor_positions,
                        target_pos=tp, target_vel=tv,
                        formation=chor_form, t_now=show_clock.now(),
                    )
                    goal = np.array(plan["slot_pos"], dtype=np.float64)
                else:
                    goal = np.array([spawn[0], spawn[1], 5.0 + 0.7 * my_idx_in_team])

            # Use gz truth for neighbor positions when available (override stale peer broadcasts)
            now = time.time()
            gt_data = {}
            try:
                import json as _json
                from pathlib import Path as _Path
                gt_file = _Path("/tmp/otoswarm_gt.json")
                if gt_file.exists():
                    gt_data = _json.loads(gt_file.read_text()).get("drones", {})
            except Exception:
                pass
            neighbors = []
            for pid, p in peer_poses.items():
                # Drop stale peers (last UDP > 3s ago)
                if now - peer_last_seen.get(pid, 0) > 3.0:
                    continue
                # Prefer gz truth pose if available
                gz_p = gt_data.get(str(pid))
                if gz_p:
                    nb_pos = np.array(gz_p["pos"], dtype=np.float64)
                else:
                    nb_pos = np.array(p[:3])
                neighbors.append({"id": pid, "pos": nb_pos,
                                   "vel": np.zeros(3), "sigma_pos": 0.1,
                                   "last_ts": now})
            # Adaptive APF: aggressive when far, gentle when near
            slot_dist = float(np.linalg.norm(goal - pos))
            scale = min(4.0, 1.0 + 0.3 * slot_dist)
            attract = apf.force(pos, goal) * scale
            adaptive_alpha = min(0.85, smoothness_alpha + 0.05 * max(0, slot_dist - 2.0))

            # Full Vásárhelyi flocking — repulsion + alignment + viscous friction
            flock_acc = vasarhelyi_acc(pos, vel, neighbors,
                                         r_rep=min_separation,
                                         r_align=6.0,
                                         p_rep=3.5,
                                         p_align=0.4,
                                         p_visc=0.6,
                                         v_max=max_vel_override)

            # MUCH stronger + earlier wall repulse — drones were crashing into walls
            wall_push = wall_repulse_vel(pos, x_max=10.0, y_max=10.0,
                                          z_min=2.0, z_max=10.0,
                                          buffer_m=6.0, k_push=18.0)
            # Hard arena clamp — fire EARLY (10m, not 13m) since drones carry momentum
            ARENA_HARD = 10.0
            edge_dist = max(abs(pos[0]), abs(pos[1])) - 9.0  # 0 at 9m, +1 at 10m
            if abs(pos[0]) > ARENA_HARD or abs(pos[1]) > ARENA_HARD or pos[2] > 11.0:
                home_dir = -pos / (np.linalg.norm(pos) + 1e-6)
                pref_vel = home_dir * max_vel_override
                if lane_tracker.lane not in (Lane.RECOVER, Lane.FAILED):
                    lane_tracker.transition(Lane.RECOVER,
                                            evidence={"escaped": True, "pos": pos.tolist()},
                                            reason="hard arena clamp")
            else:
                pref_vel = attract + flock_acc + wall_push
                # Velocity cap near boundary — kill momentum before it carries past clamp
                if edge_dist > 0:  # within 1m of boundary
                    cap = max(0.8, max_vel_override * (1.0 - edge_dist))
                    s = float(np.linalg.norm(pref_vel))
                    if s > cap:
                        pref_vel = pref_vel * (cap / s)
            # If on ground while lane=MISSION, force RECOVER (lane↔ground sync)
            if pos[2] < 0.6 and lane_tracker.lane in (Lane.MISSION, Lane.CRUISE, Lane.TAKEOFF):
                lane_tracker.transition(Lane.RECOVER,
                                        evidence={"grounded": True, "z": float(pos[2])},
                                        reason="grounded mid-mission")
            # ────────── SKYBRUSH SPLINE FOLLOWER ──────────
            # When in MISSION + chaser + have a goal: plan jerk-limited quintic
            # spline (geofence baked in) and send POSITION setpoints to PX4
            # instead of fighting velocity commands. Winner of 125-config sweep.
            use_spline = (
                my_team == "A"
                and lane_tracker.lane == Lane.MISSION
                and goal is not None
                and px4 is not None
            )
            if use_spline:
                t_now = show_clock.now()
                safe_goal = clip_to_arena(goal, x_max=9.0, y_max=9.0,
                                           z_min=2.0, z_max=8.0)
                if spline.needs_replan(t_now):
                    spline.replan(t_now, pos, vel, safe_goal, np.zeros(3))
                sp_pos, sp_vel = spline.setpoint(t_now)
                # Send POSITION setpoint to PX4 (smooth, geofence-safe)
                # NED conversion: nx=enu_y-spawn_y, ny=enu_x-spawn_x, nz=spawn_z-enu_z
                sx, sy, sz = px4.spawn_world_enu
                ned_x = float(sp_pos[1] - sy)
                ned_y = float(sp_pos[0] - sx)
                ned_z = float(sz - sp_pos[2])
                px4.set_position_ned(ned_x, ned_y, ned_z)
                # Skip vel-based loop entirely — spline is authoritative
                safe_vel = sp_vel
            else:
                # Fall back to reactive vel path for CRUISE/TAKEOFF/RECOVER + target drone
                if px4 is not None:
                    px4.switch_to_velocity_mode()
            # ORCA radius = half min_separation (combined radius = full separation)
            orca_radius = max(0.5, min_separation / 2.0)
            if not use_spline:
                safe_vel = orca_3d(pos, vel, neighbors, pref_vel,
                                   tau=cfg["orca"]["time_horizon_s"],
                                   radius=orca_radius,
                                   max_speed=max_vel_override,
                                   asymmetry_deg=cfg["orca"]["asymmetry_inject_deg"],
                                   my_id=args.id)
                # Low-pass smoothing — use adaptive alpha
                a = max(0.05, min(1.0, adaptive_alpha))
                smoothed_vel = (1 - a) * smoothed_vel + a * safe_vel
                safe_vel = smoothed_vel

            # Pause override
            if paused:
                safe_vel = np.zeros(3)
                if px4 is not None:
                    px4.switch_to_velocity_mode()

            if px4 is not None and not use_spline:
                # send world ENU vel; PX4Offboard converts to NED
                px4.set_velocity_world_enu(*safe_vel)

            if intel_pub is not None:
                intel_pub.publish_location([*pos.tolist(), float(yaw)], safe_vel.tolist())

            # Routa-style lane state machine — evaluate transitions @ 1Hz
            if t0 - last_lane_check > 1.0:
                last_lane_check = t0
                alt = float(pos[2])
                vel_mag = float(np.linalg.norm(safe_vel))
                cur_lane = lane_tracker.lane
                need_rec, rec_ev = Gate.needs_recover(pos)
                if need_rec and cur_lane in (Lane.TAKEOFF, Lane.CRUISE, Lane.MISSION):
                    lane_tracker.transition(Lane.RECOVER, evidence=rec_ev, reason="wall/floor")
                elif cur_lane == Lane.PREFLIGHT:
                    armed = px4 is not None and px4.last_state_ts > 0
                    if armed:
                        lane_tracker.transition(Lane.ARMED, evidence={"armed": True}, reason="px4 ready")
                elif cur_lane == Lane.ARMED and alt > 0.5:
                    lane_tracker.transition(Lane.TAKEOFF, evidence={"alt": alt}, reason="liftoff")
                elif cur_lane == Lane.TAKEOFF:
                    ok, ev = Gate.takeoff_complete(alt, target_alt=3.0)
                    if ok:
                        lane_tracker.transition(Lane.CRUISE, evidence=ev, reason="alt reached")
                elif cur_lane == Lane.CRUISE and target_obs is not None:
                    lane_tracker.transition(Lane.MISSION, evidence={"intel": True}, reason="target visible")
                elif cur_lane == Lane.MISSION and target_obs is None:
                    lane_tracker.transition(Lane.CRUISE, evidence={"intel": False}, reason="intel lost")
                elif cur_lane == Lane.RECOVER and not need_rec and alt > 2.0:
                    lane_tracker.transition(Lane.CRUISE, evidence={"alt": alt}, reason="recovered")

            webui_tx.publish("telemetry", {
                "id": args.id,
                "team": my_team,
                "pose": [*pos.tolist(), float(yaw)],
                "vel": vel.tolist(),
                "goal": goal.tolist(),
                "cmd_vel": safe_vel.tolist(),
                "raft": {"role": raft.role.value, "term": raft.term,
                          "is_leader": raft.role.value == "leader"},
                "intel_known": target_obs is not None,
                "intel_target": (target_obs["pose"] if target_obs else None),
                "formation": formation_type,
                "px4_ok": (px4 is not None and px4.last_state_ts > 0),
                "lane": lane_tracker.lane.value,
                "lane_dwell_s": lane_tracker.dwell_seconds(),
                "tick": tick,
                "t": t0,
            })

            if (t0 - last_status) > 2.0:
                last_status = t0
                tgt = f"intel={[round(x,2) for x in target_obs['pose'][:3]]}" if target_obs else "intel=NONE"
                px4_state = "PX4✓" if (px4 and px4.last_state_ts > 0) else "PX4✗"
                print(f"[d{args.id}|{my_team}] {px4_state} pos={[round(x,2) for x in pos]} "
                      f"goal={[round(x,2) for x in goal]} "
                      f"role={raft.role.value} {tgt}", flush=True)
            tick += 1
            time.sleep(max(0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        print(f"[d{args.id}] stop", flush=True)
        if watchdog:
            watchdog.stop()
        if px4:
            px4.stop()
        tx.close()
        webui_tx.close()
        if intel_pub:
            intel_pub.close()
        if intel_sub:
            intel_sub.close()


def _route_raft(raft, msg, send_back):
    t = msg.get("type")
    if t == "request_vote":
        if raft.on_request_vote(msg):
            send_back(msg["candidate"], {"type": "vote_granted",
                                          "term": raft.term, "voter": raft.id})
    elif t == "vote_granted":
        raft.on_vote_granted(int(msg["voter"]))
    elif t == "heartbeat":
        raft.on_heartbeat(msg)
    elif t == "append_entries":
        raft.on_append_entries(msg)


if __name__ == "__main__":
    main()
