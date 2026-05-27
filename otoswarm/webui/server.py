#!/usr/bin/env python3
"""OtoSwarm MVP webui — Python Flask + UDP telemetry sink + gz MJPEG bridge.

Endpoints:
  GET  /                          → index.html (ThreeJS 3D scene)
  GET  /swarm.json                → all drone state {id, team, pose, vel, raft, intel}
  GET  /formation.json            → formation type, slots, errors
  GET  /intel.json                → latest Team B observation as known to Team A
  GET  /walls.json                → world geometry (parsed from swarm_yard.sdf)
  GET  /drone/<id>/cam.mjpg       → MJPEG stream proxied from gz image topic
  GET  /drone/<id>/snapshot.jpg   → one JPEG frame
"""
from __future__ import annotations
import json, socket, struct, sys, threading, time, io
from pathlib import Path
# Ensure repo root on sys.path so 'otoswarm.*' imports work when run as module
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from flask import Flask, Response, send_from_directory, jsonify, request
from otoswarm.core import control_state

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

WEBUI_GROUP = "239.10.10.100"
WEBUI_PORT = 5559
INTEL_GROUP = "239.10.10.30"
INTEL_PORT = 5557

ROOT = Path(__file__).resolve().parent
STATIC = ROOT / "static"

app = Flask(__name__, static_folder=str(STATIC), static_url_path="/static")

@app.after_request
def _no_cache(resp):
    """Prevent browser caching — every reload sees fresh code + telemetry."""
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    resp.headers["Expires"] = "0"
    return resp

# ─── shared state ───
state_lock = threading.Lock()
drones: dict[int, dict] = {}       # id -> latest telemetry
intel_latest: dict | None = None
walls = []   # populated on startup

# ─── UDP telemetry listener ───
def _make_mc_socket(group: str, port: int) -> socket.socket:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    s.bind(("", port))
    mreq = struct.pack("4sl", socket.inet_aton(group), socket.INADDR_ANY)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    return s


def telemetry_loop():
    s = _make_mc_socket(WEBUI_GROUP, WEBUI_PORT)
    while True:
        try:
            data, _ = s.recvfrom(65536)
            msg = json.loads(data.decode("utf-8"))
            topic = msg.get("topic", "telemetry")
            # Track msg rate per topic
            with _msg_lock:
                _msg_window.setdefault(topic, []).append(time.time())
            if topic != "telemetry":
                continue
            p = msg["payload"]
            did = int(p["id"])
            with state_lock:
                drones[did] = p
                # Trajectory buffer
                buf = _traj_buf.setdefault(did, [])
                buf.append({"t": p.get("t", time.time()),
                            "pos": p["pose"][:3],
                            "vel": p.get("vel", [0, 0, 0])})
                if len(buf) > _TRAJ_MAX:
                    del buf[:len(buf) - _TRAJ_MAX]
                # Slot err from intel target
                if p.get("team") == "A" and intel_latest and "pose" in intel_latest:
                    import math
                    tp = intel_latest["pose"][:3]
                    pp = p["pose"][:3]
                    d_to_tgt = math.sqrt(sum((tp[i]-pp[i])**2 for i in range(3)))
                    eb = _err_buf.setdefault(did, [])
                    eb.append({"t": p.get("t", time.time()), "err": d_to_tgt})
                    if len(eb) > _ERR_MAX:
                        del eb[:len(eb) - _ERR_MAX]
            # Replay record if active
            if _recorder is not None:
                _recorder.write({"topic": "telemetry", "payload": p, "t": time.time()})
        except Exception:
            continue


def intel_loop():
    global intel_latest
    s = _make_mc_socket(INTEL_GROUP, INTEL_PORT)
    while True:
        try:
            data, _ = s.recvfrom(65536)
            msg = json.loads(data.decode("utf-8"))
            with state_lock:
                intel_latest = msg
        except Exception:
            continue


# ─── world geometry from SDF ───
def parse_world_walls(sdf_path: Path) -> list[dict]:
    """Cheap SDF parser — just pull static box models w/ pose+size."""
    out = []
    text = sdf_path.read_text() if sdf_path.exists() else ""
    import re
    pattern = re.compile(
        r'<model name=["\']([^"\']+)["\']><static>true</static><pose>([^<]+)</pose>'
        r'.*?<(?:box|cylinder)>(.*?)</(?:box|cylinder)>',
        re.DOTALL)
    for m in pattern.finditer(text):
        name = m.group(1)
        pose = [float(x) for x in m.group(2).split()]
        body = m.group(3)
        size = [1, 1, 1]
        rad = None
        ln = None
        sz_m = re.search(r'<size>([^<]+)</size>', body)
        if sz_m:
            size = [float(x) for x in sz_m.group(1).split()]
        rm = re.search(r'<radius>([^<]+)</radius>', body)
        lm = re.search(r'<length>([^<]+)</length>', body)
        if rm:
            rad = float(rm.group(1))
        if lm:
            ln = float(lm.group(1))
        out.append({"name": name, "pose": pose, "size": size,
                     "radius": rad, "length": ln})
    return out


# ─── gz camera MJPEG bridge ───
def gz_image_topic(drone_id: int) -> str:
    return f"/world/swarm_yard/model/x500_mono_cam_{drone_id}/link/camera_link/sensor/camera/image"


def mjpeg_stream(drone_id: int):
    """Stream MJPEG from gz_image_bridge file output.

    Cache last good frame so MJPEG never falls back to "no feed" when frame
    file unchanged between reads. Only show placeholder if file genuinely absent.
    """
    cam_path = Path(f"/tmp/otoswarm_cam_{drone_id}.jpg")
    last_mtime = 0.0
    last_good_jpg: bytes | None = None
    while True:
        jpg = last_good_jpg
        try:
            if cam_path.exists():
                mtime = cam_path.stat().st_mtime
                if mtime != last_mtime:
                    data = cam_path.read_bytes()
                    if len(data) > 100:
                        jpg = data
                        last_good_jpg = data
                        last_mtime = mtime
        except Exception:
            pass
        if jpg is None or len(jpg) < 100:
            jpg = _placeholder_jpeg(drone_id)
        yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
        time.sleep(0.066)


def _placeholder_jpeg(drone_id: int) -> bytes:
    """Tiny dark grey JPEG — used when gz feed unavailable. Minimal: no big banner."""
    if cv2 is None or np is None:
        return (b'\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00'
                b'\x01\x00\x00\xff\xdb\x00C\x00' + b'\x08' * 64 + b'\xff\xd9')
    img = np.full((180, 240, 3), 28, dtype=np.uint8)   # dark grey background
    cv2.putText(img, "no feed", (75, 95),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (90, 90, 90), 1)
    _, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return buf.tobytes()


# ─── routes ───
@app.route("/")
def index():
    return send_from_directory(str(STATIC), "index.html")


def _quat_to_yaw(q):
    # q = [w, x, y, z]
    import math
    w, x, y, z = q
    siny = 2 * (w*z + x*y)
    cosy = 1 - 2 * (y*y + z*z)
    return math.atan2(siny, cosy)


def _load_gz_truth():
    """Load latest gz ground truth poses. Returns dict[id] -> {pos, yaw}."""
    p = Path("/tmp/otoswarm_gt.json")
    if not p.exists():
        return {}
    try:
        data = json.loads(p.read_text())
        out = {}
        for did, gt in data.get("drones", {}).items():
            out[int(did)] = {
                "pos": gt["pos"],
                "yaw": _quat_to_yaw(gt["quat"]),
                "t": gt.get("t", 0),
            }
        return out
    except Exception:
        return {}


@app.route("/swarm.json")
def swarm_json():
    """Merge agent telemetry with gz ground truth poses.

    Agent telemetry has PX4 LOCAL_POSITION_NED + spawn offset, which DRIFTS
    badly without GPS lock. gz ground truth = physics-real position.
    Use gz pos when available, fall back to agent pos.
    """
    gt = _load_gz_truth()
    with state_lock:
        merged = {}
        for did, d in drones.items():
            entry = dict(d)
            if did in gt:
                entry["pose"] = list(gt[did]["pos"]) + [gt[did]["yaw"]]
                entry["pose_source"] = "gz"
            else:
                entry["pose_source"] = "agent"
            merged[did] = entry
        return jsonify({
            "drones": merged,
            "t": time.time(),
            "team_a_ids": [i for i, d in merged.items() if d.get("team") == "A"],
            "team_b_ids": [i for i, d in merged.items() if d.get("team") == "B"],
        })


@app.route("/intel.json")
def intel_json():
    # Use gz ground truth for target (d4) when available
    gt = _load_gz_truth()
    if 4 in gt:
        return jsonify({
            "src": 4,
            "team": "B",
            "pose": list(gt[4]["pos"]) + [gt[4]["yaw"]],
            "vel": [0, 0, 0],   # not in gt — could be derived
            "source": "gz",
        })
    with state_lock:
        return jsonify(intel_latest or {})


@app.route("/walls.json")
def walls_json():
    return jsonify({"walls": walls})


@app.route("/drone/<int:drone_id>/cam.mjpg")
def cam(drone_id: int):
    return Response(mjpeg_stream(drone_id),
                    mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/drone/<int:drone_id>/snapshot.jpg")
def snapshot(drone_id: int):
    return Response(_placeholder_jpeg(drone_id), mimetype="image/jpeg")


@app.route("/control.json", methods=["GET", "POST"])
def control():
    if request.method == "POST":
        try:
            updates = request.get_json(force=True) or {}
        except Exception:
            updates = {}
        # Sanitize: cast numeric fields, accept only known keys
        clean = {}
        allowed = set(control_state.DEFAULT_STATE.keys())
        for k, v in updates.items():
            if k in allowed:
                clean[k] = v
        new_state = control_state.write(clean)
        return jsonify(new_state)
    return jsonify(control_state.read())


@app.route("/ground_truth.json")
def ground_truth():
    """gz pose ground-truth (from gz_pose_bridge process)."""
    gt = Path("/tmp/otoswarm_gt.json")
    if gt.exists():
        try:
            return jsonify(json.loads(gt.read_text()))
        except Exception:
            pass
    return jsonify({"drones": {}, "t": 0})


@app.route("/sim_results.json")
def sim_results_json():
    p = ROOT.parent / "docs/simulation_summary.json"
    if p.exists():
        return jsonify(json.loads(p.read_text()))
    return jsonify([])


@app.route("/trajectories.json")
def trajectories_json():
    """Returns last N positions per drone (ring buffer in mem)."""
    with state_lock:
        out = {did: list(buf) for did, buf in _traj_buf.items()}
    return jsonify({"trails": out, "t": time.time()})


@app.route("/collisions.json")
def collisions_json():
    """Live collision risk: pairwise distances, min, alerts."""
    import itertools as it
    import math
    with state_lock:
        drs = dict(drones)
    pairs = []
    for (a_id, a), (b_id, b) in it.combinations(drs.items(), 2):
        if a.get("team") != b.get("team"):
            continue  # cross-team collisions less critical
        ax, ay, az = a["pose"][:3]
        bx, by, bz = b["pose"][:3]
        d = math.sqrt((ax-bx)**2 + (ay-by)**2 + (az-bz)**2)
        pairs.append({"a": a_id, "b": b_id, "dist": d})
    if not pairs:
        return jsonify({"min": None, "alerts": [], "pairs": []})
    min_d = min(p["dist"] for p in pairs)
    ctrl = control_state.read()
    threshold = float(ctrl.get("min_separation_m", 2.0))
    alerts = [p for p in pairs if p["dist"] < threshold]
    return jsonify({
        "min": min_d,
        "threshold": threshold,
        "alerts": alerts,
        "pairs": pairs,
        "t": time.time(),
    })


@app.route("/barrier.json")
def barrier_json():
    """Sync takeoff barrier state."""
    from otoswarm.core import sync_barrier
    ready = sync_barrier.ready_count()
    return jsonify({"ready_count": ready, "t": time.time()})


# Per-drone trajectory ring buffer
_traj_buf: dict[int, list] = {}
_TRAJ_MAX = 500

# Per-drone slot error history (for chart)
_err_buf: dict[int, list] = {}
_ERR_MAX = 200


# Per-scenario optimal configs from fine-tune sweep (1701 sims)
SCENARIO_CONFIGS = {
    "stationary":    {"formation": "v",                "max_vel_mps": 4.0, "min_separation_m": 1.5, "smoothness": 0.35},
    "slow_chase":    {"formation": "encircle",         "max_vel_mps": 3.5, "min_separation_m": 2.5, "smoothness": 0.35},
    "fast_chase":    {"formation": "encircle",         "max_vel_mps": 5.0, "min_separation_m": 1.5, "smoothness": 0.35},
    "wall_proximity":{"formation": "trailing_diamond", "max_vel_mps": 3.0, "min_separation_m": 2.5, "smoothness": 0.35},
    "bunched":       {"formation": "encircle",         "max_vel_mps": 3.5, "min_separation_m": 2.5, "smoothness": 0.35},
    "big_offset":    {"formation": "encircle",         "max_vel_mps": 5.0, "min_separation_m": 1.5, "smoothness": 0.35},
    "balanced":      {"formation": "encircle",         "max_vel_mps": 4.0, "min_separation_m": 1.5, "smoothness": 0.35},
}


@app.route("/auto_tune", methods=["POST"])
def auto_tune():
    """Detect scenario from current state, apply matching config."""
    import math
    payload = request.get_json(force=True) or {}
    forced = payload.get("scenario")

    with state_lock:
        drs = dict(drones)
        intel = dict(intel_latest) if intel_latest else None

    if forced and forced in SCENARIO_CONFIGS:
        scenario = forced
    elif not drs or not intel:
        scenario = "balanced"
    else:
        tgt = intel.get("pose", [0, 0, 0])[:3]
        tgt_vel = intel.get("vel", [0, 0, 0])
        tgt_speed = math.sqrt(sum(v*v for v in tgt_vel))
        wall_near = abs(tgt[0]) > 10 or abs(tgt[1]) > 10
        # Mean chaser distance to target
        team_a = [d for d in drs.values() if d.get("team") == "A"]
        if team_a:
            dists = [math.sqrt(sum((d["pose"][i]-tgt[i])**2 for i in range(3))) for d in team_a]
            mean_d = sum(dists) / len(dists)
            # Pairwise mean
            ta_pos = [d["pose"][:3] for d in team_a]
            pair_d = []
            for i in range(len(ta_pos)):
                for j in range(i+1, len(ta_pos)):
                    pair_d.append(math.sqrt(sum((ta_pos[i][k]-ta_pos[j][k])**2 for k in range(3))))
            mean_pair = sum(pair_d) / max(len(pair_d), 1)
        else:
            mean_d, mean_pair = 0, 5.0

        if tgt_speed < 0.2:
            scenario = "stationary"
        elif wall_near:
            scenario = "wall_proximity"
        elif mean_pair < 1.5:
            scenario = "bunched"
        elif mean_d > 10:
            scenario = "big_offset"
        elif tgt_speed > 1.0:
            scenario = "fast_chase"
        else:
            scenario = "slow_chase"

    cfg = dict(SCENARIO_CONFIGS[scenario])
    cfg["manual_goal"] = None  # always clear stale goal on auto-tune
    new = control_state.write(cfg)
    return jsonify({"detected": scenario, "applied": cfg, "state": new})


@app.route("/health.json")
def health_json():
    """Per-drone health metrics — diagnostic dashboard."""
    import math
    with state_lock:
        drs = dict(drones)
    out = {}
    now = time.time()
    for did, d in drs.items():
        age = now - d.get("t", 0)
        pos = d.get("pose", [0, 0, 0])[:3]
        vel = d.get("vel", [0, 0, 0])
        speed = math.sqrt(sum(v*v for v in vel))
        flags = []
        if pos[2] < 1.0:
            flags.append("LOW_ALT")
        if abs(pos[0]) > 13 or abs(pos[1]) > 13:
            flags.append("WALL")
        if age > 2.0:
            flags.append("STALE")
        if speed < 0.05 and pos[2] > 1.0:
            flags.append("FROZEN")
        out[did] = {
            "id": did,
            "team": d.get("team"),
            "pos": pos,
            "speed": speed,
            "alt": pos[2],
            "px4_ok": d.get("px4_ok", False),
            "age_s": age,
            "flags": flags,
            "healthy": len(flags) == 0,
        }
    return jsonify(out)


@app.route("/lanes.json")
def lanes_json():
    """Routa lane state snapshot per drone."""
    p = Path("/tmp/otoswarm_lanes.json")
    if not p.exists():
        return jsonify({})
    try:
        return jsonify(json.loads(p.read_text()))
    except Exception:
        return jsonify({})


@app.route("/lanes_log.json")
def lanes_log_json():
    """Recent N transitions from JSONL audit trail."""
    p = Path("/tmp/otoswarm_lanes.jsonl")
    if not p.exists():
        return jsonify([])
    try:
        lines = p.read_text().strip().split("\n")
        out = []
        for line in lines[-100:]:
            try:
                out.append(json.loads(line))
            except Exception:
                continue
        return jsonify(out)
    except Exception:
        return jsonify([])


@app.route("/vio.json")
def vio_json():
    """Read all /tmp/otoswarm_vio_<id>.json files into one response."""
    out = {}
    for did in range(5):
        p = Path(f"/tmp/otoswarm_vio_{did}.json")
        if p.exists():
            try:
                out[did] = json.loads(p.read_text())
            except Exception:
                pass
    return jsonify(out)


@app.route("/err_chart.json")
def err_chart_json():
    """Last N slot-err per drone — for live chart."""
    with state_lock:
        out = {did: list(buf) for did, buf in _err_buf.items()}
    return jsonify(out)


@app.route("/raft.json")
def raft_json():
    """Per-drone Raft state surfaced from telemetry."""
    with state_lock:
        out = {}
        for did, d in drones.items():
            r = d.get("raft", {})
            out[did] = {
                "role": r.get("role"),
                "term": r.get("term"),
                "is_leader": r.get("is_leader"),
                "team": d.get("team"),
            }
    return jsonify(out)


# ─── ET-AC bandwidth meter ───
_msg_window: dict[str, list[float]] = {}  # topic -> list of recv timestamps in last N s
_msg_lock = threading.Lock()


@app.route("/metrics.json")
def metrics_json():
    now = time.time()
    with _msg_lock:
        # Trim windows to last 5s
        rates = {}
        for topic, ts_list in list(_msg_window.items()):
            recent = [t for t in ts_list if now - t < 5.0]
            _msg_window[topic] = recent
            rates[topic] = len(recent) / 5.0
    with state_lock:
        n_drones = len(drones)
    return jsonify({
        "msg_per_sec": rates,
        "total_msg_per_sec": sum(rates.values()),
        "n_drones": n_drones,
        "et_savings_pct": _estimate_et_savings(rates, n_drones),
    })


def _estimate_et_savings(rates: dict, n_drones: int) -> float:
    """Compare actual rate vs fixed-25Hz baseline."""
    baseline = 25.0 * max(n_drones, 1)
    actual = rates.get("telemetry", 0)
    if baseline == 0:
        return 0.0
    return max(0.0, 100.0 * (1.0 - actual / baseline))


# ─── Byzantine inject ───
@app.route("/cmd", methods=["POST"])
def cmd():
    """Parse natural-language command → apply to control state."""
    from otoswarm.core.swarm_command import parse_command, HELP_TEXT
    payload = request.get_json(force=True) or {}
    text = payload.get("text", "")
    if text.lower().strip() in ("help", "?", "commands"):
        return jsonify({"help": HELP_TEXT})
    updates = parse_command(text)
    if "__error__" in updates:
        return jsonify({"error": updates["__error__"], "help": HELP_TEXT}), 400
    if updates.pop("__auto_tune__", False):
        return auto_tune()
    new_state = control_state.write(updates) if updates else control_state.read()
    return jsonify({"parsed": text, "applied": updates, "state": new_state})


@app.route("/new_tracking", methods=["POST"])
def new_tracking():
    """Start fresh chase: bump track_session_id, clear manual_goal.
    Agents detect session bump → reset spline follower + predictor + return to MISSION."""
    cur = control_state.read()
    sid = int(cur.get("track_session_id", 0)) + 1
    new_state = control_state.write({"track_session_id": sid, "manual_goal": None})
    # Broadcast multicast nudge so agents pick up instantly without polling lag
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
    msg = {"topic": "new_track", "payload": {"sid": sid, "ts": time.time()}}
    try:
        for grp, port in [("239.10.10.10", 5555), ("239.10.10.20", 5556)]:
            sock.sendto(json.dumps(msg).encode("utf-8"), (grp, port))
    finally:
        sock.close()
    return jsonify({"status": "new tracking session", "track_session_id": sid,
                     "state": new_state})


@app.route("/rearm_all", methods=["POST"])
def rearm_all():
    """Broadcast rearm command — each agent's watchdog will see it and re-arm + climb."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
    msg = {"topic": "rearm", "payload": {"ts": time.time()}}
    try:
        for grp, port in [("239.10.10.10", 5555), ("239.10.10.20", 5556)]:
            sock.sendto(json.dumps(msg).encode("utf-8"), (grp, port))
    finally:
        sock.close()
    return jsonify({"status": "rearm broadcast"})


@app.route("/stats.json")
def stats_json():
    """Aggregate flight stats — distance, time, avg err per drone."""
    import math
    with state_lock:
        trails = {did: list(buf) for did, buf in _traj_buf.items()}
        errs = {did: list(buf) for did, buf in _err_buf.items()}
    out = {}
    for did, pts in trails.items():
        if len(pts) < 2:
            out[did] = {"distance_m": 0, "duration_s": 0, "avg_err_m": 0, "max_speed": 0}
            continue
        dist = 0.0
        max_v = 0.0
        for i in range(1, len(pts)):
            dx = pts[i]["pos"][0] - pts[i-1]["pos"][0]
            dy = pts[i]["pos"][1] - pts[i-1]["pos"][1]
            dz = pts[i]["pos"][2] - pts[i-1]["pos"][2]
            dist += math.sqrt(dx*dx + dy*dy + dz*dz)
            v = math.sqrt(sum(c*c for c in pts[i].get("vel", [0,0,0])))
            max_v = max(max_v, v)
        dur = pts[-1]["t"] - pts[0]["t"] if pts else 0
        avg_err = 0
        if did in errs and errs[did]:
            avg_err = sum(e["err"] for e in errs[did]) / len(errs[did])
        out[did] = {
            "distance_m": dist,
            "duration_s": dur,
            "avg_err_m": avg_err,
            "max_speed": max_v,
        }
    return jsonify(out)


@app.route("/byzantine_inject", methods=["POST"])
def byzantine_inject():
    """Inject a fake pose for drone N. Webui shows: streaming filter rejects."""
    payload = request.get_json(force=True) or {}
    drone_id = int(payload.get("drone_id", 99))
    offset = payload.get("offset", [10.0, 10.0, 0.0])
    # Publish to a separate channel that agents can subscribe to
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
    inject_msg = {
        "topic": "byzantine_inject",
        "payload": {"target_id": drone_id, "fake_offset_m": offset, "duration_s": 5.0}
    }
    try:
        sock.sendto(json.dumps(inject_msg).encode("utf-8"), ("239.10.10.10", 5555))
        sock.sendto(json.dumps(inject_msg).encode("utf-8"), ("239.10.10.20", 5556))
    finally:
        sock.close()
    return jsonify({"status": "injected", "drone_id": drone_id, "offset": offset})


# ─── Frontier tasks ───
_frontier_cache: dict = {"tasks": [], "t": 0}

def frontier_loop():
    """Subscribe to frontier publisher multicast."""
    s = _make_mc_socket("239.10.10.40", 5560)
    while True:
        try:
            data, _ = s.recvfrom(65536)
            msg = json.loads(data.decode("utf-8"))
            _frontier_cache["tasks"] = msg.get("tasks", [])
            _frontier_cache["t"] = time.time()
        except Exception:
            continue


@app.route("/frontiers.json")
def frontiers_json():
    return jsonify(_frontier_cache)


# ─── Replay ───
@app.route("/replays.json")
def replays_json():
    from otoswarm.core.replay import list_replays
    return jsonify(list_replays())


@app.route("/replay/start", methods=["POST"])
def replay_start():
    payload = request.get_json(force=True) or {}
    enable = bool(payload.get("enable", True))
    global _recorder
    if enable and _recorder is None:
        from otoswarm.core.replay import Recorder
        _recorder = Recorder()
        return jsonify({"recording": True, "path": str(_recorder.path)})
    if not enable and _recorder is not None:
        _recorder.close()
        path = str(_recorder.path)
        _recorder = None
        return jsonify({"recording": False, "path": path})
    return jsonify({"recording": _recorder is not None,
                     "path": str(_recorder.path) if _recorder else None})


_recorder = None


@app.route("/formation.json")
def formation_json():
    """Compute current chase slots from latest intel + control state."""
    import yaml
    try:
        cfg = yaml.safe_load((ROOT.parent / "configs/swarm.yaml").read_text())
    except Exception as e:
        return jsonify({"error": str(e)})
    ctrl = control_state.read()
    # Override formation type from live control
    formation_type = ctrl.get("formation", cfg["formation"]["type"])
    with state_lock:
        intel = intel_latest
        team_a = sorted([i for i, d in drones.items() if d.get("team") == "A"])
    out = {"type": formation_type, "team_a": team_a, "slots": {}}
    if intel and "pose" in intel:
        import numpy as _np
        from otoswarm.motion.formation import slot_position
        tp = _np.array(intel["pose"][:3])
        ty = float(intel["pose"][3]) if len(intel["pose"]) > 3 else 0.0
        for idx, mid in enumerate(team_a):
            slot = slot_position(formation_type, mid, tp, ty,
                                  cfg["formation"], member_index=idx,
                                  total_members=len(team_a))
            out["slots"][mid] = slot.tolist()
    return jsonify(out)


def main():
    global walls
    sdf = Path.home() / "PX4-Autopilot/otoswarm/sim/worlds/swarm_yard.sdf"
    walls = parse_world_walls(sdf)
    print(f"[webui] parsed {len(walls)} world entities")
    threading.Thread(target=telemetry_loop, daemon=True).start()
    threading.Thread(target=intel_loop, daemon=True).start()
    threading.Thread(target=frontier_loop, daemon=True).start()
    print("[webui] (gz image bridge runs as SEPARATE process — see run_image_bridge.sh)")
    print("[webui] open http://localhost:8088")
    app.run(host="0.0.0.0", port=8088, debug=False, threaded=True)


if __name__ == "__main__":
    main()
