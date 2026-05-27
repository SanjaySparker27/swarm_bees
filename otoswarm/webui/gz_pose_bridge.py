"""Gz ground-truth pose bridge.

Subscribes to /world/swarm_yard/dynamic_pose/info (gz.msgs.Pose_V).
Writes latest pose for each x500_mono_cam_<i> to /tmp/otoswarm_gt.json.
Webui reads that JSON → 3D scene shows REAL gz position (not virtual sim).

Runs as separate process (gz Python ABI clash w/ cv2 in same proc).
"""
from __future__ import annotations
import json
import os
import threading
import time
from pathlib import Path

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V

OUT = Path("/tmp/otoswarm_gt.json")
OUT_TMP = Path("/tmp/otoswarm_gt.json.tmp")
poses: dict[int, dict] = {}
lock = threading.Lock()


def on_pose(msg: Pose_V) -> None:
    with lock:
        for p in msg.pose:
            name = p.name
            if not name.startswith("x500_mono_cam_"):
                continue
            try:
                did = int(name.rsplit("_", 1)[-1])
            except ValueError:
                continue
            poses[did] = {
                "id": did,
                "name": name,
                "pos": [p.position.x, p.position.y, p.position.z],
                "quat": [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z],
                "t": time.time(),
            }


def writer_loop() -> None:
    while True:
        with lock:
            snapshot = dict(poses)
        try:
            OUT_TMP.write_text(json.dumps({"drones": snapshot, "t": time.time()}))
            os.replace(str(OUT_TMP), str(OUT))
        except Exception:
            pass
        time.sleep(0.1)   # 10 Hz writer


def main() -> None:
    n = Node()
    ok1 = n.subscribe(Pose_V, "/world/swarm_yard/pose/info", on_pose)
    ok2 = n.subscribe(Pose_V, "/world/swarm_yard/dynamic_pose/info", on_pose)
    print(f"[gt] subscribed pose/info={ok1} dynamic_pose/info={ok2}")
    threading.Thread(target=writer_loop, daemon=True).start()
    while True:
        time.sleep(2)
        with lock:
            print(f"[gt] cached {len(poses)} drones: {list(poses.keys())}")


if __name__ == "__main__":
    main()
