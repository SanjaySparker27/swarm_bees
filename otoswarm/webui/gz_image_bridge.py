"""Gz image bridge (standalone process).

Subscribes to all drone camera topics. Writes JPEG frames to
/tmp/otoswarm_cam_<id>.jpg at ~15 fps. Webui reads files.

Must run in own process to avoid gz Python + cv2 ABI clash on macOS.
Uses PIL (Pillow) for JPEG encoding instead of cv2.
"""
from __future__ import annotations
import os
import time
import argparse
from pathlib import Path
import numpy as np

try:
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
except Exception as e:
    raise SystemExit(f"gz Python bindings missing: {e}")

try:
    from PIL import Image as PIL_Image, ImageDraw, ImageFont
except Exception:
    raise SystemExit("Pillow missing. pip install --break-system-packages Pillow")

OUT_DIR = Path("/tmp")
OUT_PREFIX = "otoswarm_cam_"


class Bridge:
    def __init__(self, world: str = "swarm_yard", n_drones: int = 5, fps_limit: float = 15.0):
        self.world = world
        self.n_drones = n_drones
        self.min_interval = 1.0 / fps_limit
        self._last_write: dict[int, float] = {}
        self.node = Node()
        for i in range(n_drones):
            topic = f"/world/{world}/model/x500_mono_cam_{i}/link/camera_link/sensor/camera/image"
            self.node.subscribe(Image, topic, lambda msg, did=i: self._on_image(did, msg))
            print(f"[gz_bridge] subscribed drone {i}: {topic}")

    def _on_image(self, drone_id: int, msg: "Image") -> None:
        now = time.time()
        if now - self._last_write.get(drone_id, 0) < self.min_interval:
            return
        try:
            w, h = msg.width, msg.height
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
            # Downscale to 320x240
            img = PIL_Image.fromarray(arr).resize((320, 240), PIL_Image.BILINEAR)
            img = self._add_overlay(drone_id, img)
            out = OUT_DIR / f"{OUT_PREFIX}{drone_id}.jpg"
            tmp = OUT_DIR / f"{OUT_PREFIX}{drone_id}.jpg.tmp"
            img.save(str(tmp), format="JPEG", quality=65)
            os.replace(str(tmp), str(out))
            self._last_write[drone_id] = now
        except Exception as e:
            pass

    def _add_overlay(self, drone_id: int, img: "PIL_Image.Image") -> "PIL_Image.Image":
        w, h = img.size
        d = ImageDraw.Draw(img)
        team = "B" if drone_id == 4 else "A"
        color = (40, 180, 255) if drone_id == 4 else (180, 255, 40)
        # Pull REAL VIO data from /tmp/otoswarm_vio_<id>.json
        n_feats = 0
        n_tags = 0
        depth_m = 5.0
        depth_conf = 0.0
        try:
            vio_path = Path(f"/tmp/otoswarm_vio_{drone_id}.json")
            if vio_path.exists():
                import json as _json
                vio = _json.loads(vio_path.read_text())
                n_feats = vio.get("n_features", 0)
                n_tags = vio.get("n_tags", 0)
                depth_m = vio.get("depth_mean_m", 5.0)
                depth_conf = vio.get("depth_conf", 0.0)
        except Exception:
            pass
        # Top HUD — REAL counts
        d.rectangle([(0, 0), (w, 22)], fill=(0, 0, 0))
        d.text((4, 4), f"D{drone_id} {team}  ORB={n_feats}  TAG={n_tags}", fill=color)
        # Bottom HUD
        d.rectangle([(0, h-22), (w, h)], fill=(0, 0, 0))
        d.text((4, h-18), f"depth={depth_m:.1f}m  conf={depth_conf:.2f}", fill=(200, 200, 255))
        # Crosshair
        cx, cy = w//2, h//2
        d.line([(cx-7, cy), (cx+7, cy)], fill=(0, 255, 255))
        d.line([(cx, cy-7), (cx, cy+7)], fill=(0, 255, 255))
        return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="swarm_yard")
    ap.add_argument("--n", type=int, default=5)
    args = ap.parse_args()
    b = Bridge(args.world, args.n)
    print("[gz_bridge] running. Ctrl+C to stop.")
    while True:
        time.sleep(2)
        files = list(OUT_DIR.glob(f"{OUT_PREFIX}*.jpg"))
        print(f"[gz_bridge] frames cached: {len(files)}  files: {[f.name for f in files]}")


if __name__ == "__main__":
    main()
