"""Dynamic object mask — YOLO-World moving classes.

Pulls from existing YOLO detector at port 8081 (slam_rover pattern) or runs local stub.
"""
from __future__ import annotations
import json
import numpy as np
try:
    import cv2
except ImportError:
    cv2 = None
try:
    import urllib.request
except ImportError:
    urllib = None

DYNAMIC_CLASSES = {"person", "car", "bicycle", "motorcycle", "drone",
                   "bird", "dog", "cat", "truck", "bus"}


def fetch_detections(host: str = "127.0.0.1", port: int = 8081, timeout: float = 0.1) -> list[dict]:
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/detections.json", timeout=timeout) as r:
            return json.loads(r.read()).get("front", [])
    except Exception:
        return []


def mask_from_detections(shape: tuple[int, int], dets: list[dict]) -> np.ndarray:
    m = np.zeros(shape, np.uint8)
    if cv2 is None:
        return m
    for d in dets:
        if d.get("cls") not in DYNAMIC_CLASSES:
            continue
        x1, y1, x2, y2 = map(int, d["bbox"])
        cv2.rectangle(m, (x1, y1), (x2, y2), 255, -1)
    return m
