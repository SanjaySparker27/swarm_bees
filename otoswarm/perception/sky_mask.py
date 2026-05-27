"""Sky mask — HSV upper-band gate (fast, no model)."""
from __future__ import annotations
import numpy as np
try:
    import cv2
except ImportError:
    cv2 = None


def sky_mask_hsv(bgr: np.ndarray, sat_max: int = 60, val_min: int = 180,
                  top_band_frac: float = 0.5) -> np.ndarray:
    """Return uint8 mask 0/255. Sky = low saturation + high brightness in upper image."""
    if cv2 is None:
        return np.zeros(bgr.shape[:2], np.uint8)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s, v = hsv[..., 1], hsv[..., 2]
    m = ((s < sat_max) & (v > val_min)).astype(np.uint8) * 255
    h = bgr.shape[0]
    m[int(h * top_band_frac):] = 0
    return m
