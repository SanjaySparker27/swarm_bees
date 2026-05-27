"""Team B target patrol patterns.

All return a goal (x,y,z) world ENU and a yaw (rad).
"""
from __future__ import annotations
import numpy as np


def patrol_circle(t: float, radius: float = 6.0, omega: float = 0.10,
                  alt: float = 5.0) -> tuple[np.ndarray, float]:
    x = radius * np.cos(omega * t)
    y = radius * np.sin(omega * t)
    yaw = omega * t + np.pi / 2
    return np.array([x, y, alt]), yaw


def patrol_figure8(t: float, scale: float = 5.0, omega: float = 0.10,
                   alt: float = 5.0) -> tuple[np.ndarray, float]:
    # Lemniscate of Bernoulli (figure 8)
    a = scale
    s = np.sin(omega * t)
    c = np.cos(omega * t)
    denom = 1 + s * s
    x = a * c / denom
    y = a * s * c / denom
    # Tangent heading
    yaw = np.arctan2(c * (1 - s*s) / denom**1.5, -s * (1 + s*s) / denom**1.5)
    return np.array([x, y, alt]), yaw


def patrol_line(t: float, length: float = 10.0, omega: float = 0.1,
                alt: float = 5.0) -> tuple[np.ndarray, float]:
    # Sawtooth back-and-forth along X
    phase = (omega * t) % (2 * np.pi)
    if phase < np.pi:
        x = length * (phase / np.pi) - length / 2
        yaw = 0.0
    else:
        x = length * (1 - (phase - np.pi) / np.pi) - length / 2
        yaw = np.pi
    return np.array([x, 0.0, alt]), yaw


def patrol_square(t: float, side: float = 10.0, period: float = 60.0,
                   alt: float = 5.0) -> tuple[np.ndarray, float]:
    # Square waypoint loop
    phase = (t % period) / period
    s = side / 2
    if phase < 0.25:
        # left → right along y=-s
        x = -s + 4 * s * (phase / 0.25)
        y = -s
        yaw = 0.0
    elif phase < 0.5:
        # right → up along x=+s
        x = s
        y = -s + 4 * s * ((phase - 0.25) / 0.25)
        yaw = np.pi / 2
    elif phase < 0.75:
        x = s - 4 * s * ((phase - 0.5) / 0.25)
        y = s
        yaw = np.pi
    else:
        x = -s
        y = s - 4 * s * ((phase - 0.75) / 0.25)
        yaw = -np.pi / 2
    return np.array([x, y, alt]), yaw


def patrol_random_waypoint(t: float, seed: int = 0, alt: float = 5.0,
                           dwell_s: float = 8.0, bounds: float = 10.0) -> tuple[np.ndarray, float]:
    # Hop random waypoint every dwell_s
    idx = int(t / dwell_s)
    rng = np.random.default_rng(seed * 10000 + idx)
    x = rng.uniform(-bounds, bounds)
    y = rng.uniform(-bounds, bounds)
    return np.array([x, y, alt]), 0.0


def patrol_hover(t: float, alt: float = 5.0) -> tuple[np.ndarray, float]:
    return np.array([0.0, 0.0, alt]), 0.0


PATROL_FUNCS = {
    "circle": patrol_circle,
    "figure8": patrol_figure8,
    "line": patrol_line,
    "square": patrol_square,
    "random": patrol_random_waypoint,
    "hover": patrol_hover,
}


def get_patrol(name: str):
    return PATROL_FUNCS.get(name, patrol_circle)
