"""Text/letter/shape formations — Skybrush-style choreography.

Given a string of letters or shape name, return slot positions per drone.
Each glyph rendered as N points in 5x7 grid scaled to world.
"""
from __future__ import annotations
import numpy as np


# 5x7 bitmap font — minimal subset (digits + uppercase + few symbols)
# Each char is list of (col, row) lit cells, col 0-4, row 0-6 (top to bottom)
_FONT_5x7 = {
    "A": [(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,1),(4,2),(4,3),(4,4),(4,5),(4,6),(1,3),(2,3),(3,3)],
    "B": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,1),(4,2),(3,3),(2,3),(1,3),(4,4),(4,5),(3,6),(2,6),(1,6)],
    "C": [(1,0),(2,0),(3,0),(0,1),(0,2),(0,3),(0,4),(0,5),(1,6),(2,6),(3,6),(4,5),(4,1)],
    "D": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,1),(4,2),(4,3),(4,4),(4,5),(3,6),(2,6),(1,6)],
    "E": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,0),(1,3),(2,3),(3,3),(1,6),(2,6),(3,6),(4,6)],
    "F": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,0),(1,3),(2,3),(3,3)],
    "G": [(1,0),(2,0),(3,0),(0,1),(0,2),(0,3),(0,4),(0,5),(1,6),(2,6),(3,6),(4,5),(4,4),(4,3),(2,3),(3,3)],
    "H": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(4,0),(4,1),(4,2),(4,3),(4,4),(4,5),(4,6),(1,3),(2,3),(3,3)],
    "I": [(0,0),(1,0),(2,0),(3,0),(4,0),(2,1),(2,2),(2,3),(2,4),(2,5),(0,6),(1,6),(2,6),(3,6),(4,6)],
    "J": [(2,0),(3,0),(4,0),(3,1),(3,2),(3,3),(3,4),(3,5),(0,5),(1,6),(2,6)],
    "K": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(4,0),(3,1),(2,2),(1,3),(2,4),(3,5),(4,6)],
    "L": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,6),(2,6),(3,6),(4,6)],
    "M": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(4,0),(4,1),(4,2),(4,3),(4,4),(4,5),(4,6),(1,1),(2,2),(3,1)],
    "N": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(4,0),(4,1),(4,2),(4,3),(4,4),(4,5),(4,6),(1,1),(2,3),(3,5)],
    "O": [(1,0),(2,0),(3,0),(0,1),(0,2),(0,3),(0,4),(0,5),(4,1),(4,2),(4,3),(4,4),(4,5),(1,6),(2,6),(3,6)],
    "P": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,1),(4,2),(3,3),(2,3),(1,3)],
    "Q": [(1,0),(2,0),(3,0),(0,1),(0,2),(0,3),(0,4),(0,5),(4,1),(4,2),(4,3),(4,4),(1,6),(2,6),(3,5),(4,6)],
    "R": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(0,6),(1,0),(2,0),(3,0),(4,1),(4,2),(3,3),(2,3),(1,3),(2,4),(3,5),(4,6)],
    "S": [(1,0),(2,0),(3,0),(4,0),(0,1),(0,2),(1,3),(2,3),(3,3),(4,4),(4,5),(0,6),(1,6),(2,6),(3,6)],
    "T": [(0,0),(1,0),(2,0),(3,0),(4,0),(2,1),(2,2),(2,3),(2,4),(2,5),(2,6)],
    "U": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(4,0),(4,1),(4,2),(4,3),(4,4),(4,5),(1,6),(2,6),(3,6)],
    "V": [(0,0),(0,1),(0,2),(0,3),(0,4),(4,0),(4,1),(4,2),(4,3),(4,4),(1,5),(3,5),(2,6)],
    "W": [(0,0),(0,1),(0,2),(0,3),(0,4),(0,5),(4,0),(4,1),(4,2),(4,3),(4,4),(4,5),(1,6),(2,5),(3,6),(2,4)],
    "X": [(0,0),(4,0),(1,1),(3,1),(2,2),(2,3),(2,4),(1,5),(3,5),(0,6),(4,6)],
    "Y": [(0,0),(4,0),(1,1),(3,1),(2,2),(2,3),(2,4),(2,5),(2,6)],
    "Z": [(0,0),(1,0),(2,0),(3,0),(4,0),(3,1),(2,2),(2,3),(2,4),(1,5),(0,6),(1,6),(2,6),(3,6),(4,6)],
    "0": [(1,0),(2,0),(3,0),(0,1),(0,2),(0,3),(0,4),(0,5),(4,1),(4,2),(4,3),(4,4),(4,5),(1,6),(2,6),(3,6),(2,3)],
    "1": [(2,0),(1,1),(2,1),(2,2),(2,3),(2,4),(2,5),(1,6),(2,6),(3,6)],
    "2": [(1,0),(2,0),(3,0),(0,1),(4,1),(4,2),(3,3),(2,3),(1,4),(0,5),(0,6),(1,6),(2,6),(3,6),(4,6)],
    "3": [(0,0),(1,0),(2,0),(3,0),(4,1),(3,2),(2,3),(3,3),(4,4),(4,5),(0,6),(1,6),(2,6),(3,6)],
    "4": [(3,0),(2,1),(1,2),(0,3),(0,4),(1,4),(2,4),(3,4),(4,4),(3,5),(3,6)],
    "5": [(0,0),(1,0),(2,0),(3,0),(4,0),(0,1),(0,2),(1,3),(2,3),(3,3),(4,4),(4,5),(0,6),(1,6),(2,6),(3,6)],
    "6": [(2,0),(3,0),(1,1),(0,2),(0,3),(0,4),(0,5),(1,3),(2,3),(3,3),(4,4),(4,5),(1,6),(2,6),(3,6)],
    "7": [(0,0),(1,0),(2,0),(3,0),(4,0),(4,1),(3,2),(2,3),(2,4),(2,5),(2,6)],
    "8": [(1,0),(2,0),(3,0),(0,1),(4,1),(0,2),(4,2),(1,3),(2,3),(3,3),(0,4),(4,4),(0,5),(4,5),(1,6),(2,6),(3,6)],
    "9": [(1,0),(2,0),(3,0),(0,1),(4,1),(0,2),(4,2),(1,3),(2,3),(3,3),(4,4),(4,5),(0,6),(1,6),(2,6)],
    " ": [],
}


SHAPES = {
    "circle": lambda n: _shape_circle(n),
    "triangle": lambda n: _shape_triangle(n),
    "square": lambda n: _shape_square(n),
    "star": lambda n: _shape_star(n),
    "line": lambda n: _shape_line(n),
    "cross": lambda n: _shape_cross(n),
    "arrow": lambda n: _shape_arrow(n),
    "heart": lambda n: _shape_heart(n),
}


def _shape_circle(n):
    pts = []
    for i in range(n):
        th = 2 * np.pi * i / n
        pts.append([3 * np.cos(th), 3 * np.sin(th)])
    return pts


def _shape_triangle(n):
    pts = []
    per_side = max(1, n // 3)
    verts = [(0, 3), (-3, -2), (3, -2)]
    for s in range(3):
        a, b = verts[s], verts[(s+1) % 3]
        for k in range(per_side):
            t = k / per_side
            pts.append([a[0] + t*(b[0]-a[0]), a[1] + t*(b[1]-a[1])])
    while len(pts) < n:
        pts.append([0, 0])
    return pts[:n]


def _shape_square(n):
    pts = []
    per = max(1, n // 4)
    cs = [(-3,-3),(3,-3),(3,3),(-3,3)]
    for s in range(4):
        a, b = cs[s], cs[(s+1)%4]
        for k in range(per):
            t = k/per
            pts.append([a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])])
    while len(pts) < n:
        pts.append([0, 0])
    return pts[:n]


def _shape_star(n):
    pts = []
    for i in range(n):
        th = 2*np.pi*i/n
        r = 3.0 if i % 2 == 0 else 1.3
        pts.append([r*np.cos(th), r*np.sin(th)])
    return pts


def _shape_line(n):
    return [[i - n/2.0 + 0.5, 0] for i in range(n)]


def _shape_cross(n):
    pts = []
    h = max(1, n // 2)
    for i in range(h):
        pts.append([i - h/2.0 + 0.5, 0])
    for i in range(n - h):
        pts.append([0, i - (n-h)/2.0 + 0.5])
    return pts


def _shape_arrow(n):
    # Arrow pointing +x
    pts = [[2, 0], [1, 0.7], [1, -0.7]]
    for i in range(n - 3):
        pts.append([-2 + i*4.0/max(1, n-3), 0])
    return pts[:n]


def _shape_heart(n):
    pts = []
    for i in range(n):
        t = 2*np.pi*i/n
        x = 16*np.sin(t)**3
        y = 13*np.cos(t) - 5*np.cos(2*t) - 2*np.cos(3*t) - np.cos(4*t)
        pts.append([x/5.0, y/5.0])
    return pts


def text_to_points(text: str, scale: float = 0.6, alt: float = 5.0) -> list[tuple[float, float, float]]:
    """Render text to list of world-frame (x, y, z) cells.

    Letters arranged horizontally. Char width = 6 cells incl gap.
    Origin at left baseline (center-ish).
    """
    out = []
    text = text.upper()
    n_chars = len(text)
    total_w = n_chars * 6 * scale
    x0 = -total_w / 2.0
    for ci, ch in enumerate(text):
        cells = _FONT_5x7.get(ch, [])
        cx = x0 + ci * 6 * scale
        for col, row in cells:
            x = cx + col * scale
            # Row 0 = top, row 6 = bottom. Map to y descending.
            y = -(row - 3) * scale
            out.append((x, y, alt))
    return out


def select_n_points(points: list[tuple[float, float, float]], n: int) -> list[tuple[float, float, float]]:
    """Pick exactly n points from rendered shape. Evenly sample if too many, repeat if too few."""
    if not points:
        return [(0, 0, 5.0)] * n
    if len(points) == n:
        return points
    if len(points) > n:
        # Even-stride downsample
        idx = np.linspace(0, len(points) - 1, n).astype(int)
        return [points[i] for i in idx]
    # Repeat last to pad
    return list(points) + [points[-1]] * (n - len(points))


def get_shape_points(shape_name: str, n: int, alt: float = 5.0) -> list[tuple[float, float, float]]:
    """shape_name is either 'shape:<name>' or 'text:<string>'."""
    if shape_name.startswith("text:"):
        return select_n_points(text_to_points(shape_name[5:], scale=0.6, alt=alt), n)
    base = shape_name.replace("shape:", "")
    fn = SHAPES.get(base)
    if fn is None:
        return [(0, 0, alt)] * n
    pts2d = fn(n)
    return [(p[0], p[1], alt) for p in pts2d]
