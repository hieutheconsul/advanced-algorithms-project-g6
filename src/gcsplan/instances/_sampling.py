"""Shared helpers for the random obstacle families (W2-C1, W2-C2).

Placement is rejection sampling against a *buffered* shapely union: every
placed obstacle (and the start/goal clearance disks) is added to a union
buffered by ``min_gap``; a candidate is accepted iff it lies inside the bounds
shrunk by ``margin`` and does not intersect that union. Only the
``numpy.random.Generator`` passed in is used (no global RNG).
"""

from __future__ import annotations

import math
from typing import Callable

import numpy as np
import shapely
from shapely.geometry import Point
from shapely.geometry import Polygon as ShapelyPolygon
from shapely.geometry import box as shapely_box

from gcsplan.geometry.types import Polygon

#: Nominal fill used to size obstacles (actual covered area is about 20-25 %).
DEFAULT_FILL = 0.5
#: Placement attempts per obstacle before its size is shrunk by ``SHRINK``.
MAX_TRIES = 300
SHRINK = 0.9
MIN_SCALE = 0.05


def default_lengths(bounds, min_gap, margin, clearance):
    side = min(bounds[2] - bounds[0], bounds[3] - bounds[1])
    return (
        0.005 * side if min_gap is None else float(min_gap),
        0.01 * side if margin is None else float(margin),
        0.01 * side if clearance is None else float(clearance),
    )


def split_counts(n: int, k_min: int, k_max: int, rng: np.random.Generator) -> list[int]:
    """Random obstacle sizes k_i in [k_min, k_max] with sum exactly ``n``."""
    if n < k_min:
        raise ValueError(f"n_vertices_target must be >= {k_min}, got {n}")
    if k_max < 2 * k_min:
        raise ValueError("need k_max >= 2 * k_min")
    out, rem = [], int(n)
    while rem > 0:
        if rem <= k_max:
            k = rem
        else:
            k = int(rng.integers(k_min, min(k_max, rem - k_min) + 1))
        out.append(k)
        rem -= k
    return out


def sorted_angles(k: int, rng: np.random.Generator, min_sep_frac: float = 0.3) -> np.ndarray:
    """k sorted angles in [0, 2pi) whose cyclic gaps are all >= min_sep_frac * 2pi/k."""
    min_sep = min_sep_frac * 2.0 * math.pi / k
    while True:
        a = np.sort(rng.uniform(0.0, 2.0 * math.pi, size=k))
        gaps = np.diff(np.concatenate([a, a[:1] + 2.0 * math.pi]))
        if gaps.min() >= min_sep:
            return a


def sample_start_goal(bounds, clearance: float, rng: np.random.Generator, min_frac: float = 0.5):
    """Start and goal uniform in the box shrunk by ``clearance``, at least
    ``min_frac`` x diagonal apart."""
    xmin, ymin, xmax, ymax = bounds
    lo = np.array([xmin + clearance, ymin + clearance])
    hi = np.array([xmax - clearance, ymax - clearance])
    diag = math.hypot(xmax - xmin, ymax - ymin)
    while True:
        s = rng.uniform(lo, hi)
        g = rng.uniform(lo, hi)
        if np.hypot(*(g - s)) >= min_frac * diag:
            return s, g


def place_obstacles(
    bounds,
    counts: list[int],
    shape_fn: Callable[[int, float, np.random.Generator], np.ndarray],
    rng: np.random.Generator,
    *,
    start: np.ndarray,
    goal: np.ndarray,
    min_gap: float,
    margin: float,
    clearance: float,
    fill: float = DEFAULT_FILL,
    decimals: int = 6,
) -> tuple[list[Polygon], float]:
    """Place one obstacle per entry of ``counts``.

    ``shape_fn(k, R, rng)`` returns a ``(k, 2)`` vertex array centred at the
    origin with circumradius <= R. Returns the polygons and the final size
    scale (1.0 unless placement had to shrink obstacles).
    """
    xmin, ymin, xmax, ymax = bounds
    inner = shapely_box(xmin + margin, ymin + margin, xmax - margin, ymax - margin)
    area = inner.area
    m = len(counts)
    r_max = math.sqrt(fill * area / (m * math.pi * 0.5))
    r_max = min(r_max, 0.25 * min(xmax - xmin, ymax - ymin))
    quad = 4
    forbidden = shapely.union_all(
        [Point(*start).buffer(clearance + min_gap, quad_segs=quad), Point(*goal).buffer(clearance + min_gap, quad_segs=quad)]
    )
    scale = 1.0
    placed: list[Polygon] = []
    for k in counts:
        tries = 0
        while True:
            if tries >= MAX_TRIES:
                scale *= SHRINK
                tries = 0
                if scale < MIN_SCALE:
                    raise RuntimeError("could not place obstacles; lower n or fill")
            tries += 1
            R = r_max * scale * rng.uniform(0.6, 1.0)
            local = shape_fn(k, R, rng)
            c = rng.uniform([xmin + margin + R, ymin + margin + R], [xmax - margin - R, ymax - margin - R])
            v = np.round(local + c, decimals) + 0.0
            cand = ShapelyPolygon(v)
            if not cand.is_valid or not inner.covers(cand) or cand.intersects(forbidden):
                continue
            try:
                poly = Polygon(v)
            except ValueError:
                continue
            placed.append(poly)
            forbidden = forbidden.union(cand.buffer(min_gap, quad_segs=quad))
            break
    return placed, scale
