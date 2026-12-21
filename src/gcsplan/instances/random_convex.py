"""Random convex obstacle family (W2-C1).

Each obstacle is the convex hull of k random points (k in ``k_range``). The
points are drawn on a randomly stretched and rotated circle, so they are in
convex position and the hull has exactly k vertices; this makes the total
vertex count n exactly ``n_vertices_target``. Obstacles are placed by
rejection sampling against a buffered shapely union (``_sampling``).
"""

from __future__ import annotations

import math

import numpy as np

from gcsplan.geometry.types import Instance

from ._sampling import default_lengths, place_obstacles, sample_start_goal, sorted_angles, split_counts

FAMILY = "random_convex"
K_RANGE = (3, 8)


def convex_shape(k: int, R: float, rng: np.random.Generator) -> np.ndarray:
    """k points in convex position (CCW), centred at 0, circumradius <= R."""
    a = sorted_angles(k, rng)
    aspect = rng.uniform(0.5, 1.0)
    pts = np.column_stack([np.cos(a), aspect * np.sin(a)]) * R
    th = rng.uniform(0.0, 2.0 * math.pi)
    rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return pts @ rot.T


def _is_strictly_convex(v: np.ndarray) -> bool:
    d1 = np.roll(v, -1, axis=0) - v
    d2 = np.roll(d1, -1, axis=0)
    cross = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
    return bool(np.all(cross > 0))


def _shape_checked(k, R, rng):
    while True:
        v = convex_shape(k, R, rng)
        if _is_strictly_convex(v):
            return v


def generate(
    n_vertices_target: int,
    seed: int,
    bounds=(0.0, 0.0, 100.0, 100.0),
    min_gap: float | None = None,
    margin: float | None = None,
    clearance: float | None = None,
    k_range: tuple[int, int] = K_RANGE,
    fill: float = 0.5,
) -> Instance:
    """Random convex obstacles with exactly ``n_vertices_target`` vertices in total.

    Defaults (relative to the shorter side L of ``bounds``): ``min_gap`` = 0.005 L
    between obstacles, ``margin`` = 0.01 L to the box, ``clearance`` = 0.01 L
    around start and goal. Start/goal are at least half the diagonal apart.
    Same arguments give a byte-identical JSON.
    """
    rng = np.random.default_rng(seed)
    bounds = tuple(float(b) for b in bounds)
    gap, mar, clr = default_lengths(bounds, min_gap, margin, clearance)
    start, goal = sample_start_goal(bounds, mar + clr, rng)
    counts = split_counts(int(n_vertices_target), k_range[0], k_range[1], rng)
    obstacles, scale = place_obstacles(
        bounds, counts, _shape_checked, rng,
        start=start, goal=goal, min_gap=gap, margin=mar, clearance=clr, fill=fill,
    )
    return Instance(
        bounds=bounds,
        obstacles=tuple(obstacles),
        start=np.round(start, 6),
        goal=np.round(goal, 6),
        family=FAMILY,
        seed=int(seed),
        params={
            "n": int(n_vertices_target), "k": list(k_range), "min_gap": gap, "margin": mar,
            "clearance": clr, "fill": fill, "size_scale": round(scale, 6),
        },
        name=f"convex_n{int(n_vertices_target)}_s{int(seed)}",
        meta={"feasible": True},
    )
