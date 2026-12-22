"""Random non-convex obstacle family (W2-C2).

Each obstacle is a star-shaped polygon: k sorted random angles around a centre
and a random radius per vertex. Sorted angles make the ring simple (it winds
once around the centre); rounding is re-checked with shapely ``is_valid``.
Placement is the same rejection sampling as W2-C1.
"""

from __future__ import annotations

import numpy as np

from gcsplan.geometry.types import Instance

from ._sampling import default_lengths, place_obstacles, sample_start_goal, sorted_angles, split_counts

FAMILY = "random_nonconvex"
K_RANGE = (5, 10)
RADIUS_RANGE = (0.35, 1.0)


def star_shape(k: int, R: float, rng: np.random.Generator, radius_range=RADIUS_RANGE) -> np.ndarray:
    """Star-shaped polygon (CCW) centred at 0 with circumradius <= R."""
    a = sorted_angles(k, rng)
    r = rng.uniform(radius_range[0], radius_range[1], size=k) * R
    return np.column_stack([r * np.cos(a), r * np.sin(a)])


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
    """Random star-shaped obstacles with exactly ``n_vertices_target`` vertices in total.

    Same defaults and guarantees as :func:`gcsplan.instances.random_convex.generate`.
    """
    rng = np.random.default_rng(seed)
    bounds = tuple(float(b) for b in bounds)
    gap, mar, clr = default_lengths(bounds, min_gap, margin, clearance)
    start, goal = sample_start_goal(bounds, mar + clr, rng)
    counts = split_counts(int(n_vertices_target), k_range[0], k_range[1], rng)
    obstacles, scale = place_obstacles(
        bounds, counts, star_shape, rng,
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
            "n": int(n_vertices_target), "k": list(k_range), "radius_range": list(RADIUS_RANGE),
            "min_gap": gap, "margin": mar, "clearance": clr, "fill": fill, "size_scale": round(scale, 6),
        },
        name=f"nonconvex_n{int(n_vertices_target)}_s{int(seed)}",
        meta={"feasible": True},
    )
