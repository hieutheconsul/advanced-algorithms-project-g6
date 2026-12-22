"""Semantic checks for generated instances (owner C).

These are shapely-based checks used by the generators and their tests until the
geometry kernel (``geometry/cleanup.py``, W2-A4) is available. They follow
``docs/schema.md`` §1: obstacles are open, pairwise interior-disjoint and inside
the bounds; start and goal lie in free space and not on an obstacle boundary.
"""

from __future__ import annotations

import shapely
from shapely.geometry import Point

from gcsplan.geometry.types import Instance

__all__ = ["check_instance", "free_components", "component_of", "same_component", "min_obstacle_gap"]


def free_components(inst: Instance) -> list:
    """Polygon parts of the shapely free space (bounds minus the closed obstacles).

    Note: shapely subtracts *closed* obstacles, so two obstacles that share a
    boundary segment act as one solid wall here (see the enclosed-goal trap).
    """
    fs = inst.free_space()
    return list(getattr(fs, "geoms", [fs]))


def component_of(inst: Instance, point) -> int | None:
    """Index in :func:`free_components` of the part covering ``point`` (None if none)."""
    pt = Point(float(point[0]), float(point[1]))
    for i, part in enumerate(free_components(inst)):
        if part.covers(pt):
            return i
    return None


def same_component(inst: Instance) -> bool:
    a, b = component_of(inst, inst.start), component_of(inst, inst.goal)
    return a is not None and a == b


def min_obstacle_gap(inst: Instance) -> float:
    """Smallest pairwise distance between obstacles (``inf`` if fewer than 2)."""
    geoms = [o.to_shapely() for o in inst.obstacles]
    if len(geoms) < 2:
        return float("inf")
    tree = shapely.STRtree(geoms)
    best = float("inf")
    for g in geoms:
        _, dist = tree.query_nearest(g, exclusive=True, return_distance=True, all_matches=False)
        if len(dist):
            best = min(best, float(dist.min()))
    return best


def check_instance(inst: Instance, *, require_gap: bool = False, expect_feasible: bool | None = None) -> list[str]:
    """Return a list of problems (empty list = valid).

    ``require_gap``: obstacles must be at positive distance from each other
    (random families); otherwise touching closures are allowed (maze, traps).
    ``expect_feasible``: if True/False, check that start and goal are / are not
    in the same shapely free-space component. ``None`` uses ``meta["feasible"]``
    when present.
    """
    errs: list[str] = []
    box = inst.bounds_polygon()
    geoms = [o.to_shapely() for o in inst.obstacles]
    for i, g in enumerate(geoms):
        if not g.is_valid:
            errs.append(f"obstacle {i} is not valid: {shapely.is_valid_reason(g)}")
        if not box.covers(g):
            errs.append(f"obstacle {i} is not inside the bounds")
    tree = shapely.STRtree(geoms) if geoms else None
    for i, g in enumerate(geoms):
        for j in tree.query(g):
            j = int(j)
            if j <= i:
                continue
            h = geoms[j]
            if require_gap:
                if g.distance(h) <= 0.0:
                    errs.append(f"obstacles {i} and {j} touch or overlap (gap required)")
            elif g.intersection(h).area > 1e-12 * max(g.area, h.area):
                errs.append(f"obstacles {i} and {j} overlap")
    for name, p in (("start", inst.start), ("goal", inst.goal)):
        pt = Point(float(p[0]), float(p[1]))
        if not box.covers(pt):
            errs.append(f"{name} is outside the bounds")
        for i, g in enumerate(geoms):
            if g.distance(pt) <= 0.0:
                errs.append(f"{name} is inside or on obstacle {i}")
    if expect_feasible is None and "feasible" in inst.meta:
        expect_feasible = bool(inst.meta["feasible"])
    if expect_feasible is not None and not errs:
        same = same_component(inst)
        if same != expect_feasible:
            errs.append(f"start/goal same free-space component = {same}, expected {expect_feasible}")
    return errs
