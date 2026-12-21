"""Polygon cleanup and semantic instance validation (W2-A4).

Cleanup
-------
:func:`clean_vertices` removes, cyclically and until nothing changes,

* duplicate points: a vertex within ``eps`` of the previous kept vertex;
* collinear vertices: ``v_i`` with ``orient(v_{i-1}, v_i, v_{i+1}) == 0``
  (this also removes zero-width spikes, which are collinear "back-tracks").

Validation
----------
:func:`validate_instance` returns a list of human-readable problems (empty if
the instance is valid); :func:`check_instance` raises ``ValueError`` instead.
It checks the semantic rules of ``docs/schema.md`` §1 that the constructor
does not:

* every obstacle lies inside the closed bounds box;
* obstacles have pairwise disjoint **interiors**. Following the schema,
  touching closures (a shared vertex or a shared piece of edge) are allowed
  by default; pass ``allow_touching=False`` to also reject obstacles closer
  than ``eps``. Overlapping interiors (including nesting and duplicates) are
  always invalid;
* start and goal lie in the closed bounds box and strictly outside every
  obstacle (not inside, not on the boundary).
"""

from __future__ import annotations

import math
from typing import Any

from .eps import eps_for
from .predicates import (
    BOUNDARY,
    INSIDE,
    OUTSIDE,
    SegmentRelation,
    orient,
    point_in_polygon,
    polygon_vertices,
    segment_intersection,
)
from .types import Instance, Polygon
from .visibility import segment_crosses_interior

__all__ = [
    "clean_vertices",
    "clean_polygon",
    "clean_instance",
    "point_is_free",
    "polygons_overlap",
    "polygons_touch",
    "validate_instance",
    "check_instance",
]


# --------------------------------------------------------------------------- #
# cleanup
# --------------------------------------------------------------------------- #
def clean_vertices(vertices: Any, eps: float) -> list[tuple[float, float]]:
    """Remove duplicate and collinear vertices of a closed ring (cyclic).

    Returns the remaining vertices (possibly fewer than 3 if the ring was
    degenerate). The first surviving vertex keeps its relative order.
    """
    v = polygon_vertices(vertices)
    if len(v) >= 2 and v[0] == v[-1]:
        v = v[:-1]
    changed = True
    while changed and len(v) >= 3:
        changed = False
        # duplicates
        out: list[tuple[float, float]] = []
        for p in v:
            if out and math.dist(out[-1], p) <= eps:
                changed = True
                continue
            out.append(p)
        if len(out) >= 2 and math.dist(out[0], out[-1]) <= eps:
            out.pop()
            changed = True
        v = out
        if len(v) < 3:
            break
        # collinear: remove one vertex at a time and rescan (keeps it simple
        # and order-independent enough for our ring sizes)
        k = len(v)
        for i in range(k):
            if orient(v[i - 1], v[i], v[(i + 1) % k], eps) == 0:
                del v[i]
                changed = True
                break
    return v


def clean_polygon(poly: Any, eps: float) -> Polygon:
    """:func:`clean_vertices` then build a :class:`Polygon` (raises if it degenerates)."""
    v = clean_vertices(poly, eps)
    if len(v) < 3:
        raise ValueError("polygon degenerates to fewer than 3 vertices after cleanup")
    return Polygon(v)


def clean_instance(instance: Instance, eps: float | None = None) -> Instance:
    """Return a copy of ``instance`` with every obstacle cleaned (same metadata)."""
    if eps is None:
        eps = eps_for(instance)
    d = instance.to_dict()
    d["obstacles"] = [clean_polygon(o, eps).to_list() for o in instance.obstacles]
    return Instance.from_dict(d)


# --------------------------------------------------------------------------- #
# validation helpers
# --------------------------------------------------------------------------- #
def _in_box(p: Any, bounds: Any, eps: float) -> bool:
    xmin, ymin, xmax, ymax = bounds
    return xmin - eps <= float(p[0]) <= xmax + eps and ymin - eps <= float(p[1]) <= ymax + eps


def point_is_free(p: Any, instance: Instance, eps: float | None = None) -> bool:
    """``True`` iff ``p`` is in the closed bounds box and strictly outside every obstacle."""
    if eps is None:
        eps = eps_for(instance)
    if not _in_box(p, instance.bounds, eps):
        return False
    return all(point_in_polygon(p, o, eps) == OUTSIDE for o in instance.obstacles)


def _bbox(v: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [a for a, _ in v]
    ys = [b for _, b in v]
    return min(xs), min(ys), max(xs), max(ys)


def _bbox_apart(b1: tuple, b2: tuple, eps: float) -> bool:
    return b1[2] < b2[0] - eps or b2[2] < b1[0] - eps or b1[3] < b2[1] - eps or b2[3] < b1[1] - eps


def _interior_point(poly: Any) -> tuple[float, float]:
    """A point strictly inside ``poly`` (shapely's robust representative point)."""
    sp = poly.to_shapely() if isinstance(poly, Polygon) else Polygon(polygon_vertices(poly)).to_shapely()
    rp = sp.representative_point()
    return float(rp.x), float(rp.y)


def polygons_overlap(a: Any, b: Any, eps: float) -> bool:
    """``True`` iff the interiors of two simple polygons intersect.

    Either an edge of one passes through the interior of the other, or (no
    such edge) the boundaries only touch and one polygon may contain the
    other: then an interior point of one lies inside the other.
    """
    va, vb = polygon_vertices(a), polygon_vertices(b)
    if _bbox_apart(_bbox(va), _bbox(vb), eps):
        return False
    for verts, other in ((va, vb), (vb, va)):
        k = len(verts)
        for i in range(k):
            if segment_crosses_interior(verts[i], verts[(i + 1) % k], other, eps):
                return True
    if point_in_polygon(_interior_point(a), vb, eps) == INSIDE:
        return True
    if point_in_polygon(_interior_point(b), va, eps) == INSIDE:
        return True
    return False


def polygons_touch(a: Any, b: Any, eps: float) -> bool:
    """``True`` iff the closed boundaries of two polygons come within ``eps`` of each other."""
    va, vb = polygon_vertices(a), polygon_vertices(b)
    if _bbox_apart(_bbox(va), _bbox(vb), eps):
        return False
    ka, kb = len(va), len(vb)
    for i in range(ka):
        for j in range(kb):
            rel = segment_intersection(va[i], va[(i + 1) % ka], vb[j], vb[(j + 1) % kb], eps)
            if rel != SegmentRelation.DISJOINT:
                return True
    return False


# --------------------------------------------------------------------------- #
# validation
# --------------------------------------------------------------------------- #
def validate_instance(instance: Instance, eps: float | None = None, allow_touching: bool = True) -> list[str]:
    """List the semantic problems of ``instance`` (empty list = valid). See the module docstring."""
    if eps is None:
        eps = eps_for(instance)
    problems: list[str] = []
    obs = instance.obstacles
    for i, o in enumerate(obs):
        if not all(_in_box(v, instance.bounds, eps) for v in o.vertices):
            problems.append(f"obstacle {i} is not inside the bounds box")
    for i in range(len(obs)):
        for j in range(i + 1, len(obs)):
            if polygons_overlap(obs[i], obs[j], eps):
                problems.append(f"obstacles {i} and {j} have overlapping interiors")
            elif not allow_touching and polygons_touch(obs[i], obs[j], eps):
                problems.append(f"obstacles {i} and {j} touch")
    for name, p in (("start", instance.start), ("goal", instance.goal)):
        if not _in_box(p, instance.bounds, eps):
            problems.append(f"{name} {p.tolist()} is outside the bounds box")
        for i, o in enumerate(obs):
            loc = point_in_polygon(p, o, eps)
            if loc == INSIDE:
                problems.append(f"{name} {p.tolist()} is inside obstacle {i}")
            elif loc == BOUNDARY:
                problems.append(f"{name} {p.tolist()} is on the boundary of obstacle {i}")
    return problems


def check_instance(instance: Instance, eps: float | None = None, allow_touching: bool = True) -> None:
    """Raise ``ValueError`` listing all problems if :func:`validate_instance` finds any."""
    problems = validate_instance(instance, eps, allow_touching)
    if problems:
        raise ValueError("invalid instance: " + "; ".join(problems))
