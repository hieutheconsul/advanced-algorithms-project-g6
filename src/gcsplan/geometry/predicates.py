"""Robust-enough geometric predicates with the global relative ``EPS`` (W2-A2).

Every function takes ``eps`` explicitly: it is a **length** in workspace units,
normally ``eps_for(instance)`` (see :mod:`gcsplan.geometry.eps` and
``docs/schema.md`` §5). Nothing here hard-codes another tolerance.

Conventions
-----------
* ``orient(a, b, c, eps)`` is ``+1`` if ``c`` is to the left of the directed
  line ``a -> b`` (counter-clockwise turn), ``-1`` if to the right, and ``0``
  if ``c`` is within distance ``eps`` of that line (the determinant test is
  ``|cross(b - a, c - a)| <= eps * |b - a|``). If ``|b - a| <= eps`` the line
  is undefined and the triple counts as collinear.
* ``point_in_polygon`` returns one of :data:`INSIDE`, :data:`BOUNDARY`,
  :data:`OUTSIDE`. Points within ``eps`` of an edge are on the boundary.
* Points may be any length-2 sequence or numpy array. Polygons may be a
  :class:`~gcsplan.geometry.types.Polygon` or a ``(k, 2)`` array-like.

This module is the single place for orientation tests in the project (task
file §1 rule 4): other modules must import from here.
"""

from __future__ import annotations

import math
from enum import IntEnum
from typing import Any, Sequence

import numpy as np

__all__ = [
    "INSIDE",
    "BOUNDARY",
    "OUTSIDE",
    "Location",
    "SegmentRelation",
    "cross",
    "orient",
    "point_segment_distance",
    "on_segment",
    "point_in_polygon",
    "segment_intersection",
    "segments_intersect",
    "polygon_vertices",
]


class Location(IntEnum):
    """Result of :func:`point_in_polygon`."""

    OUTSIDE = -1
    BOUNDARY = 0
    INSIDE = 1


INSIDE = Location.INSIDE
BOUNDARY = Location.BOUNDARY
OUTSIDE = Location.OUTSIDE


class SegmentRelation(IntEnum):
    """Result of :func:`segment_intersection` for two closed segments.

    * ``DISJOINT``: no common point (farther apart than ``eps``).
    * ``PROPER``: they cross at a single point interior to both segments.
    * ``TOUCH``: one common point that is (within ``eps``) an endpoint of at
      least one of them (T-junction, shared endpoint, ...).
    * ``OVERLAP``: collinear with a common part of length ``> eps``.
    """

    DISJOINT = 0
    PROPER = 1
    TOUCH = 2
    OVERLAP = 3


# --------------------------------------------------------------------------- #
# helpers
# --------------------------------------------------------------------------- #
def polygon_vertices(poly: Any) -> list[tuple[float, float]]:
    """Vertices of ``poly`` as a list of ``(x, y)`` Python floats."""
    v = getattr(poly, "vertices", poly)
    return [(float(x), float(y)) for x, y in np.asarray(v, dtype=np.float64)]


def _xy(p: Any) -> tuple[float, float]:
    return float(p[0]), float(p[1])


def cross(o: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    """``cross(a - o, b - o)``: twice the signed area of triangle ``o a b``."""
    ox, oy = _xy(o)
    ax, ay = _xy(a)
    bx, by = _xy(b)
    return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox)


# --------------------------------------------------------------------------- #
# orientation / distance
# --------------------------------------------------------------------------- #
def _orient_xy(ax: float, ay: float, bx: float, by: float, cx: float, cy: float, eps: float) -> int:
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    if length <= eps:
        return 0
    det = dx * (cy - ay) - dy * (cx - ax)
    if abs(det) <= eps * length:
        return 0
    return 1 if det > 0.0 else -1


def orient(a: Sequence[float], b: Sequence[float], c: Sequence[float], eps: float) -> int:
    """Orientation of ``c`` w.r.t. the directed line ``a -> b``: ``+1`` left, ``-1`` right, ``0`` collinear.

    Collinear means ``dist(c, line(a, b)) <= eps``. If ``|b - a| <= eps`` the
    result is ``0``.
    """
    ax, ay = _xy(a)
    bx, by = _xy(b)
    cx, cy = _xy(c)
    return _orient_xy(ax, ay, bx, by, cx, cy, eps)


def _seg_dist_xy(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 == 0.0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / l2
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_segment_distance(p: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    """Euclidean distance from ``p`` to the closed segment ``ab``."""
    px, py = _xy(p)
    ax, ay = _xy(a)
    bx, by = _xy(b)
    return _seg_dist_xy(px, py, ax, ay, bx, by)


def on_segment(p: Sequence[float], a: Sequence[float], b: Sequence[float], eps: float) -> bool:
    """``True`` iff ``p`` is within ``eps`` of the closed segment ``ab`` (endpoints included)."""
    return point_segment_distance(p, a, b) <= eps


# --------------------------------------------------------------------------- #
# point in polygon
# --------------------------------------------------------------------------- #
def _pip_xy(px: float, py: float, verts: list[tuple[float, float]], eps: float) -> Location:
    k = len(verts)
    # 1. boundary (explicit, with eps)
    for i in range(k):
        ax, ay = verts[i]
        bx, by = verts[(i + 1) % k]
        if _seg_dist_xy(px, py, ax, ay, bx, by) <= eps:
            return BOUNDARY
    # 2. ray casting towards +x with the half-open rule (an edge counts if it
    #    straddles the horizontal line y = py with one end strictly above and
    #    the other at or below). The point is > eps from every edge, so the
    #    parity is well defined.
    inside = False
    for i in range(k):
        ax, ay = verts[i]
        bx, by = verts[(i + 1) % k]
        if (ay > py) != (by > py):
            x_cross = ax + (py - ay) * (bx - ax) / (by - ay)
            if x_cross > px:
                inside = not inside
    return INSIDE if inside else OUTSIDE


def point_in_polygon(p: Sequence[float], poly: Any, eps: float) -> Location:
    """Locate ``p`` w.r.t. a simple polygon: :data:`INSIDE`, :data:`BOUNDARY` or :data:`OUTSIDE`.

    ``BOUNDARY`` means within ``eps`` of some edge (vertices included). The
    remaining cases are decided by ray casting (crossing number, half-open
    rule), which is unambiguous because the point is then farther than
    ``eps`` from every edge. Works for convex and non-convex polygons and for
    either vertex orientation.
    """
    px, py = _xy(p)
    return _pip_xy(px, py, polygon_vertices(poly), eps)


# --------------------------------------------------------------------------- #
# segment / segment
# --------------------------------------------------------------------------- #
def segment_intersection(
    p1: Sequence[float], p2: Sequence[float], q1: Sequence[float], q2: Sequence[float], eps: float
) -> SegmentRelation:
    """Classify how the closed segments ``p1p2`` and ``q1q2`` meet (see :class:`SegmentRelation`)."""
    o1 = orient(p1, p2, q1, eps)
    o2 = orient(p1, p2, q2, eps)
    o3 = orient(q1, q2, p1, eps)
    o4 = orient(q1, q2, p2, eps)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return SegmentRelation.PROPER

    lp = math.dist(_xy(p1), _xy(p2))
    lq = math.dist(_xy(q1), _xy(q2))
    # Collinear case (both endpoints of the shorter one on the longer line).
    if (lp > eps and o1 == 0 and o2 == 0) or (lq > eps and o3 == 0 and o4 == 0) or (lp <= eps and lq <= eps):
        if lp >= lq:
            a, b, c, d = p1, p2, q1, q2
        else:
            a, b, c, d = q1, q2, p1, p2
        ax, ay = _xy(a)
        bx, by = _xy(b)
        L = math.hypot(bx - ax, by - ay)
        if L <= eps:
            return SegmentRelation.TOUCH if math.dist(_xy(a), _xy(c)) <= eps else SegmentRelation.DISJOINT
        ux, uy = (bx - ax) / L, (by - ay) / L
        sc = (float(c[0]) - ax) * ux + (float(c[1]) - ay) * uy
        sd = (float(d[0]) - ax) * ux + (float(d[1]) - ay) * uy
        lo, hi = max(0.0, min(sc, sd)), min(L, max(sc, sd))
        if hi - lo > eps:
            return SegmentRelation.OVERLAP
        if hi - lo >= -eps:
            return SegmentRelation.TOUCH
        return SegmentRelation.DISJOINT

    # Non-collinear: a touch happens iff an endpoint lies on the other segment.
    if (
        on_segment(q1, p1, p2, eps)
        or on_segment(q2, p1, p2, eps)
        or on_segment(p1, q1, q2, eps)
        or on_segment(p2, q1, q2, eps)
    ):
        return SegmentRelation.TOUCH
    return SegmentRelation.DISJOINT


def segments_intersect(
    p1: Sequence[float], p2: Sequence[float], q1: Sequence[float], q2: Sequence[float], eps: float
) -> bool:
    """``True`` iff the closed segments share a point (within ``eps``)."""
    return segment_intersection(p1, p2, q1, q2, eps) != SegmentRelation.DISJOINT
