"""Segment-vs-obstacle visibility tests (W2-A3).

Collision rule (Plan §4.1, ``docs/schema.md``): obstacles are **open** sets.
A segment may touch an obstacle boundary (graze a vertex, slide along an
edge) but must not pass through its interior.

:func:`segment_crosses_interior` decides this per polygon:

1. **Proper crossing.** If ``pq`` properly crosses an edge (both endpoints of
   each segment strictly on opposite sides of the other's line, by more than
   ``eps``), the crossing point is interior to an edge, so ``pq`` enters the
   interior there: return ``True``.
2. **Split and test midpoints.** Otherwise ``pq`` meets the boundary only at
   isolated contact points (vertices on ``pq``, ``p``/``q`` on an edge,
   near-degenerate line crossings) and along collinear overlaps, whose ends
   are again such points. Split ``pq`` at all contact parameters ``t``;
   each open piece then lies entirely inside or entirely outside the
   polygon, so it is enough to test its midpoint with
   :func:`~gcsplan.geometry.predicates.point_in_polygon`. A piece whose
   midpoint is ``INSIDE`` means the segment passes through the interior.

Step 2 is also what rejects a polygon's own interior diagonals (both
endpoints are vertices of the same obstacle, no edge is crossed, yet the
segment runs through the inside; Plan W3 Pitfalls), and what accepts a
segment sliding along an edge (the midpoint is on the boundary).

The test is symmetric in ``p`` and ``q``.

:func:`segment_is_free` applies it to every obstacle, checks the bounds box,
and adds a **slit check**: wherever ``pq`` slides along an obstacle edge or
the box boundary, free space must lie on at least one side (probed at
distance ``4 * eps``). Without it a path could leak through the zero-width
corridor along an edge shared by two touching obstacles, or along an
obstacle edge flush with the bounds box; both configurations are allowed by
``docs/schema.md``. In set terms, valid paths lie in the closure of the
interior of the free space, except that isolated pinch points (two
obstacles touching at a single point) remain passable, like any vertex
touch.
"""

from __future__ import annotations

import math
from typing import Any, Sequence

from .eps import eps_for
from .predicates import INSIDE, _orient_xy, _pip_xy, _seg_dist_xy, polygon_vertices

__all__ = ["segment_crosses_interior", "segment_is_free", "segment_in_bounds"]


def _crosses_interior_xy(
    px: float,
    py: float,
    qx: float,
    qy: float,
    verts: list[tuple[float, float]],
    eps: float,
    bbox: tuple[float, float, float, float] | None = None,
    overlaps: list[tuple[float, float]] | None = None,
) -> bool:
    """Core of :func:`segment_crosses_interior` on plain floats (used by the naive VG).

    If ``overlaps`` is a list, the parameter intervals ``(t0, t1)`` of ``pq``
    that run collinear along a polygon edge (length ``> eps``) are appended
    to it (used by the slit check of :func:`segment_is_free`).
    """
    if bbox is not None:
        xmin, ymin, xmax, ymax = bbox
        if (
            max(px, qx) < xmin - eps
            or min(px, qx) > xmax + eps
            or max(py, qy) < ymin - eps
            or min(py, qy) > ymax + eps
        ):
            return False

    dx, dy = qx - px, qy - py
    l2 = dx * dx + dy * dy
    length = math.sqrt(l2)
    if length <= eps:
        # Degenerate segment: a point. It "crosses" iff it lies strictly inside.
        return _pip_xy(px, py, verts, eps) == INSIDE

    ts: list[float] = [0.0, 1.0]
    k = len(verts)
    for i in range(k):
        ax, ay = verts[i]
        bx, by = verts[(i + 1) % k]
        o1 = _orient_xy(px, py, qx, qy, ax, ay, eps)
        o2 = _orient_xy(px, py, qx, qy, bx, by, eps)
        o3 = _orient_xy(ax, ay, bx, by, px, py, eps)
        o4 = _orient_xy(ax, ay, bx, by, qx, qy, eps)
        if o1 * o2 < 0 and o3 * o4 < 0:
            return True  # proper crossing of an edge interior
        if overlaps is not None and o1 == 0 and o2 == 0:
            ta = ((ax - px) * dx + (ay - py) * dy) / l2
            tb = ((bx - px) * dx + (by - py) * dy) / l2
            lo, hi = max(0.0, min(ta, tb)), min(1.0, max(ta, tb))
            if (hi - lo) * length > eps:
                overlaps.append((lo, hi))
        # contact points: polygon vertex a on pq (b is handled by the next edge)
        if _seg_dist_xy(ax, ay, px, py, qx, qy) <= eps:
            ts.append(((ax - px) * dx + (ay - py) * dy) / l2)
        # near-degenerate line/line crossing: add its parameter as an extra
        # split point (extra splits never change the answer, they only add
        # midpoints to test).
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if den != 0.0:
            t = ((ax - px) * ey - (ay - py) * ex) / den
            u = ((ax - px) * dy - (ay - py) * dx) / den
            slack = eps / max(math.hypot(ex, ey), eps)
            if 0.0 < t < 1.0 and -slack <= u <= 1.0 + slack:
                ts.append(t)

    ts = sorted(min(1.0, max(0.0, t)) for t in ts)
    min_dt = eps / length
    prev = ts[0]
    for t in ts[1:]:
        if t - prev > min_dt:
            tm = 0.5 * (prev + t)
            if _pip_xy(px + tm * dx, py + tm * dy, verts, eps) == INSIDE:
                return True
            prev = t
        # pieces shorter than eps are merged into the next one
    return False


def segment_crosses_interior(p: Sequence[float], q: Sequence[float], poly: Any, eps: float) -> bool:
    """``True`` iff the segment ``pq`` passes through the interior of the simple polygon ``poly``.

    Touching a vertex, sliding along an edge, or ending on the boundary does
    not count; a proper crossing of an edge, crossing exactly through a
    vertex into the inside, or a diagonal through the inside does. See the
    module docstring for the algorithm. ``poly`` may be a
    :class:`~gcsplan.geometry.types.Polygon` or a ``(k, 2)`` array-like.
    """
    verts = polygon_vertices(poly)
    xs = [v[0] for v in verts]
    ys = [v[1] for v in verts]
    return _crosses_interior_xy(
        float(p[0]), float(p[1]), float(q[0]), float(q[1]), verts, eps, (min(xs), min(ys), max(xs), max(ys))
    )


def segment_in_bounds(p: Sequence[float], q: Sequence[float], bounds: Sequence[float], eps: float) -> bool:
    """``True`` iff the segment lies in the closed box ``bounds`` (with ``eps`` slack).

    The box is convex, so checking both endpoints suffices.
    """
    xmin, ymin, xmax, ymax = (float(b) for b in bounds)
    return all(
        xmin - eps <= float(r[0]) <= xmax + eps and ymin - eps <= float(r[1]) <= ymax + eps for r in (p, q)
    )


def _side_is_free(x: float, y: float, bounds, polys, bboxes, eps: float) -> bool:
    xmin, ymin, xmax, ymax = bounds
    if not (xmin < x < xmax and ymin < y < ymax):
        return False
    for verts, (bx0, by0, bx1, by1) in zip(polys, bboxes):
        if bx0 <= x <= bx1 and by0 <= y <= by1 and _pip_xy(x, y, verts, eps) == INSIDE:
            return False
    return True


def _segment_free_xy(
    p: tuple[float, float],
    q: tuple[float, float],
    bounds: tuple[float, float, float, float],
    polys: list[list[tuple[float, float]]],
    bboxes: list[tuple[float, float, float, float]],
    eps: float,
) -> bool:
    """Core of :func:`segment_is_free` on plain floats (shared with the naive VG)."""
    if not segment_in_bounds(p, q, bounds, eps):
        return False
    px, py = p
    qx, qy = q
    overlaps: list[tuple[float, float]] = []
    for verts, bb in zip(polys, bboxes):
        if _crosses_interior_xy(px, py, qx, qy, verts, eps, bb, overlaps):
            return False
    length = math.hypot(qx - px, qy - py)
    if length <= eps:
        return True
    # pq lying on a side of the bounds box overlaps the box boundary entirely
    xmin, ymin, xmax, ymax = bounds
    if (
        (abs(px - xmin) <= eps and abs(qx - xmin) <= eps)
        or (abs(px - xmax) <= eps and abs(qx - xmax) <= eps)
        or (abs(py - ymin) <= eps and abs(qy - ymin) <= eps)
        or (abs(py - ymax) <= eps and abs(qy - ymax) <= eps)
    ):
        overlaps.append((0.0, 1.0))
    if not overlaps:
        return True
    # Slit check: on every stretch where pq slides along a boundary, at least
    # one side (at distance 4*eps) must be free space; otherwise pq runs in a
    # zero-width corridor (shared edge of two touching obstacles, or an
    # obstacle edge flush with the bounds box).
    ts = sorted({t for iv in overlaps for t in iv})
    nx_, ny_ = -(qy - py) / length * 4.0 * eps, (qx - px) / length * 4.0 * eps
    for a, b in zip(ts, ts[1:]):
        if (b - a) * length <= eps:
            continue
        tm = 0.5 * (a + b)
        if not any(lo <= tm <= hi for lo, hi in overlaps):
            continue
        mx, my = px + tm * (qx - px), py + tm * (qy - py)
        if not (
            _side_is_free(mx + nx_, my + ny_, bounds, polys, bboxes, eps)
            or _side_is_free(mx - nx_, my - ny_, bounds, polys, bboxes, eps)
        ):
            return False
    return True


def segment_is_free(p: Sequence[float], q: Sequence[float], instance: Any, eps: float | None = None) -> bool:
    """``True`` iff the path ``pq`` is valid in ``instance``.

    That is: ``pq`` stays in the closed bounds box, crosses no obstacle
    interior (:func:`segment_crosses_interior`), and does not run through a
    zero-width corridor: wherever ``pq`` slides along an obstacle edge or the
    box boundary, free space must lie on at least one side. The last rule
    stops paths from leaking along an edge shared by two touching obstacles,
    or along an obstacle edge that is flush with the bounds box (both are
    allowed by ``docs/schema.md``). Passing through a single pinch point
    where two obstacles touch is still allowed (it is a touch).

    ``eps`` defaults to ``eps_for(instance)``.
    """
    if eps is None:
        eps = eps_for(instance)
    polys = [polygon_vertices(o) for o in instance.obstacles]
    bboxes = [_poly_bbox(v) for v in polys]
    return _segment_free_xy(
        (float(p[0]), float(p[1])), (float(q[0]), float(q[1])), tuple(instance.bounds), polys, bboxes, eps
    )


def _poly_bbox(v: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [a for a, _ in v]
    ys = [b for _, b in v]
    return min(xs), min(ys), max(xs), max(ys)
