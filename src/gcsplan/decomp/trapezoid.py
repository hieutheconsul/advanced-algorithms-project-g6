"""Trapezoidal (vertical-sweep) decomposition of the free space (W4-B4).

Algorithm
---------
1. **Slab boundaries.** Collect the x-coordinates of every obstacle vertex and
   of the two vertical box sides (plus optional forced cuts, below). Values
   closer than the instance ``eps`` are snapped into one cluster (first value
   wins), so vertices that share an x-coordinate (mazes, axis-aligned walls)
   produce one boundary, and the slabs between consecutive boundaries are all
   wider than ``eps``.
2. **Slabs.** No vertex lies strictly inside a slab, so every non-vertical
   obstacle edge either spans the whole slab or misses it. At the slab
   mid-line the spanning edges are sorted by height; walking up from the box
   bottom with an "inside-obstacle" depth counter (+1 on an edge with the
   obstacle above it, -1 on an edge with the obstacle below; CCW obstacles,
   so a left-to-right edge has the obstacle above) gives the free intervals.
   Each free interval is a trapezoid ``(lo_edge, hi_edge)`` bounded by two
   edge lines (or the box bottom/top) and the two slab walls. Intervals not
   wider than ``eps`` at the mid-line are dropped: this is where two touching
   obstacles (a shared horizontal seam) or an obstacle flush with the box
   produce no free space, i.e. the **slit rule** of ``docs/review_queue.md``
   holds automatically.
3. **Merge (trapezoidal map).** A slab trapezoid is glued to the one in the
   previous slab with the *same* ``(lo_edge, hi_edge)`` pair. Both edges then
   pass through the boundary ``x`` without ending there, so no vertex lies
   between them on that vertical line, i.e. no vertical extension crosses the
   piece: the merged pieces are exactly the trapezoids of the classical
   trapezoidal map (vertical extensions from every vertex up and down to the
   first obstacle or box side), and there are at most ``3n + 1`` of them for
   ``n`` vertices (de Berg et al., Lemma 6.2). The union of two such slab
   pieces is convex because it is bounded by the same two lines. With
   ``merge=False`` the raw slab decomposition (``O(n^2)`` pieces) is returned.

Degeneracies (documented decisions)
-----------------------------------
* **Vertical edges** never span a slab, so they are skipped in step 2; their
  endpoints still define boundaries. A vertical obstacle edge on a boundary
  ``x`` has obstacle on one side, so no free piece on that side covers it and
  the adjacency test (next section) never connects across it.
* **Shared x-coordinates** collapse into one boundary (step 1). Vertices
  sharing ``x`` therefore cut together; this gives fewer, not more, pieces.
* **Near-vertical edges** (``|dx| <= eps`` after snapping) are treated as vertical.
* **A vertex lying on another obstacle's edge** (touching obstacles): the edge
  continues through the vertex's ``x``, so the merge glues across it, which is
  correct (the vertex is not a corner of the free space on that side).
* **Corner-touching obstacles** (two obstacles sharing one vertex): the two
  free pieces on either side meet in a single point, which is **not** an
  adjacency (corner-touch rule of :mod:`.adjacency`). A path through that
  pinch point exists for the visibility-graph oracle but not for GCS, so
  ``UB > L*`` is possible there (see tests).

Region-count knob
-----------------
``n_cuts`` adds that many evenly spaced vertical cut lines between the box
sides. They are slab boundaries across which pieces are **not** merged, so the
region count grows roughly linearly in ``n_cuts`` (for E4's region-count axis).

Adjacency
---------
Pieces only touch along slab boundaries (top/bottom sides lie on obstacle
edges or the box). For every boundary ``x``, the pieces ending at ``x`` and the
pieces starting at ``x`` are each sorted by height and their vertical sides
``[lo(x), hi(x)]`` are intersected with a two-pointer sweep; an overlap longer
than ``eps`` is an :class:`~.region.AdjEdge` with that vertical facet. This is
T-junction-safe by construction and matches
:func:`.adjacency.adjacency_by_geometry` (checked in the tests).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from ..geometry import Instance, eps_for
from .region import AdjEdge, ConvexRegion, Decomposition

BOTTOM = -1  # pseudo edge id: the box bottom
TOP = -2  # pseudo edge id: the box top


@dataclass
class _Piece:
    lo: int
    hi: int
    x0: int  # boundary index of the left side
    x1: int  # boundary index of the right side


def _snap(xs: np.ndarray, eps: float) -> tuple[np.ndarray, np.ndarray]:
    """Cluster sorted unique values within ``eps``; returns ``(reps, index_of)`` for ``xs``."""
    order = np.argsort(xs, kind="stable")
    reps: list[float] = []
    idx = np.empty(len(xs), dtype=np.int64)
    for k in order:
        x = float(xs[k])
        if not reps or x - reps[-1] > eps:
            reps.append(x)
        idx[k] = len(reps) - 1
    return np.array(reps, dtype=np.float64), idx


def trapezoid_decomposition(
    inst: Instance, *, merge: bool = True, n_cuts: int = 0, validate: bool = False
) -> Decomposition:
    """Trapezoidal decomposition of ``inst``'s free space (``kind="trapezoid"``).

    ``merge=False`` returns the slab decomposition. ``n_cuts`` forced vertical
    cuts refine the map (region-count knob). ``validate=True`` also checks the
    area against shapely's free space and records it in ``stats``.

    ``stats``: ``n_regions``, ``n_edges``, ``n_slabs``, ``n_slab_pieces``,
    ``n_boundaries``, ``n_vertical_edges``, ``n_cuts``, ``n_dropped``
    (degenerate pieces rejected by :class:`ConvexRegion`, expected 0),
    ``build_time_s``. ``data["pieces"]`` lists ``(lo_edge, hi_edge, xL, xR)``
    and ``data["edges"]`` the ``(E, 4)`` edge array ``x0, y0, x1, y1`` (x0 < x1).
    """
    t0 = time.perf_counter()
    eps = eps_for(inst)
    xmin, ymin, xmax, ymax = inst.bounds

    # -- edges and boundaries --------------------------------------------- #
    raw_x = [xmin, xmax]
    cut_x: list[float] = []
    if n_cuts > 0:
        cut_x = [xmin + (xmax - xmin) * (k + 1) / (n_cuts + 1) for k in range(n_cuts)]
    segs: list[tuple[float, float, float, float, int]] = []  # x0, y0, x1, y1, delta
    for poly in inst.obstacles:
        v = poly.vertices
        raw_x.extend(v[:, 0].tolist())
        k = len(v)
        for i in range(k):
            p, q = v[i], v[(i + 1) % k]
            if q[0] >= p[0]:
                segs.append((float(p[0]), float(p[1]), float(q[0]), float(q[1]), +1))  # obstacle above
            else:
                segs.append((float(q[0]), float(q[1]), float(p[0]), float(p[1]), -1))  # obstacle below
    all_x = np.array(raw_x + cut_x, dtype=np.float64)
    X, _ = _snap(all_x, eps)
    X = X[(X >= xmin - eps) & (X <= xmax + eps)]
    X[0], X[-1] = xmin, xmax
    forced = np.zeros(len(X), dtype=bool)
    for c in cut_x:
        forced[int(np.argmin(np.abs(X - c)))] = True

    def bidx(x: float) -> int:
        return int(np.argmin(np.abs(X - x)))

    E = np.array([s[:4] for s in segs], dtype=np.float64).reshape(-1, 4)
    delta = np.array([s[4] for s in segs], dtype=np.int64)
    if len(E):
        bx0 = np.array([bidx(x) for x in E[:, 0]], dtype=np.int64)
        bx1 = np.array([bidx(x) for x in E[:, 2]], dtype=np.int64)
    else:
        bx0 = bx1 = np.empty(0, dtype=np.int64)
    vertical = bx0 == bx1
    n_vertical = int(np.count_nonzero(vertical))

    def y_at(e: int, x: float) -> float:
        if e == BOTTOM:
            return ymin
        if e == TOP:
            return ymax
        x0, y0, x1, y1 = E[e]
        if x <= x0:
            return float(y0)
        if x >= x1:
            return float(y1)
        return float(y0 + (y1 - y0) * (x - x0) / (x1 - x0))

    # -- slabs + merge ---------------------------------------------------- #
    pieces: list[_Piece] = []
    open_prev: dict[tuple[int, int], int] = {}
    n_slab_pieces = 0
    for k in range(len(X) - 1):
        xa, xb = float(X[k]), float(X[k + 1])
        xm = 0.5 * (xa + xb)
        act = np.flatnonzero((~vertical) & (bx0 <= k) & (bx1 >= k + 1))
        if len(act):
            x0, y0, x1, y1 = E[act].T
            ym = y0 + (y1 - y0) * (xm - x0) / (x1 - x0)
            order = np.lexsort((delta[act], ym))  # ties: -1 before +1
            act, ym = act[order], ym[order]
        else:
            ym = np.empty(0)
        intervals: list[tuple[int, int]] = []
        depth, cur, cur_y = 0, BOTTOM, ymin
        for e, y in zip(act.tolist(), ym.tolist()):
            d = int(delta[e])
            if d > 0:
                if depth == 0 and y - cur_y > eps:
                    intervals.append((cur, e))
                depth += 1
            else:
                depth -= 1
                if depth == 0:
                    cur, cur_y = e, y
        if depth == 0 and ymax - cur_y > eps:
            intervals.append((cur, TOP))
        n_slab_pieces += len(intervals)
        open_now: dict[tuple[int, int], int] = {}
        for key in intervals:
            p = open_prev.get(key)
            if merge and p is not None and not forced[k]:
                pieces[p].x1 = k + 1
                open_now[key] = p
            else:
                pieces.append(_Piece(key[0], key[1], k, k + 1))
                open_now[key] = len(pieces) - 1
        open_prev = open_now

    # -- regions ---------------------------------------------------------- #
    regions: list[ConvexRegion] = []
    kept: list[_Piece] = []
    n_dropped = 0
    for pc in pieces:
        xa, xb = float(X[pc.x0]), float(X[pc.x1])
        pts = [(xa, y_at(pc.lo, xa)), (xb, y_at(pc.lo, xb))]
        if y_at(pc.hi, xb) - pts[1][1] > eps:
            pts.append((xb, y_at(pc.hi, xb)))
        if y_at(pc.hi, xa) - pts[0][1] > eps:
            pts.append((xa, y_at(pc.hi, xa)))
        try:
            regions.append(ConvexRegion.from_vertices(pts, eps=eps, check_convex=True))
            kept.append(pc)
        except ValueError:
            n_dropped += 1

    # -- adjacency across boundaries --------------------------------------- #
    ends: dict[int, list[int]] = {}
    starts: dict[int, list[int]] = {}
    for r, pc in enumerate(kept):
        ends.setdefault(pc.x1, []).append(r)
        starts.setdefault(pc.x0, []).append(r)
    adjacency: list[AdjEdge] = []
    for k in sorted(set(ends) & set(starts)):
        x = float(X[k])
        L = sorted(((y_at(kept[r].lo, x), y_at(kept[r].hi, x), r) for r in ends[k]))
        R = sorted(((y_at(kept[r].lo, x), y_at(kept[r].hi, x), r) for r in starts[k]))
        i = j = 0
        while i < len(L) and j < len(R):
            lo = max(L[i][0], R[j][0])
            hi = min(L[i][1], R[j][1])
            if hi - lo > eps:
                a, b = sorted((L[i][2], R[j][2]))
                facet = np.array([[x, lo], [x, hi]], dtype=np.float64)
                facet.setflags(write=False)
                adjacency.append(AdjEdge(a, b, "facet", facet, None))
            if L[i][1] < R[j][1]:
                i += 1
            else:
                j += 1
    adjacency.sort(key=lambda e: (e.i, e.j))

    stats = {
        "n_regions": len(regions),
        "n_edges": len(adjacency),
        "n_slabs": len(X) - 1,
        "n_slab_pieces": n_slab_pieces,
        "n_boundaries": len(X),
        "n_vertical_edges": n_vertical,
        "n_cuts": int(n_cuts),
        "merge": bool(merge),
        "n_dropped": n_dropped,
    }
    if validate:
        free = inst.free_space().area
        tot = float(sum(r.area for r in regions))
        stats["free_area"] = float(free)
        stats["area_rel_err"] = abs(tot - free) / free if free > 0 else 0.0
    stats["build_time_s"] = time.perf_counter() - t0
    data = {"pieces": [(p.lo, p.hi, float(X[p.x0]), float(X[p.x1])) for p in kept], "edges": E, "boundaries": X}
    return Decomposition(regions, adjacency, "trapezoid", eps, stats, data, exact=True)
