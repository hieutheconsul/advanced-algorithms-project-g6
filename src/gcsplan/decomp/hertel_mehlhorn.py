"""Hertel-Mehlhorn convex decomposition of the free space (W3-B1).

Algorithm (Hertel & Mehlhorn 1983)
----------------------------------
1. Build the constrained Delaunay triangulation (:func:`.cdt.cdt`) of the free
   space. Every triangle starts as its own piece (a CCW cycle of global vertex
   ids).
2. The **diagonals** are the interior edges: edges shared by two triangles that
   are not constrained segments (obstacle or box edges output by ``triangle``).
3. Visit the diagonals in a fixed order and remove a diagonal when the union of
   the two pieces on its sides is still convex, i.e. no vertex of the merged
   cycle is reflex: ``orient(prev, v, next, eps) >= 0`` for every vertex, with
   ``orient`` from :mod:`gcsplan.geometry.predicates` and ``eps`` the instance
   tolerance. Only the two diagonal endpoints can change, but checking the
   whole (small) cycle is just as cheap and also covers the degenerate
   collinear-chain case below. Collinear vertices (``orient == 0``) are allowed;
   :class:`~.region.ConvexRegion` keeps them in the V-form and ``vertex_ids``
   but merges their facets into one H-row.

**Order (deterministic):** diagonal length descending, ties by the sorted
vertex-id pair ascending. Long diagonals first tends to merge the large
"skinny" CDT triangles across their long sides, which empirically gives fewer
pieces than an arbitrary order; any order keeps the theoretical guarantee.

**Quality bound:** each remaining diagonal is *essential* (removing it creates
a reflex vertex at one of its endpoints). Hertel and Mehlhorn show the result
has at most ``4 * OPT`` pieces, where ``OPT`` is the minimum number of convex
pieces in a decomposition without Steiner points; for a polygon with ``r``
reflex vertices it also has at most ``2r + 1`` pieces (simple polygon).

**Degenerate case.** With Steiner points (``max_area`` / ``quality``) an
interior vertex ``b`` can end up with only two pieces around it, which share
two collinear edges ``a-b`` and ``b-c``. Merging across ``a-b`` then leaves the
spike ``c, b, c`` in the spliced cycle; spikes are cut off ("antenna removal")
so ``b`` disappears and ``b-c`` becomes internal (it is skipped later).

Adjacency
---------
Every piece boundary consists of original CDT edges, so the partition is
edge-to-edge and :func:`.adjacency.adjacency_by_vertex_ids` applies. Two
pieces may share a collinear chain of several CDT edges (T-junction-free but
multi-edge); those duplicate pairs are merged into one :class:`~.region.AdjEdge`
whose facet spans the whole chain.
"""

from __future__ import annotations

import math
import time
from typing import Sequence

import numpy as np

from ..geometry import Instance, eps_for
from ..geometry.predicates import orient
from .adjacency import adjacency_by_vertex_ids
from .cdt import STEINER, CDTResult, cdt
from .region import AdjEdge, ConvexRegion, Decomposition


def _find(parent: list[int], x: int) -> int:
    while parent[x] != x:
        parent[x] = parent[parent[x]]
        x = parent[x]
    return x


def _remove_antennas(cycle: list[int]) -> list[int]:
    """Cut spikes ``x, y, x`` (cyclic) down to ``x`` until none is left."""
    c = list(cycle)
    changed = True
    while changed and len(c) >= 3:
        changed = False
        k = len(c)
        for i in range(k):
            if c[(i - 1) % k] == c[(i + 1) % k]:
                # drop c[i] and the duplicate c[i+1]
                drop = {i, (i + 1) % k}
                c = [v for n, v in enumerate(c) if n not in drop]
                changed = True
                break
    return c


def _splice(p: list[int], q: list[int], u: int, v: int) -> list[int] | None:
    """Union of CCW cycles ``p`` and ``q`` across their common edge ``{u, v}``.

    ``p`` traverses the edge as ``a -> b``, ``q`` as ``b -> a``. The result is
    ``p`` from ``b`` around to ``a``, then ``q`` strictly between ``a`` and ``b``.
    Returns ``None`` if the edge is not found with opposite orientations.
    """
    kp, kq = len(p), len(q)
    ip = next((i for i in range(kp) if {p[i], p[(i + 1) % kp]} == {u, v}), None)
    if ip is None:
        return None
    a, b = p[ip], p[(ip + 1) % kp]
    iq = next((i for i in range(kq) if q[i] == b and q[(i + 1) % kq] == a), None)
    if iq is None:
        return None
    out = [p[(ip + 1 + t) % kp] for t in range(kp)]  # b ... a
    out += [q[(iq + 2 + t) % kq] for t in range(kq - 2)]  # after a ... before b
    return out


def _is_convex_cycle(cycle: Sequence[int], verts: np.ndarray, eps: float) -> bool:
    k = len(cycle)
    if k < 3 or len(set(cycle)) != k:
        return False
    for i in range(k):
        if orient(verts[cycle[i - 1]], verts[cycle[i]], verts[cycle[(i + 1) % k]], eps) < 0:
            return False
    return True


def merge_triangles(res: CDTResult, eps: float) -> tuple[list[list[int]], int]:
    """Run the greedy HM merge on a CDT. Returns ``(pieces, n_diagonals)``:
    each piece a CCW cycle of global vertex ids (sorted by smallest triangle
    index for determinism), and the number of candidate diagonals."""
    tris = res.triangles
    verts = res.vertices
    constrained = {(min(int(a), int(b)), max(int(a), int(b))) for a, b in res.segments}
    owners: dict[tuple[int, int], list[int]] = {}
    for t, (a, b, c) in enumerate(tris.tolist()):
        for x, y in ((a, b), (b, c), (c, a)):
            owners.setdefault((min(x, y), max(x, y)), []).append(t)
    diagonals = [(e, ts) for e, ts in owners.items() if len(ts) == 2 and e not in constrained]

    def length(e: tuple[int, int]) -> float:
        d = verts[e[0]] - verts[e[1]]
        return math.hypot(float(d[0]), float(d[1]))

    diagonals.sort(key=lambda item: (-length(item[0]), item[0]))

    parent = list(range(len(tris)))
    poly: dict[int, list[int]] = {t: [int(x) for x in tri] for t, tri in enumerate(tris.tolist())}
    for (u, v), (t1, t2) in diagonals:
        r1, r2 = _find(parent, t1), _find(parent, t2)
        if r1 == r2:
            continue  # already internal (collinear-chain spike removed earlier)
        merged = _splice(poly[r1], poly[r2], u, v)
        if merged is None:
            continue
        merged = _remove_antennas(merged)
        if not _is_convex_cycle(merged, verts, eps):
            continue
        root, child = (r1, r2) if r1 < r2 else (r2, r1)
        parent[child] = root
        poly[root] = merged
        del poly[child]
    pieces = [poly[r] for r in sorted(poly)]
    return pieces, len(diagonals)


def _merge_duplicate_pairs(edges: list[AdjEdge]) -> list[AdjEdge]:
    """Combine AdjEdges with the same ``(i, j)`` (collinear shared chains) into one
    facet spanning the extreme points of the chain."""
    groups: dict[tuple[int, int], list[AdjEdge]] = {}
    for e in edges:
        groups.setdefault((e.i, e.j), []).append(e)
    out: list[AdjEdge] = []
    for (i, j), es in sorted(groups.items()):
        if len(es) == 1:
            out.append(es[0])
            continue
        pts = np.concatenate([e.facet for e in es], axis=0)
        d = pts - pts[0]
        p = pts[int(np.argmax(np.hypot(d[:, 0], d[:, 1])))]
        d = pts - p
        q = pts[int(np.argmax(np.hypot(d[:, 0], d[:, 1])))]
        facet = np.array([p, q], dtype=np.float64)
        facet.setflags(write=False)
        out.append(AdjEdge(i, j, "facet", facet, None))
    return out


def hertel_mehlhorn(
    inst: Instance, max_area: float | None = None, quality: bool = False, min_angle: float | None = None
) -> Decomposition:
    """Hertel-Mehlhorn decomposition of ``inst``'s free space (``kind="hm"``).

    Keyword arguments are passed to :func:`.cdt.cdt` (default: no Steiner
    points). ``stats``: ``n_regions``, ``n_edges``, ``n_cdt_triangles``,
    ``n_diagonals`` (candidate interior edges), ``n_removed`` (diagonals
    removed), ``n_vertices``, ``n_steiner``, ``flags``, ``build_time_s``.
    ``data["cdt"]`` is the :class:`.cdt.CDTResult` and ``data["pieces"]`` the
    vertex-id cycles. The result is an exact partition at most ``4 * OPT``
    pieces large (see the module docstring).
    """
    t0 = time.perf_counter()
    eps = eps_for(inst)
    res = cdt(inst, max_area=max_area, quality=quality, min_angle=min_angle)
    pieces, n_diag = merge_triangles(res, eps)
    regions = [ConvexRegion.from_vertices(res.vertices[p], vertex_ids=p, eps=eps, check_convex=True) for p in pieces]
    adjacency = _merge_duplicate_pairs(adjacency_by_vertex_ids(regions, res.vertices))
    build = time.perf_counter() - t0
    stats = {
        "n_regions": len(regions),
        "n_edges": len(adjacency),
        "n_cdt_triangles": res.n_triangles,
        "n_diagonals": n_diag,
        "n_removed": res.n_triangles - len(regions),
        "n_vertices": len(res.vertices),
        "n_steiner": int(np.count_nonzero(res.vertex_source[:, 0] == STEINER)),
        "flags": res.flags,
        "build_time_s": build,
    }
    return Decomposition(regions, adjacency, "hm", eps, stats, {"cdt": res, "pieces": pieces}, exact=True)
