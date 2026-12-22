"""FPP-lite: a small, own re-implementation of the *idea* of Fast Path Planning
(Marcucci, Nobel, Tedrake, Boyd, IEEE T-RO 2024) used as the scaling reference
of the paper reproduction (W5-B6). It is **not** FPP: no Bézier smooth phase,
no preprocessing SOCP over all intersections, no dual-based repair. Only the
polygonal phase is mimicked:

1. **Offline (query-independent)**: the *line graph* of the region graph. Its
   nodes are the adjacencies ``k = {i, j}`` of the cover (one node per pair of
   intersecting regions); two nodes are joined, with label ``r``, when they
   share region ``r``. Each node gets a representative point ``p_k``: the
   midpoint of the shared facet, or the mean of the overlap polygon's vertices.
2. **Online**: ``s`` is joined to every node that contains a start region and
   ``t`` to every node that contains a goal region. Then alternate

   * *discrete step*: Dijkstra from ``s`` to ``t`` with edge weights
     ``||p_a - p_b||`` (own binary-heap implementation), giving the region
     sequence ``v_1..v_m`` (the labels along the path);
   * *convex step*: the restriction SOCP along that sequence
     (:func:`gcsplan.gcs.restriction.solve_restriction`), whose waypoint
     ``x_i`` lies in ``X_{v_i} ∩ X_{v_{i+1}}``, i.e. on node ``k_i``; set
     ``p_{k_i} := x_i``.

   until the region sequence repeats or ``max_iter`` iterations are done. The
   shortest restriction found is returned. Every returned polyline lies in the
   cover, so its length is an upper bound (like the GCS UB), with no lower
   bound or optimality certificate.

Works on any :class:`~gcsplan.gcs.graph.GCSGraph` (boxes are the intended
cover; exact partitions work too).
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .graph import GCSGraph
from .restriction import solve_restriction

DEFAULT_MAX_ITER = 10


@dataclass
class LineGraph:
    """Offline line graph of a cover: node ``k`` = adjacency ``k`` of the decomposition."""

    pairs: np.ndarray  # (m, 2) region ids of node k
    points: np.ndarray  # (m, 2) representative point of node k
    nbrs: list[list[tuple[int, int]]]  # node -> [(other node, shared region)]
    by_region: list[list[int]]  # region -> nodes containing it
    build_time_s: float = 0.0


@dataclass
class FPPResult:
    status: str  # "found" (a path was found), "disconnected", "failed"
    length: float
    waypoints: np.ndarray | None
    regions: list[int] | None
    n_iter: int = 0
    offline_time_s: float = 0.0
    online_time_s: float = 0.0
    socp_time_s: float = 0.0  # restriction solver time (summed)
    dijkstra_time_s: float = 0.0
    history: list[float] = field(default_factory=list)  # UB after each iteration


def _node_point(adj: Any) -> np.ndarray:
    if adj.facet is not None:
        return np.asarray(adj.facet, dtype=np.float64).mean(axis=0)
    if adj.overlap is not None and len(adj.overlap):
        return np.asarray(adj.overlap, dtype=np.float64).mean(axis=0)
    raise ValueError(f"adjacency ({adj.i}, {adj.j}) has neither a facet nor an overlap polygon")


def build_line_graph(g: GCSGraph) -> LineGraph:
    """Offline step: line graph of ``g``'s region adjacencies."""
    t0 = time.perf_counter()
    dec = g.decomposition
    m = len(dec.adjacency)
    pairs = np.array([[a.i, a.j] for a in dec.adjacency], dtype=np.int64).reshape(m, 2)
    points = np.array([_node_point(a) for a in dec.adjacency], dtype=np.float64).reshape(m, 2)
    by_region: list[list[int]] = [[] for _ in range(dec.n_regions)]
    for k, (i, j) in enumerate(pairs.tolist()):
        by_region[i].append(k)
        by_region[j].append(k)
    nbrs: list[list[tuple[int, int]]] = [[] for _ in range(m)]
    for r, ks in enumerate(by_region):
        for a in range(len(ks)):
            for b in range(a + 1, len(ks)):
                nbrs[ks[a]].append((ks[b], r))
                nbrs[ks[b]].append((ks[a], r))
    return LineGraph(pairs, points, nbrs, by_region, time.perf_counter() - t0)


def _dijkstra(lg: LineGraph, pts: np.ndarray, start: np.ndarray, goal: np.ndarray,
              start_regions: list[int], goal_regions: list[int]) -> list[int] | None:
    """Region sequence of the shortest s-t path in the line graph (``None`` if disconnected)."""
    m = len(lg.pairs)
    S, T = m, m + 1
    goal_set = set(goal_regions)
    dist = {S: 0.0}
    prev: dict[int, tuple[int, int]] = {}  # node -> (previous node, shared region)
    heap = [(0.0, S)]
    done: set[int] = set()

    def pos(u: int) -> np.ndarray:
        return start if u == S else goal if u == T else pts[u]

    while heap:
        d, u = heapq.heappop(heap)
        if u in done:
            continue
        done.add(u)
        if u == T:
            break
        if u == S:
            out = [(k, r) for r in start_regions for k in lg.by_region[r]]
            out += [(T, r) for r in start_regions if r in goal_set]
        else:
            out = list(lg.nbrs[u]) + [(T, int(r)) for r in lg.pairs[u] if int(r) in goal_set]
        pu = pos(u)
        for v, r in out:
            if v in done:
                continue
            nd = d + float(np.hypot(*(pos(v) - pu)))
            if nd < dist.get(v, math.inf):
                dist[v] = nd
                prev[v] = (u, r)
                heapq.heappush(heap, (nd, v))
    if T not in done:
        return None
    seq: list[int] = []
    v = T
    while v != S:
        u, r = prev[v]
        seq.append(r)
        v = u
    return seq[::-1]


def _node_of(lg: LineGraph, a: int, b: int) -> int:
    for k in lg.by_region[a]:
        if b in lg.pairs[k]:
            return k
    raise KeyError((a, b))


def fpp_lite(g: GCSGraph, *, line_graph: LineGraph | None = None, max_iter: int = DEFAULT_MAX_ITER,
             restriction_kw: dict[str, Any] | None = None) -> FPPResult:
    """Run FPP-lite on ``g`` (see the module docstring). ``line_graph`` reuses an offline build."""
    lg = line_graph if line_graph is not None else build_line_graph(g)
    t0 = time.perf_counter()
    res = FPPResult("disconnected", math.inf, None, None, offline_time_s=lg.build_time_s)
    if not g.start_regions or not g.goal_regions:
        res.online_time_s = time.perf_counter() - t0
        return res
    pts = lg.points.copy()
    seen: set[tuple[int, ...]] = set()
    best = None
    for it in range(max_iter):
        td = time.perf_counter()
        seq = _dijkstra(lg, pts, g.start, g.goal, g.start_regions, g.goal_regions)
        res.dijkstra_time_s += time.perf_counter() - td
        if seq is None:
            break
        # drop immediate repeats (s -> region r -> t through the same region twice cannot occur,
        # but keep the sequence clean for the restriction)
        clean = [seq[0]] + [r for p, r in zip(seq, seq[1:]) if r != p]
        key = tuple(clean)
        if key in seen:
            break
        seen.add(key)
        res.n_iter = it + 1
        rr = solve_restriction(g, clean, **(restriction_kw or {}))
        res.socp_time_s += rr.solve_time_s
        if rr.waypoints is None:
            res.history.append(math.inf)
            break
        res.history.append(rr.UB)
        if best is None or rr.UB < best.UB:
            best = rr
        for i in range(len(clean) - 1):
            pts[_node_of(lg, clean[i], clean[i + 1])] = rr.waypoints[i + 1]
    res.online_time_s = time.perf_counter() - t0
    if best is not None:
        res.status, res.length, res.waypoints, res.regions = "found", best.UB, best.waypoints, best.regions
    elif res.n_iter:
        res.status = "failed"
    return res


__all__ = ["FPPResult", "LineGraph", "build_line_graph", "fpp_lite"]
