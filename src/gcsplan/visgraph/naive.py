"""Naive O(n^3) visibility graph (W2-A5). Keep it forever: it is the oracle of
the W3 rotational sweep and the "naive" curve of E2.

Nodes are all obstacle vertices (in :meth:`Instance.all_vertices` order,
labelled ``(obstacle_id, vertex_id)``), then the start ``'s'`` and the goal
``'g'``. Two nodes ``u, v`` are joined, with weight ``||u - v||``, iff the
segment ``uv`` is free: it stays in the bounds box and crosses no obstacle
interior (:func:`~gcsplan.geometry.visibility.segment_crosses_interior`
against every obstacle, i.e. every edge). Touching is allowed.

Same-polygon interior diagonals (both endpoints on one obstacle, crossing
no edge, but running through the inside) are removed by the midpoint test
inside ``segment_crosses_interior``; polygon edges themselves are kept
(their midpoint is on the boundary). By de Berg Lemma 15.1 (Plan §4.2) a
shortest path is a polyline through these nodes, so A* on this graph gives
``L*``.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Hashable

import numpy as np

from ..geometry.eps import eps_for
from ..geometry.predicates import polygon_vertices
from ..geometry.visibility import _poly_bbox, _segment_free_xy
from .astar import astar

__all__ = ["VisGraph", "build_visgraph_naive", "shortest_path_naive"]


@dataclass
class VisGraph:
    """Visibility graph.

    ``coords``: ``(N, 2)`` float64 node coordinates. ``labels[i]`` is
    ``(obstacle_id, vertex_id)`` for obstacle vertices, or ``'s'`` / ``'g'``.
    ``adj[i]`` is a list of ``(j, weight)``, symmetric. ``s`` and ``g`` are the
    node indices of start and goal (``N-2`` and ``N-1``).
    """

    coords: np.ndarray
    labels: list[Hashable]
    adj: dict[int, list[tuple[int, float]]]
    s: int
    g: int
    stats: dict[str, Any] = field(default_factory=dict)

    @property
    def n_nodes(self) -> int:
        return len(self.labels)

    @property
    def n_edges(self) -> int:
        return sum(len(v) for v in self.adj.values()) // 2

    def edges(self) -> list[tuple[int, int]]:
        """Undirected edge list ``(i, j)`` with ``i < j``, sorted."""
        return sorted((i, j) for i, nb in self.adj.items() for j, _ in nb if i < j)

    def edge_set(self) -> set[frozenset]:
        """Edges as label pairs, independent of node numbering (for comparing with the sweep)."""
        return {frozenset((self.labels[i], self.labels[j])) for i, j in self.edges()}


def build_visgraph_naive(instance: Any, eps: float | None = None) -> VisGraph:
    """Build the visibility graph by testing every node pair against every obstacle."""
    if eps is None:
        eps = eps_for(instance)
    t0 = time.perf_counter()
    pts, idx = instance.all_vertices()
    coords = np.vstack([pts, instance.start[None, :], instance.goal[None, :]])
    labels: list[Hashable] = [(int(o), int(v)) for o, v in idx] + ["s", "g"]
    n = len(labels)
    polys = [polygon_vertices(o) for o in instance.obstacles]
    bboxes = [_poly_bbox(v) for v in polys]
    bounds = tuple(instance.bounds)
    xy = [(float(x), float(y)) for x, y in coords]

    adj: dict[int, list[tuple[int, float]]] = {i: [] for i in range(n)}
    tests = 0
    for i in range(n):
        pxy = xy[i]
        for j in range(i + 1, n):
            qxy = xy[j]
            tests += 1
            free = _segment_free_xy(pxy, qxy, bounds, polys, bboxes, eps)
            if free:
                w = math.hypot(qxy[0] - pxy[0], qxy[1] - pxy[1])
                adj[i].append((j, w))
                adj[j].append((i, w))
    stats = {
        "n_nodes": n,
        "n_edges": sum(len(v) for v in adj.values()) // 2,
        "n_pair_tests": tests,
        "build_time_s": time.perf_counter() - t0,
        "eps": eps,
    }
    return VisGraph(coords=coords, labels=labels, adj=adj, s=n - 2, g=n - 1, stats=stats)


def shortest_path_naive(instance: Any, eps: float | None = None) -> tuple[float, np.ndarray | None, dict]:
    """``(L*, path, stats)`` via the naive visibility graph and our A*.

    ``path`` is a ``(m, 2)`` array of waypoints from start to goal, or
    ``None`` with ``L* = inf`` if the goal is unreachable. ``stats`` merges the
    graph stats with A*'s ``expanded``/``pushes`` and the node path.
    """
    vg = build_visgraph_naive(instance, eps)
    t0 = time.perf_counter()
    res = astar(vg.adj, vg.coords, vg.s, vg.g)
    stats = dict(vg.stats)
    stats.update(
        {
            "search_time_s": time.perf_counter() - t0,
            "expanded": res.expanded,
            "pushes": res.pushes,
            "node_path": None if res.path is None else [vg.labels[i] for i in res.path],
        }
    )
    if res.path is None:
        return math.inf, None, stats
    return res.length, vg.coords[res.path].copy(), stats
