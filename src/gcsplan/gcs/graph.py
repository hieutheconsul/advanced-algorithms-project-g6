"""GCS graph construction (W3-B2).

The graph of convex sets built from a decomposition:

* vertices ``0 .. n_regions-1`` are the regions (H-form ``A x <= b``);
* vertex ``s = n_regions`` is the singleton ``{start}``, vertex
  ``t = n_regions + 1`` the singleton ``{goal}``;
* every undirected adjacency ``{i, j}`` gives the two directed edges
  ``i -> j`` and ``j -> i``;
* ``s -> r`` for **every** region ``r`` containing the start and ``r -> t``
  for every region containing the goal (``Locator.locate_all``). A start or
  goal lying on a shared CDT edge or vertex is attached to all its closed
  regions (decision for the ``docs/review_queue.md`` item on W3-B2): picking
  only one region would still be correct for exact partitions, but attaching
  to all keeps the choice out of the model and costs a handful of edges.

Construction is split (decision 8 of ``docs/meetings/g4_e1_freeze.md``):
:func:`build_region_graph` (offline, query-independent, cacheable per map:
region-region edges and the point locator) and :func:`attach` (online: locate
start and goal, add the source and target edges). :func:`build_gcs_graph`
does both for one query.

Edge arrays (``tail``, ``head``) are stored in this order: region-region
edges, then source edges, then target edges, so the relaxation can address
each block by slicing (``region_edges``, ``source_edges``, ``target_edges``).
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from ..decomp.region import ConvexRegion, Decomposition


@dataclass
class GCSGraph:
    """Directed graph of convex sets over a decomposition (see module docstring)."""

    decomposition: Decomposition
    start: np.ndarray
    goal: np.ndarray
    tail: np.ndarray  # (E,) int64
    head: np.ndarray  # (E,) int64
    adj_index: np.ndarray  # (E,) index into decomposition.adjacency, -1 for s/t edges
    start_regions: list[int]
    goal_regions: list[int]
    n_region_edges: int
    stats: dict = field(default_factory=dict)

    # -- sizes ------------------------------------------------------------- #
    @property
    def n_regions(self) -> int:
        return self.decomposition.n_regions

    @property
    def s(self) -> int:
        return self.n_regions

    @property
    def t(self) -> int:
        return self.n_regions + 1

    @property
    def n_vertices(self) -> int:
        return self.n_regions + 2

    @property
    def n_edges(self) -> int:
        return int(len(self.tail))

    # -- edge blocks ------------------------------------------------------- #
    @property
    def region_edges(self) -> slice:
        return slice(0, self.n_region_edges)

    @property
    def source_edges(self) -> slice:
        a = self.n_region_edges
        return slice(a, a + len(self.start_regions))

    @property
    def target_edges(self) -> slice:
        a = self.n_region_edges + len(self.start_regions)
        return slice(a, a + len(self.goal_regions))

    # -- sets -------------------------------------------------------------- #
    def region(self, v: int) -> ConvexRegion:
        return self.decomposition.regions[v]

    def is_region(self, v: int) -> bool:
        return 0 <= v < self.n_regions

    def point_of(self, v: int) -> np.ndarray:
        """The point of a singleton vertex (``s`` or ``t``)."""
        if v == self.s:
            return self.start
        if v == self.t:
            return self.goal
        raise ValueError(f"vertex {v} is a region, not a singleton")

    def facet(self, e: int) -> np.ndarray | None:
        """Shared facet ``(2, 2)`` of region-region edge ``e`` (``None`` for overlaps or s/t edges)."""
        k = int(self.adj_index[e])
        return None if k < 0 else self.decomposition.adjacency[k].facet

    def edge_id(self, u: int, v: int) -> int:
        """Index of the directed edge ``u -> v`` (``KeyError`` if absent)."""
        if not hasattr(self, "_eid"):
            self._eid = {(int(a), int(b)): e for e, (a, b) in enumerate(zip(self.tail, self.head))}
        return self._eid[(int(u), int(v))]

    def out_edges(self, v: int) -> np.ndarray:
        return np.flatnonzero(self.tail == v)

    def in_edges(self, v: int) -> np.ndarray:
        return np.flatnonzero(self.head == v)

    def reachable(self) -> bool:
        """``True`` iff ``t`` is reachable from ``s`` (BFS over the directed edges)."""
        nbrs: list[list[int]] = [[] for _ in range(self.n_vertices)]
        for a, b in zip(self.tail.tolist(), self.head.tolist()):
            nbrs[a].append(b)
        seen = [False] * self.n_vertices
        seen[self.s] = True
        stack = [self.s]
        while stack:
            u = stack.pop()
            if u == self.t:
                return True
            for w in nbrs[u]:
                if not seen[w]:
                    seen[w] = True
                    stack.append(w)
        return False


@dataclass
class RegionGraph:
    """Query-independent part of the GCS graph (offline, cacheable per map).

    The directed region-region edges (both directions of every adjacency,
    ``i -> j`` and ``j -> i`` at positions ``2k`` and ``2k + 1``) and the
    decomposition's point locator, built once. :func:`attach` adds a start and
    a goal to get a :class:`GCSGraph`; it never modifies the region graph, so
    one region graph serves any number of queries on the same map.
    """

    decomposition: Decomposition
    tail: np.ndarray  # (2m,) int64
    head: np.ndarray  # (2m,) int64
    adj_index: np.ndarray  # (2m,) index into decomposition.adjacency
    stats: dict = field(default_factory=dict)

    @property
    def n_regions(self) -> int:
        return self.decomposition.n_regions

    @property
    def n_region_edges(self) -> int:
        return int(len(self.tail))


def build_region_graph(decomposition: Decomposition) -> RegionGraph:
    """Offline part: directed region-region edges + point locator of ``decomposition``.

    ``stats["graph_build_time_s"]`` times this step (edge arrays and the
    locator index; the locator is cached on the decomposition).
    """
    t0 = time.perf_counter()
    decomposition.locator()  # build (and cache) the locator index: query-independent work
    pairs = decomposition.edge_pairs()
    m = len(pairs)
    idx = np.arange(m, dtype=np.int64)
    # interleave so edges i->j and j->i are 2k and 2k+1 (stable, readable)
    rr_tail = np.empty(2 * m, dtype=np.int64)
    rr_head = np.empty(2 * m, dtype=np.int64)
    rr_adj = np.empty(2 * m, dtype=np.int64)
    rr_tail[0::2], rr_tail[1::2] = pairs[:, 0], pairs[:, 1]
    rr_head[0::2], rr_head[1::2] = pairs[:, 1], pairs[:, 0]
    rr_adj[0::2], rr_adj[1::2] = idx, idx
    for a in (rr_tail, rr_head, rr_adj):
        a.setflags(write=False)
    rg = RegionGraph(decomposition, rr_tail, rr_head, rr_adj)
    rg.stats = {
        "n_regions": decomposition.n_regions,
        "n_region_edges": 2 * m,
        "graph_build_time_s": time.perf_counter() - t0,
    }
    return rg


def attach(region_graph: RegionGraph, start: Any, goal: Any) -> GCSGraph:
    """Online part: locate ``start``/``goal`` and add the source and target edges.

    A start/goal in no region (inside an obstacle or an uncovered gap) gives an
    empty ``start_regions`` / ``goal_regions``; the graph is still built and
    :meth:`GCSGraph.reachable` returns ``False``. ``stats["attach_time_s"]``
    times this step; ``stats["graph_build_time_s"]`` is copied from the region
    graph.
    """
    t0 = time.perf_counter()
    dec = region_graph.decomposition
    s_pt = np.asarray(start, dtype=np.float64).reshape(2).copy()
    g_pt = np.asarray(goal, dtype=np.float64).reshape(2).copy()
    n = dec.n_regions
    loc = dec.locator()
    start_regions = loc.locate_all(s_pt)
    goal_regions = loc.locate_all(g_pt)

    ns, ng = len(start_regions), len(goal_regions)
    s_id, t_id = n, n + 1
    tail_all = np.concatenate([region_graph.tail, np.full(ns, s_id, np.int64),
                               np.asarray(goal_regions, np.int64)])
    head_all = np.concatenate([region_graph.head, np.asarray(start_regions, np.int64),
                               np.full(ng, t_id, np.int64)])
    adj_all = np.concatenate([region_graph.adj_index, np.full(ns + ng, -1, np.int64)])
    for a in (tail_all, head_all, adj_all):
        a.setflags(write=False)
    g = GCSGraph(
        decomposition=dec,
        start=s_pt,
        goal=g_pt,
        tail=tail_all,
        head=head_all,
        adj_index=adj_all,
        start_regions=list(start_regions),
        goal_regions=list(goal_regions),
        n_region_edges=region_graph.n_region_edges,
    )
    g.stats = {
        "n_regions": n,
        "n_vertices": n + 2,
        "n_edges": g.n_edges,
        "n_start_regions": ns,
        "n_goal_regions": ng,
        "graph_build_time_s": region_graph.stats.get("graph_build_time_s", 0.0),
        "attach_time_s": time.perf_counter() - t0,
    }
    return g


def build_gcs_graph(decomposition: Decomposition, start: Any, goal: Any) -> GCSGraph:
    """:func:`build_region_graph` then :func:`attach` (convenience for one query).

    ``stats`` has both ``graph_build_time_s`` (offline: region graph) and
    ``attach_time_s`` (online: locate start/goal, add source/target edges).
    """
    return attach(build_region_graph(decomposition), start, goal)
