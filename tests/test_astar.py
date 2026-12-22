"""Tests for our own A* (W2-A6): agreement with networkx Dijkstra and infeasibility."""

from __future__ import annotations

import math

import networkx as nx
import numpy as np
import pytest

from gcsplan.visgraph import AStarResult, astar


def _random_geometric_graph(rng: np.random.Generator):
    n = int(rng.integers(5, 60))
    pts = rng.uniform(0, 100, (n, 2))
    radius = rng.uniform(15, 45)
    adj = {i: [] for i in range(n)}
    G = nx.Graph()
    G.add_nodes_from(range(n))
    for i in range(n):
        for j in range(i + 1, n):
            d = float(np.hypot(*(pts[i] - pts[j])))
            if d <= radius:
                adj[i].append((j, d))
                adj[j].append((i, d))
                G.add_edge(i, j, weight=d)
    return pts, adj, G


def test_matches_networkx_on_200_random_geometric_graphs():
    found = 0
    for seed in range(200):
        rng = np.random.default_rng(seed)
        pts, adj, G = _random_geometric_graph(rng)
        s, t = 0, len(pts) - 1
        res = astar(adj, pts, s, t)
        if nx.has_path(G, s, t):
            ref = nx.dijkstra_path_length(G, s, t, weight="weight")
            assert res.length == pytest.approx(ref, abs=1e-9)
            assert res.path[0] == s and res.path[-1] == t
            walked = sum(math.dist(pts[a], pts[b]) for a, b in zip(res.path, res.path[1:]))
            assert walked == pytest.approx(res.length, abs=1e-9)
            assert all(G.has_edge(a, b) for a, b in zip(res.path, res.path[1:]))
            found += 1
        else:
            assert res.path is None and res.length == math.inf and not res.found
    assert found >= 100  # most instances must be connected for the test to mean something


def test_disconnected_returns_none():
    pts = np.array([[0, 0], [1, 0], [5, 5], [6, 5]], dtype=float)
    adj = {0: [(1, 1.0)], 1: [(0, 1.0)], 2: [(3, 1.0)], 3: [(2, 1.0)]}
    res = astar(adj, pts, 0, 3)
    assert isinstance(res, AStarResult)
    assert res.path is None and res.length == math.inf
    assert res.expanded == 2


def test_trivial_and_dict_nodes():
    coords = {"a": (0.0, 0.0), "b": (3.0, 4.0), "c": (3.0, 0.0)}
    adj = {"a": [("b", 5.0), ("c", 3.0)], "c": [("b", 4.0)], "b": []}
    assert astar(adj, coords, "a", "a").path == ["a"]
    r = astar(adj, coords, "a", "b")
    assert r.path == ["a", "b"] and r.length == 5.0
    r0 = astar(adj, coords, "a", "b", heuristic=lambda v: 0.0)  # Dijkstra
    assert r0.length == 5.0 and r0.expanded >= r.expanded


def test_lazy_deletion_reopens_on_better_g():
    # A heuristic that is admissible but inconsistent forces a node to be improved after expansion.
    coords = {0: (0, 0), 1: (0, 0), 2: (0, 0), 3: (0, 0)}
    adj = {0: [(1, 1.0), (2, 4.0)], 1: [(2, 1.0)], 2: [(3, 1.0)], 3: []}
    h = {0: 0.0, 1: 2.9, 2: 0.0, 3: 0.0}
    r = astar(adj, coords, 0, 3, heuristic=h.__getitem__)
    assert r.length == 3.0 and r.path == [0, 1, 2, 3]
    assert r.pushes > r.expanded - 1
