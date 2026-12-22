"""Tests for the naive visibility graph (W2-A5) and the 200-map A*/networkx check (W2-A7).

The random maps are made by a small seeded generator local to this file
(disjoint axis-aligned rectangles, rotated rectangles and triangles), so
these tests do not depend on the instance generators written in parallel.
Every visibility edge (and every rejected pair) is cross-checked with
shapely's exact DE-9IM predicate.
"""

from __future__ import annotations

import math

import networkx as nx
import numpy as np
import pytest
import shapely
from shapely.geometry import LineString, Point
from shapely.geometry import Polygon as SPoly

from gcsplan.geometry import Instance, eps_for, segment_is_free, validate_instance
from gcsplan.visgraph import VisGraph, astar, build_visgraph_naive, shortest_path_naive

SQ = [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]]
L_SHAPE = [[2, 2], [8, 2], [8, 4], [4, 4], [4, 8], [2, 8]]


def _inst(obstacles, start, goal, bounds=(0, 0, 10, 10)):
    return Instance(bounds=bounds, obstacles=obstacles, start=start, goal=goal)


# =========================================================================== #
# hand-computed toy maps
# =========================================================================== #
def test_square_schema_example():
    L, path, stats = shortest_path_naive(_inst([SQ], [1, 1], [9, 9]))
    assert L == pytest.approx(2 * math.sqrt(34), abs=1e-9)
    assert path.shape == (3, 2)
    assert tuple(path[1]) in {(6.0, 4.0), (4.0, 6.0)}  # grazes a corner
    assert stats["node_path"][0] == "s" and stats["node_path"][-1] == "g"


def test_l_shape():
    # Start in the notch, goal at the lower left; the path goes over the top
    # of the vertical bar and slides along its top edge (4,8)-(2,8).
    L, path, stats = shortest_path_naive(_inst([L_SHAPE], [6, 6], [0.5, 1]))
    expected = 2 * math.sqrt(2) + 2 + math.sqrt(51.25)
    assert L == pytest.approx(expected, abs=1e-9)
    assert [tuple(p) for p in path] == [(6, 6), (4, 8), (2, 8), (0.5, 1)]


def test_two_boxes():
    A = [[3, 0], [4, 0], [4, 7], [3, 7]]  # touches the bottom of the box
    B = [[6, 3], [7, 3], [7, 10], [6, 10]]  # touches the top of the box
    inst = _inst([A, B], [1, 1], [9, 9])
    assert validate_instance(inst) == []
    L, path, _ = shortest_path_naive(inst)
    assert L == pytest.approx(2 + 4 * math.sqrt(10) + 2 * math.sqrt(5), abs=1e-9)
    assert [tuple(p) for p in path] == [(1, 1), (3, 7), (4, 7), (6, 3), (7, 3), (9, 9)]


def test_straight_line_along_edge():
    L, path, _ = shortest_path_naive(_inst([SQ], [4, 1], [4, 9]))
    assert L == pytest.approx(8.0, abs=1e-9)
    assert len(path) == 2


def test_no_obstacles():
    L, path, stats = shortest_path_naive(_inst([], [1, 2], [4, 6]))
    assert L == pytest.approx(5.0) and stats["n_edges"] == 1


def test_infeasible_wall():
    wall = [[4, 0], [6, 0], [6, 10], [4, 10]]  # spans the whole box
    L, path, stats = shortest_path_naive(_inst([wall], [1, 5], [9, 5]))
    assert L == math.inf and path is None and stats["node_path"] is None


def test_no_leak_along_box_boundary():
    # An obstacle flush with the box top: sliding along y = 10 over its top
    # edge is a zero-width corridor and must be blocked.
    inst = _inst([[[4, 2], [6, 2], [6, 10], [4, 10]]], [1, 9], [9, 9])
    assert not segment_is_free((4, 10), (6, 10), inst)
    assert segment_is_free((4, 2), (6, 2), inst)  # bottom edge: free space below
    assert segment_is_free((0, 0), (10, 0), inst)  # box side with free space above
    L, _, _ = shortest_path_naive(inst)
    assert L == pytest.approx(2 * math.sqrt(9 + 49) + 2, abs=1e-9)  # under the obstacle


def test_no_leak_along_shared_edge():
    # Two rectangles sharing the edge x = 5 (touching closures, allowed by the
    # schema) form one wall spanning the box: no path along the shared edge.
    left = [[3, 0], [5, 0], [5, 10], [3, 10]]
    right = [[5, 0], [7, 0], [7, 10], [5, 10]]
    inst = _inst([left, right], [1, 5], [9, 5])
    assert validate_instance(inst) == []
    assert not segment_is_free((5, 0), (5, 10), inst)
    assert shortest_path_naive(inst)[0] == math.inf
    # shared edge only partly: the overlapping stretch is blocked, the rest is not
    a = [[3, 2], [5, 2], [5, 6], [3, 6]]
    b = [[5, 4], [7, 4], [7, 8], [5, 8]]
    inst2 = _inst([a, b], [1, 1], [9, 9])
    assert segment_is_free((5, 2), (5, 4), inst2)
    assert segment_is_free((5, 6), (5, 8), inst2)
    assert not segment_is_free((5, 2), (5, 8), inst2)


def test_touching_obstacles_pinch_point():
    # Two triangles touching at (5, 5). The schema allows touching closures and
    # obstacles are open sets, so the pinch point itself is free space and the
    # straight segment through it is a valid path.
    t1 = [[2, 5], [5, 5], [2, 8]]
    t2 = [[5, 5], [8, 5], [8, 2]]
    # segment from (3,3) to (7,7) passes exactly through (5,5)
    assert segment_is_free((3, 3), (7, 7), _inst([t1, t2], [3, 3], [7, 7]))


def test_graph_structure_square():
    vg = build_visgraph_naive(_inst([SQ], [1, 1], [9, 9]))
    assert isinstance(vg, VisGraph)
    assert vg.n_nodes == 6 and vg.labels[-2:] == ["s", "g"]
    assert vg.labels[0] == (0, 0)
    E = vg.edge_set()
    # the 4 square edges are present, both diagonals are not
    for i in range(4):
        assert frozenset({(0, i), (0, (i + 1) % 4)}) in E
    assert frozenset({(0, 0), (0, 2)}) not in E
    assert frozenset({(0, 1), (0, 3)}) not in E
    assert frozenset({"s", "g"}) not in E
    # s sees (4,4), (6,4), (4,6) but not (6,6) (the far corner)
    assert frozenset({"s", (0, 0)}) in E and frozenset({"s", (0, 2)}) not in E
    assert vg.n_edges == vg.stats["n_edges"] == len(vg.edges()) == 10
    # adjacency is symmetric with Euclidean weights
    for i, nb in vg.adj.items():
        for j, w in nb:
            assert (i, w) in vg.adj[j]
            assert w == pytest.approx(math.dist(vg.coords[i], vg.coords[j]))


def test_nonconvex_own_diagonals_pruned():
    U = [[2, 2], [8, 2], [8, 8], [6, 8], [6, 4], [4, 4], [4, 8], [2, 8]]
    vg = build_visgraph_naive(_inst([U], [1, 1], [5, 9]))
    E = vg.edge_set()
    assert frozenset({(0, 0), (0, 5)}) not in E  # interior diagonal (2,2)-(4,4)
    assert frozenset({(0, 3), (0, 6)}) in E  # across the notch opening (outside)
    assert frozenset({(0, 4), (0, 6)}) in E  # inside the notch (outside the polygon)
    L, _, _ = shortest_path_naive(_inst([U], [5, 5], [5, 9]))
    assert L == pytest.approx(4.0)  # straight up out of the notch


@pytest.mark.parametrize("k", [1e-3, 1e4])
def test_scale_invariance(k):
    A = [[3, 0], [4, 0], [4, 7], [3, 7]]
    B = [[6, 3], [7, 3], [7, 10], [6, 10]]
    base = _inst([A, B], [1, 1], [9, 9])
    scaled = _inst((np.array(A) * k, np.array(B) * k), np.array([1, 1]) * k, np.array([9, 9]) * k,
                   bounds=tuple(np.array([0, 0, 10, 10]) * k))
    vg0, vg1 = build_visgraph_naive(base), build_visgraph_naive(scaled)
    assert vg0.edge_set() == vg1.edge_set()
    assert shortest_path_naive(scaled)[0] == pytest.approx(k * shortest_path_naive(base)[0], rel=1e-12)


# =========================================================================== #
# 200 random maps: naive VG + own A* vs networkx Dijkstra, shapely edge check
# =========================================================================== #
def _random_map(seed: int, max_obstacles: int = 8) -> Instance:
    """Seeded random map: disjoint rectangles (axis-aligned or rotated) and triangles in [0,100]^2."""
    rng = np.random.default_rng(seed)
    bounds = (0.0, 0.0, 100.0, 100.0)
    box = shapely.box(*bounds)
    target = int(rng.integers(1, max_obstacles + 1))
    shapes: list[SPoly] = []
    for _ in range(200):
        if len(shapes) >= target:
            break
        c = rng.uniform(5, 95, 2)
        kind = rng.integers(3)
        if kind == 2:  # triangle
            ang = np.sort(rng.uniform(0, 2 * np.pi, 3))
            r = rng.uniform(4, 15, 3)
            pts = c + np.column_stack([r * np.cos(ang), r * np.sin(ang)])
        else:
            w, h = rng.uniform(3, 25, 2)
            pts = np.array([[-w, -h], [w, -h], [w, h], [-w, h]]) / 2
            if kind == 1:
                a = rng.uniform(0, np.pi)
                R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
                pts = pts @ R.T
            pts = pts + c
        p = SPoly(pts)
        if not p.is_valid or p.area < 1.0 or not box.contains(p):
            continue
        if any(p.distance(q) < 0.5 for q in shapes):
            continue
        shapes.append(p)
    union = shapely.union_all(shapes) if shapes else None

    def free_point():
        while True:
            x = rng.uniform(0, 100, 2)
            if union is None or union.distance(Point(x)) > 0.1:
                return x

    return Instance(
        bounds=bounds,
        obstacles=[np.asarray(p.exterior.coords[:-1]) for p in shapes],
        start=free_point(),
        goal=free_point(),
        family="custom",
        seed=seed,
    )


def _check_edges_with_shapely(inst: Instance, vg: VisGraph) -> None:
    polys = [o.to_shapely() for o in inst.obstacles]
    n = vg.n_nodes
    I, J = np.triu_indices(n, k=1)
    lines = shapely.linestrings(np.stack([vg.coords[I], vg.coords[J]], axis=1))
    degenerate = np.hypot(*(vg.coords[I] - vg.coords[J]).T) == 0
    blocked = np.zeros(len(I), dtype=bool)
    for sp in polys:
        blocked |= shapely.relate_pattern(lines, sp, "T********")  # line interior meets polygon interior
    in_graph = np.zeros(len(I), dtype=bool)
    edge_pos = {(i, j): k for k, (i, j) in enumerate(zip(I, J))}
    for i, j in vg.edges():
        in_graph[edge_pos[(i, j)]] = True
    # exact agreement: an edge iff the segment meets no obstacle interior
    bad = np.flatnonzero((in_graph == blocked) & ~degenerate)
    assert bad.size == 0, [(inst.seed, vg.labels[I[k]], vg.labels[J[k]]) for k in bad[:5]]


@pytest.mark.parametrize("chunk", range(4))
def test_200_random_maps_vs_networkx_and_shapely(chunk):
    for seed in range(chunk * 50, (chunk + 1) * 50):
        inst = _random_map(seed)
        assert validate_instance(inst) == []
        vg = build_visgraph_naive(inst)
        _check_edges_with_shapely(inst, vg)

        G = nx.Graph()
        G.add_nodes_from(range(vg.n_nodes))
        for i, nb in vg.adj.items():
            for j, w in nb:
                G.add_edge(i, j, weight=w)
        res = astar(vg.adj, vg.coords, vg.s, vg.g)
        if nx.has_path(G, vg.s, vg.g):
            ref = nx.dijkstra_path_length(G, vg.s, vg.g, weight="weight")
            assert res.length == pytest.approx(ref, abs=1e-9), seed
        else:
            assert res.path is None
            continue
        # the path is collision-free and no shorter than the straight line
        straight = math.dist(inst.start, inst.goal)
        assert res.length >= straight - 1e-9
        line_free = not any(
            LineString([inst.start, inst.goal]).relate_pattern(o.to_shapely(), "T********") for o in inst.obstacles
        )
        if line_free:
            assert res.length == pytest.approx(straight, abs=1e-9)
        for a, b in zip(res.path, res.path[1:]):
            assert segment_is_free(vg.coords[a], vg.coords[b], inst)
