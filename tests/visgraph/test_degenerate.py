"""Rotational sweep unit and degenerate-case tests (W3-A1, W3-A2).

Every hand-made map is checked twice: against hand-derived expectations and
against the naive O(n^3) graph (the oracle), which must give the identical
edge set.
"""

from __future__ import annotations

import math

import pytest

from gcsplan.geometry import Instance, validate_instance
from gcsplan.visgraph import build_visgraph_naive, build_visgraph_sweep, optimal_length

SQ = [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]]
L_SHAPE = [[2, 2], [8, 2], [8, 4], [4, 4], [4, 8], [2, 8]]


def _inst(obstacles, start, goal, bounds=(0, 0, 10, 10)):
    return Instance(bounds=bounds, obstacles=obstacles, start=start, goal=goal)


def _same_as_naive(inst):
    vs = build_visgraph_sweep(inst)
    vn = build_visgraph_naive(inst)
    assert vs.labels == vn.labels
    assert vs.edge_set() == vn.edge_set()
    for i, nb in vs.adj.items():  # symmetric, Euclidean weights
        for j, w in nb:
            assert (i, w) in vs.adj[j]
            assert w == pytest.approx(math.dist(vs.coords[i], vs.coords[j]))
    return vs


def E(a, b):
    return frozenset((a, b))


# --------------------------------------------------------------------------- #
# W3-A1 basics: square, L-shape
# --------------------------------------------------------------------------- #
def test_square():
    vg = _same_as_naive(_inst([SQ], [1, 1], [9, 9]))
    es = vg.edge_set()
    assert vg.n_edges == 10
    for i in range(4):
        assert E((0, i), (0, (i + 1) % 4)) in es
    assert E((0, 0), (0, 2)) not in es and E((0, 1), (0, 3)) not in es
    assert E("s", (0, 0)) in es and E("s", (0, 2)) not in es and E("s", "g") not in es
    L, path, stats = optimal_length(_inst([SQ], [1, 1], [9, 9]))
    assert L == pytest.approx(2 * math.sqrt(34), abs=1e-9)
    assert stats["method"] == "sweep" and stats["n_edges"] == 10


def test_l_shape():
    inst = _inst([L_SHAPE], [6, 6], [0.5, 1])
    es = _same_as_naive(inst).edge_set()
    assert E((0, 0), (0, 3)) not in es  # interior diagonal (2,2)-(4,4)
    assert E((0, 2), (0, 4)) in es  # across the notch, outside the polygon
    L, path, _ = optimal_length(inst)
    assert L == pytest.approx(2 * math.sqrt(2) + 2 + math.sqrt(51.25), abs=1e-9)
    assert [tuple(p) for p in path] == [(6, 6), (4, 8), (2, 8), (0.5, 1)]


def test_u_shape_own_diagonals():
    U = [[2, 2], [8, 2], [8, 8], [6, 8], [6, 4], [4, 4], [4, 8], [2, 8]]
    es = _same_as_naive(_inst([U], [1, 1], [5, 9])).edge_set()
    assert E((0, 0), (0, 5)) not in es
    assert E((0, 3), (0, 6)) in es and E((0, 4), (0, 6)) in es


def test_no_obstacles_and_empty_status():
    vg = _same_as_naive(_inst([], [1, 2], [4, 6]))
    assert vg.n_edges == 1


# --------------------------------------------------------------------------- #
# W3-A2 degeneracies: collinear vertices on one ray
# --------------------------------------------------------------------------- #
def test_collinear_vertices_visible_along_edges():
    # three unit squares whose bottom edges lie on y = 4; s on that line
    A = [[1, 4], [2, 4], [2, 5], [1, 5]]
    B = [[3, 4], [4, 4], [4, 5], [3, 5]]
    C = [[6, 4], [7, 4], [7, 5], [6, 5]]
    inst = _inst([A, B, C], [0, 4], [9, 4])
    assert validate_instance(inst) == []
    es = _same_as_naive(inst).edge_set()
    # sliding along the bottom edges (free space below) and grazing vertices is allowed
    for v in [(0, 0), (0, 1), (1, 0), (1, 1), (2, 0), (2, 1), "g"]:
        assert E("s", v) in es
    L, path, _ = optimal_length(inst)
    assert L == pytest.approx(9.0) and len(path) == 2


def test_collinear_vertices_blocked_w_prev_rule():
    # a wall crosses the ray y = 1 before several collinear vertices
    wall = [[2, 0.5], [3, 0.5], [3, 9], [2, 9]]
    B = [[5, 1], [6, 1], [6, 2], [5, 2]]
    C = [[7, 1], [8, 1], [8, 2], [7, 2]]
    inst = _inst([wall, B, C], [0, 1], [9, 1])
    es = _same_as_naive(inst).edge_set()
    for v in [(1, 0), (1, 1), (2, 0), (2, 1), "g"]:
        assert E("s", v) not in es
    vs = build_visgraph_sweep(inst)
    assert vs.stats["n_fast_blocked"] > 0


def test_collinear_through_polygon_diagonal():
    # the ray from s passes through the square's diagonal (4,4)-(6,6): blocked beyond
    D = [[8, 8], [9, 8], [9, 9], [8, 9]]
    inst = _inst([SQ, D], [1, 1], [9.5, 9.5])
    es = _same_as_naive(inst).edge_set()
    assert E("s", (0, 0)) in es  # grazes the near corner
    assert E("s", (0, 2)) not in es and E("s", (1, 0)) not in es  # through the interior


def test_vertex_grazing_ray():
    # a ray that touches a vertex of another obstacle on its way (touch is allowed)
    T = [[3, 3], [5, 1], [5, 3]]  # vertex (3,3) on the line y = x
    inst = _inst([T, SQ], [1, 1], [9, 9])
    es = _same_as_naive(inst).edge_set()
    assert E("s", (1, 0)) in es  # (1,1)->(4,4) grazes (3,3)


# --------------------------------------------------------------------------- #
# W3-A2 degeneracies: touching obstacles, box boundary, slit rule
# --------------------------------------------------------------------------- #
def test_shared_edge_wall_is_closed():
    left = [[3, 0], [5, 0], [5, 10], [3, 10]]
    right = [[5, 0], [7, 0], [7, 10], [5, 10]]
    inst = _inst([left, right], [1, 5], [9, 5])
    vg = _same_as_naive(inst)
    assert vg.stats["n_degenerate_sources"] > 0
    assert optimal_length(inst)[0] == math.inf


def test_partially_shared_edge():
    a = [[3, 2], [5, 2], [5, 6], [3, 6]]
    b = [[5, 4], [7, 4], [7, 8], [5, 8]]
    inst = _inst([a, b], [1, 1], [9, 9])
    es = _same_as_naive(inst).edge_set()
    assert E((0, 1), (1, 3)) not in es  # (5,2)-(5,8) slides along the shared stretch


def test_flush_with_box_boundary():
    inst = _inst([[[4, 2], [6, 2], [6, 10], [4, 10]]], [1, 9], [9, 9])
    es = _same_as_naive(inst).edge_set()
    assert E((0, 2), (0, 3)) not in es  # top edge on y = 10: zero-width corridor
    assert E((0, 0), (0, 1)) in es
    L, _, _ = optimal_length(inst)
    assert L == pytest.approx(2 * math.sqrt(9 + 49) + 2, abs=1e-9)


def test_pinch_point_passable():
    t1 = [[2, 5], [5, 5], [2, 8]]
    t2 = [[5, 5], [8, 5], [8, 2]]
    inst = _inst([t1, t2], [3, 3], [7, 7])
    es = _same_as_naive(inst).edge_set()
    assert E("s", "g") in es


def test_touching_squares_corner_and_tjunction():
    A = [[2, 2], [4, 2], [4, 4], [2, 4]]
    B = [[4, 4], [6, 4], [6, 6], [4, 6]]  # corner touch at (4,4)
    C = [[6, 1], [8, 1], [8, 4], [6, 4]]  # T-junction: B's vertex (6,4) is C's vertex, edge y=4 shared
    _same_as_naive(_inst([A, B, C], [1, 1], [9, 9]))
    _same_as_naive(_inst([A, B, C], [5, 1], [3, 7]))


def test_start_on_obstacle_boundary_and_vertex():
    _same_as_naive(_inst([SQ], [5, 4], [9, 9]))  # s on an edge
    _same_as_naive(_inst([SQ], [4, 4], [9, 9]))  # s on a vertex


def test_scale_invariance():
    A = [[3, 0], [4, 0], [4, 7], [3, 7]]
    B = [[6, 3], [7, 3], [7, 10], [6, 10]]
    for k in (1e-3, 1.0, 1e4):
        inst = _inst(
            [[[x * k, y * k] for x, y in P] for P in (A, B)], [k, k], [9 * k, 9 * k], bounds=(0, 0, 10 * k, 10 * k)
        )
        _same_as_naive(inst)


# --------------------------------------------------------------------------- #
# W3-A4 pruning hook
# --------------------------------------------------------------------------- #
def test_prune_supporting_hand():
    inst = _inst([L_SHAPE], [6, 6], [0.5, 1])
    full = build_visgraph_sweep(inst)
    pr = build_visgraph_sweep(inst, prune="supporting")
    assert pr.edge_set() <= full.edge_set() and pr.n_edges < full.n_edges
    # the reflex vertex (4,4) keeps no edge
    i = pr.labels.index((0, 3))
    assert pr.adj[i] == []
    assert optimal_length(inst, prune="supporting")[0] == pytest.approx(optimal_length(inst)[0], abs=1e-12)
    with pytest.raises(ValueError):
        build_visgraph_sweep(inst, prune="bogus")


def test_oracle_naive_method_and_errors():
    inst = _inst([SQ], [1, 1], [9, 9])
    Ls, ps, ss = optimal_length(inst, method="sweep")
    Ln, pn, sn = optimal_length(inst, method="naive")
    assert Ls == Ln
    for k in ("n_nodes", "n_edges", "expanded", "pushes", "build_time_s", "query_time_s"):
        assert k in ss and k in sn
    with pytest.raises(ValueError):
        optimal_length(inst, method="bogus")
