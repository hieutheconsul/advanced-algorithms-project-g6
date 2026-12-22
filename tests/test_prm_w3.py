"""Tests for PRM* final (W3-C1 k-nearest, W3-C2 union-find, W3-C3 counters and time budget)."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from gcsplan.geometry import Instance, segment_is_free
from gcsplan.instances import generate, load_trap
from gcsplan.prm import K_PRM_DEFAULT, UnionFind, k_prm_star, knn_k, prm_star
from gcsplan.visgraph import shortest_path_naive


def _empty_square() -> Instance:
    return Instance(bounds=[0, 0, 1, 1], obstacles=[], start=[0.1, 0.1], goal=[0.9, 0.9])


# --------------------------------------------------------------------------- #
# W3-C1: k-nearest PRM*
# --------------------------------------------------------------------------- #


def test_knn_formulas():
    assert K_PRM_DEFAULT == pytest.approx(2 * math.e)
    assert k_prm_star(2) == pytest.approx(1.5 * math.e)
    assert K_PRM_DEFAULT > k_prm_star(2)  # K&F condition k_PRM > e (1 + 1/d)
    assert knn_k(100) == math.ceil(2 * math.e * math.log(100))
    assert knn_k(1000, 3.0) == math.ceil(3.0 * math.log(1000))
    ks = [knn_k(n) for n in (10, 100, 1000, 10_000)]
    assert ks == sorted(ks) and ks[0] < ks[-1]
    with pytest.raises(ValueError):
        knn_k(1)
    with pytest.raises(ValueError):
        knn_k(10, 0.0)


def test_knn_stats_and_symmetric_edges():
    inst = generate("random_convex", 40, 0)
    res = prm_star(inst, 400, np.random.default_rng(0), mode="knn")
    st = res.stats
    assert st["mode"] == "knn" and st["radius"] is None
    assert st["k"] == knn_k(st["n_nodes"], K_PRM_DEFAULT)
    assert st["k_prm"] == pytest.approx(K_PRM_DEFAULT)
    e = res.edges
    assert (e[:, 0] < e[:, 1]).all()  # each undirected edge stored once, i < j
    assert len({tuple(x) for x in e.tolist()}) == len(e)
    for i, j in e[:200]:
        assert segment_is_free(res.coords[i], res.coords[j], inst)


def test_knn_average_degree_grows_like_log_n():
    """Symmetrised kNN: candidate degree in [k, 2k] with k = ceil(k_prm log N), so deg / log N is ~ constant."""
    ratios = []
    degs = []
    for n in (100, 1000, 10_000):
        st = prm_star(_empty_square(), n, np.random.default_rng(0), mode="knn").stats
        N = st["n_nodes"]
        deg = 2 * st["n_candidates"] / N
        assert st["k"] <= deg <= 2 * st["k"]
        degs.append(deg)
        ratios.append(deg / math.log(N))
    assert degs == sorted(degs)
    # deg / log N stays within [k_prm, 2 k_prm + slack for the ceil] at every n
    for r in ratios:
        assert K_PRM_DEFAULT <= r <= 2 * K_PRM_DEFAULT + 1.0
    assert max(ratios) / min(ratios) < 1.5


@pytest.mark.parametrize("family,seed", [("random_convex", 0), ("random_convex", 3), ("random_nonconvex", 1),
                                         ("random_nonconvex", 2)])
def test_knn_paths_not_shorter_than_optimum(family, seed):
    inst = generate(family, 40, seed)
    L_star = shortest_path_naive(inst)[0]
    res = prm_star(inst, 1000, np.random.default_rng(seed), mode="knn")
    assert res.found
    assert res.length >= L_star - 1e-9
    assert np.allclose(res.path[0], inst.start) and np.allclose(res.path[-1], inst.goal)


def test_knn_open_map_near_optimal():
    L = math.hypot(0.8, 0.8)
    res = prm_star(_empty_square(), 1000, np.random.default_rng(0), mode="knn")
    assert res.found and L - 1e-12 <= res.length <= 1.05 * L


def test_knn_tiny_n():
    # N = 2 or 3 < k + 1: the query is clamped to N neighbours.
    for n in (0, 1):
        res = prm_star(_empty_square(), n, np.random.default_rng(0), mode="knn")
        assert res.found  # s and g see each other in an empty square


def test_knn_bad_k_prm():
    with pytest.raises(ValueError):
        prm_star(_empty_square(), 10, np.random.default_rng(0), mode="knn", k_prm=-1.0)


def test_knn_deterministic():
    inst = generate("maze", 5, 0)
    a = prm_star(inst, 500, np.random.default_rng(7), mode="knn")
    b = prm_star(inst, 500, np.random.default_rng(7), mode="knn")
    assert a.length == b.length and np.array_equal(a.edges, b.edges)


# --------------------------------------------------------------------------- #
# W3-C2: union-find
# --------------------------------------------------------------------------- #


def test_unionfind_basic():
    uf = UnionFind(6)
    assert len(uf) == 6 and uf.n_components == 6
    assert uf.union(0, 1) and uf.union(2, 3) and uf.union(1, 3)
    assert not uf.union(0, 2)  # already joined
    assert uf.n_components == 3
    assert uf.connected(0, 3) and uf.find(0) == uf.find(2)
    assert not uf.connected(0, 4) and not uf.connected(4, 5)
    uf.union(4, 5)
    assert uf.n_components == 2
    with pytest.raises(ValueError):
        UnionFind(-1)
    assert UnionFind(0).n_components == 0


def test_unionfind_against_bruteforce():
    rng = np.random.default_rng(0)
    n = 200
    uf = UnionFind(n)
    label = list(range(n))  # naive: relabel on union
    for _ in range(300):
        a, b = (int(x) for x in rng.integers(0, n, 2))
        merged = uf.union(a, b)
        la, lb = label[a], label[b]
        assert merged == (la != lb)
        if la != lb:
            label = [la if x == lb else x for x in label]
        assert uf.n_components == len(set(label))
    for _ in range(500):
        a, b = (int(x) for x in rng.integers(0, n, 2))
        assert uf.connected(a, b) == (label[a] == label[b])


def test_unionfind_rank_keeps_trees_shallow():
    uf = UnionFind(1 << 12)
    # Union in a chain order; union by rank bounds the height by log2(n).
    for i in range(1, 1 << 12):
        uf.union(i - 1, i)
    assert uf.n_components == 1
    parent = uf._parent

    def depth(x):
        d = 0
        while parent[x] != x:
            x = parent[x]
            d += 1
        return d

    assert max(depth(x) for x in range(0, 1 << 12, 97)) <= 12


def test_enclosed_goal_trap_skips_astar():
    res = prm_star(load_trap("enclosed_goal"), 1000, np.random.default_rng(0))
    st = res.stats
    assert not res.found and math.isinf(res.length) and res.path is None
    assert st["st_connected"] is False
    assert st["expanded"] == 0 and st["pushes"] == 0  # A* skipped by the union-find test
    assert st["n_components"] >= 2
    res_knn = prm_star(load_trap("enclosed_goal"), 1000, np.random.default_rng(0), mode="knn")
    assert not res_knn.found and res_knn.stats["st_connected"] is False


def test_components_match_edges():
    inst = generate("random_nonconvex", 40, 2)
    res = prm_star(inst, 300, np.random.default_rng(0))
    uf = UnionFind(len(res.coords))
    for i, j in res.edges.tolist():
        uf.union(i, j)
    assert res.stats["n_components"] == uf.n_components
    assert res.stats["st_connected"] == res.found


# --------------------------------------------------------------------------- #
# W3-C3: counters and time budget
# --------------------------------------------------------------------------- #


def test_counters_present():
    res = prm_star(generate("random_convex", 40, 1), 300, np.random.default_rng(0))
    st = res.stats
    for k in ("collision_checks", "expanded", "pushes", "n_components", "st_connected", "rounds",
              "collision_checks_total", "budget_s", "budget_exhausted", "total_time_s"):
        assert k in st
    assert st["collision_checks"] == st["n_candidates"] == st["collision_checks_total"]
    assert st["rounds"] == 1 and st["budget_s"] is None and st["budget_exhausted"] is False
    assert st["expanded"] > 0


@pytest.mark.parametrize("mode", ["radius", "knn"])
def test_budget_respects_time_and_is_deterministic_given_n(mode):
    inst = generate("random_convex", 40, 0)
    budget = 0.4
    t0 = time.perf_counter()
    res = prm_star(inst, rng=np.random.default_rng(5), budget_s=budget, mode=mode)
    elapsed = time.perf_counter() - t0
    st = res.stats
    assert st["budget_s"] == budget and st["budget_exhausted"]
    # Overshoot: at most one chunk of edge checks + one kd-tree step + the A* query.
    assert elapsed <= budget + max(0.5, 0.5 * budget)
    assert st["total_time_s"] <= elapsed
    n = st["n_samples"]
    assert st["rounds"] >= 2 and n > 100
    # Incremental growth: nothing is discarded.
    assert st["collision_checks_total"] == st["collision_checks"] == st["n_candidates"]
    # Same seed + the n reached -> identical roadmap and answer (any n0, no deadline).
    for n0 in (100, 37):
        ref = prm_star(inst, n0, np.random.default_rng(5), mode=mode, budget_s=1e9, n_max=n)
        assert ref.stats["n_samples"] == n and not ref.stats["budget_exhausted"]
        assert ref.length == res.length and ref.node_path == res.node_path
        assert np.array_equal(ref.edges, res.edges) and np.array_equal(ref.coords, res.coords)
        assert ref.stats["collision_checks"] == st["collision_checks"]
        assert ref.stats["n_components"] == st["n_components"]
    # Same samples as the fixed-size run with the same seed and n (prefix property).
    fixed = prm_star(inst, n, np.random.default_rng(5), mode=mode)
    assert np.array_equal(fixed.coords, res.coords)


def test_budget_more_time_more_samples():
    inst = generate("random_convex", 40, 0)
    small = prm_star(inst, rng=np.random.default_rng(0), budget_s=0.1).stats["n_samples"]
    large = prm_star(inst, rng=np.random.default_rng(0), budget_s=0.6).stats["n_samples"]
    assert large > small


def test_budget_first_round_always_completes_and_n_max_cap():
    inst = generate("random_convex", 40, 0)
    res = prm_star(inst, 200, np.random.default_rng(0), budget_s=1e-6)
    assert res.stats["rounds"] == 1 and res.stats["n_samples"] == 200 and res.found
    capped = prm_star(inst, 50, np.random.default_rng(0), budget_s=30.0, n_max=400)
    # batches: 50, then max(64, ceil(0.25 n)) samples each, the last one cut to n_max
    assert capped.stats["n_samples"] == 400 and capped.stats["rounds"] == 7
    assert capped.stats["budget_exhausted"] is False
    with pytest.raises(ValueError):
        prm_star(inst, 50, np.random.default_rng(0), budget_s=1.0, n_max=10)
    with pytest.raises(ValueError):
        prm_star(inst, rng=np.random.default_rng(0), budget_s=0.0)
