"""PRM* time-budget mode: one incrementally grown roadmap (G4 decision 4)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from gcsplan.geometry import Instance, segment_is_free
from gcsplan.instances import generate, load_trap
from gcsplan.prm import UnionFind, knn_k, prm_star, radius

_HUGE = 1e9  # budget that never runs out: growth stops at n_max


def _empty_square() -> Instance:
    return Instance(bounds=[0, 0, 1, 1], obstacles=[], start=[0.1, 0.1], goal=[0.9, 0.9])


def _grown(inst, n, seed=0, mode="radius", n0=100):
    return prm_star(inst, min(n0, n), np.random.default_rng(seed), mode=mode, budget_s=_HUGE, n_max=n)


def _internal(coords):
    """Insertion order used by the budget mode: s, g, then the samples."""
    return np.vstack([coords[-2:], coords[:-2]])


def test_unionfind_grow():
    uf = UnionFind(2)
    uf.union(0, 1)
    uf.grow(5)
    assert len(uf) == 5 and uf.n_components == 4
    uf.grow(3)  # shrinking is a no-op
    assert len(uf) == 5
    uf.union(4, 1)
    assert uf.connected(0, 4) and uf.n_components == 3


@pytest.mark.parametrize("family,seed", [("random_convex", 0), ("random_nonconvex", 2), ("maze", 0)])
def test_radius_superset_of_fixed_roadmap(family, seed):
    """Edges kept from larger earlier radii only add to the fixed-size radius roadmap on the same points."""
    inst = generate(family, 5 if family == "maze" else 40, seed)
    for n in (150, 700):
        inc = _grown(inst, n, seed)
        fix = prm_star(inst, n, np.random.default_rng(seed))
        assert np.array_equal(inc.coords, fix.coords)
        e_inc = {tuple(e) for e in inc.edges.tolist()}
        e_fix = {tuple(e) for e in fix.edges.tolist()}
        assert e_fix <= e_inc and len(e_inc) > len(e_fix)
        assert inc.stats["radius"] == pytest.approx(fix.stats["radius"])  # r(N) of the final size
        if fix.found:
            assert inc.found and inc.length <= fix.length + 1e-9


def test_radius_candidates_match_bruteforce():
    """Vertex v (insertion order) is tested against every earlier vertex within r(max(v + 1, 3))."""
    inst = _empty_square()
    res = _grown(inst, 300, 3, n0=40)
    st = res.stats
    p = _internal(res.coords)
    d = np.linalg.norm(p[:, None, :] - p[None, :, :], axis=2)
    total = 0
    for v in range(1, len(p)):
        total += int((d[v, :v] <= radius(max(v + 1, 3), st["gamma"])).sum())
    assert st["n_candidates"] == total == st["collision_checks"]
    assert st["n_edges"] == total  # empty square: every candidate is free


def test_knn_candidates_are_k_nearest_earlier():
    inst = _empty_square()
    res = _grown(inst, 300, 1, mode="knn", n0=40)
    st = res.stats
    expected = sum(min(v, knn_k(v + 1, st["k_prm"])) for v in range(1, st["n_nodes"]))
    assert st["n_candidates"] == expected == st["n_edges"]
    assert st["k"] == knn_k(st["n_nodes"], st["k_prm"])
    # spot check: the last sample's edges go to its k(N) nearest earlier vertices
    p = _internal(res.coords)
    v = len(p) - 1
    k = knn_k(v + 1, st["k_prm"])
    nearest = set(np.argsort(np.linalg.norm(p[:v] - p[v], axis=1))[:k].tolist())
    to_internal = lambda i: i + 2 if i < st["n_samples"] else i - st["n_samples"]  # noqa: E731
    last = st["n_samples"] - 1  # public id of internal vertex v
    nbrs = {to_internal(int(b if a == last else a)) for a, b in res.edges.tolist() if last in (a, b)}
    assert nbrs == nearest


@pytest.mark.parametrize("mode", ["radius", "knn"])
def test_roadmap_independent_of_batches(mode):
    inst = generate("random_nonconvex", 40, 1)
    a = _grown(inst, 900, 4, mode, n0=1)
    b = _grown(inst, 900, 4, mode, n0=100)
    c = _grown(inst, 900, 4, mode, n0=900)  # one batch
    for x in (b, c):
        assert np.array_equal(a.edges, x.edges) and np.array_equal(a.coords, x.coords)
        assert a.length == x.length and a.node_path == x.node_path
    assert c.stats["rounds"] == 1 and a.stats["rounds"] > b.stats["rounds"] > 1


@pytest.mark.parametrize("mode", ["radius", "knn"])
def test_budget_edges_and_path_are_free(mode):
    inst = generate("random_nonconvex", 40, 2)
    res = prm_star(inst, rng=np.random.default_rng(0), budget_s=0.2, mode=mode)
    e = res.edges
    assert (e[:, 0] < e[:, 1]).all() and len({tuple(x) for x in e.tolist()}) == len(e)
    sub = np.random.default_rng(1).choice(len(e), size=min(300, len(e)), replace=False)
    for i, j in e[sub]:
        assert segment_is_free(res.coords[i], res.coords[j], inst)
    assert res.found
    assert np.allclose(res.path[0], inst.start) and np.allclose(res.path[-1], inst.goal)
    assert res.node_path[0] == res.stats["n_nodes"] - 2 and res.node_path[-1] == res.stats["n_nodes"] - 1
    assert np.array_equal(res.coords[res.node_path], res.path)
    for p, q in zip(res.path, res.path[1:]):
        assert segment_is_free(p, q, inst)
    length = sum(math.dist(p, q) for p, q in zip(res.path, res.path[1:]))
    assert length == pytest.approx(res.length)


def test_budget_more_samples_than_doubling_cutoff():
    """Regression for the discarded doubling round: n is no longer a power-of-two multiple of n0."""
    inst = generate("random_convex", 40, 0)
    st = prm_star(inst, rng=np.random.default_rng(0), budget_s=0.3).stats
    n = st["n_samples"]
    assert n > 100 and math.log2(n / 100) != int(math.log2(n / 100))


def test_budget_tiny_and_trap():
    for mode in ("radius", "knn"):
        res = prm_star(_empty_square(), 1, np.random.default_rng(0), mode=mode, budget_s=_HUGE, n_max=1)
        assert res.found and res.stats["n_nodes"] == 3
    res = prm_star(load_trap("enclosed_goal"), 200, np.random.default_rng(0), budget_s=0.2)
    st = res.stats
    assert not res.found and not st["st_connected"] and st["expanded"] == 0 and st["n_components"] >= 2
