"""Tests for PRM* v1 (W2-C5 / W2-C7)."""

from __future__ import annotations

import math

import numpy as np
import pytest
import shapely

from gcsplan.geometry import Instance, segment_is_free
from gcsplan.instances import generate, load_trap
from gcsplan.prm import free_area, gamma_star, prm_star, radius, sample_free
from gcsplan.visgraph import shortest_path_naive

SQ = [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]]


def _one_square() -> Instance:
    """docs/schema.md §4 example: L* = 2 sqrt(34)."""
    return Instance(bounds=[0, 0, 10, 10], obstacles=[SQ], start=[1, 1], goal=[9, 9])


def test_gamma_star_hand_computation():
    # d = 2, mu = 96 (10x10 box minus a 2x2 square):
    # 2 * (3/2)^(1/2) * (96/pi)^(1/2) = 2 * sqrt(1.5 * 96 / pi) = 2 * sqrt(144/pi) = 24/sqrt(pi)
    assert gamma_star(96.0) == pytest.approx(24.0 / math.sqrt(math.pi), rel=1e-12)
    assert gamma_star(math.pi) == pytest.approx(2.0 * math.sqrt(1.5), rel=1e-12)
    # d = 1: 2 * 2 * (mu / 2)
    assert gamma_star(3.0, d=1) == pytest.approx(6.0, rel=1e-12)
    with pytest.raises(ValueError):
        gamma_star(0.0)


def test_free_area_uses_shapely_not_bbox():
    assert free_area(_one_square()) == pytest.approx(96.0)


def test_radius_formula_and_monotone():
    assert radius(100, 2.0) == pytest.approx(2.0 * math.sqrt(math.log(100) / 100))
    ns = [3, 10, 100, 1000, 10_000, 100_000]
    rs = [radius(n, 10.0) for n in ns]
    assert all(a > b for a, b in zip(rs, rs[1:]))
    with pytest.raises(ValueError):
        radius(1, 1.0)


def test_stats_and_gamma_factor():
    res = prm_star(_one_square(), 300, np.random.default_rng(0), gamma_factor=1.5)
    st = res.stats
    for k in ("n_samples", "n_nodes", "n_edges", "radius", "gamma", "gamma_star", "collision_checks",
              "expanded", "build_time_s", "query_time_s"):
        assert k in st
    assert st["n_samples"] == 300 and st["n_nodes"] == 302
    assert st["gamma"] == pytest.approx(1.5 * st["gamma_star"])
    assert st["radius"] == pytest.approx(radius(302, st["gamma"]))
    assert st["n_edges"] == len(res.edges) <= st["collision_checks"]


def test_rng_required_and_modes():
    with pytest.raises(TypeError):
        prm_star(_one_square(), 10, 0)
    with pytest.raises(TypeError):
        prm_star(_one_square(), None, np.random.default_rng(0))  # n_samples or budget_s needed
    with pytest.raises(ValueError):
        prm_star(_one_square(), 10, np.random.default_rng(0), mode="bogus")


def test_samples_are_free_and_in_bounds():
    inst = generate("random_nonconvex", 60, 3)
    pts = sample_free(inst, 500, np.random.default_rng(1))
    assert pts.shape == (500, 2)
    fs = inst.free_space()
    assert shapely.contains_xy(fs, pts[:, 0], pts[:, 1]).all()


def test_determinism():
    inst = generate("random_convex", 40, 1)
    a = prm_star(inst, 500, np.random.default_rng(42))
    b = prm_star(inst, 500, np.random.default_rng(42))
    assert a.length == b.length
    assert np.array_equal(a.path, b.path)
    assert np.array_equal(a.edges, b.edges)
    c = prm_star(inst, 500, np.random.default_rng(43))
    assert not np.array_equal(a.coords, c.coords)


@pytest.mark.parametrize("family,size,seed", [("random_convex", 40, 0), ("random_nonconvex", 40, 2), ("maze", 5, 0)])
def test_every_edge_is_free(family, size, seed):
    inst = generate(family, size, seed)
    res = prm_star(inst, 400, np.random.default_rng(seed))
    assert len(res.edges) > 0
    for i, j in res.edges:
        assert segment_is_free(res.coords[i], res.coords[j], inst)
    if res.found:
        for p, q in zip(res.path, res.path[1:]):
            assert segment_is_free(p, q, inst)


def test_open_map_near_optimal():
    inst = _one_square()
    L_star = shortest_path_naive(inst)[0]
    assert L_star == pytest.approx(2 * math.sqrt(34))
    res = prm_star(inst, 2000, np.random.default_rng(0))
    assert res.found
    assert res.length >= L_star - 1e-9
    assert res.length <= 1.10 * L_star
    assert np.allclose(res.path[0], inst.start) and np.allclose(res.path[-1], inst.goal)


def test_enclosed_goal_no_path():
    res = prm_star(load_trap("enclosed_goal"), 1000, np.random.default_rng(0))
    assert math.isinf(res.length) and res.path is None and not res.found


@pytest.mark.parametrize("seed", range(5))
def test_random_convex_finds_path(seed):
    inst = generate("random_convex", 40, seed)
    L_star = shortest_path_naive(inst)[0]
    res = prm_star(inst, 1000, np.random.default_rng(seed))
    assert res.found
    assert res.length >= L_star - 1e-9


def test_no_obstacles():
    inst = Instance(bounds=[0, 0, 1, 1], obstacles=[], start=[0.1, 0.1], goal=[0.9, 0.9])
    res = prm_star(inst, 200, np.random.default_rng(0))
    L = math.hypot(0.8, 0.8)
    assert res.found and L - 1e-12 <= res.length <= 1.05 * L
