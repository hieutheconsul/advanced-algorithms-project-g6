"""Sweep == naive property test (W3-A3) and pruning invariance (W3-A4).

200 tuning maps (seeds 0-99 x {random_convex, random_nonconvex}, sizes
20-60 vertices) plus mazes and the three trap maps: the rotational sweep
must give exactly the naive edge set (compared by labels) and the same A*
length. Tuning seeds only (Plan §2.4: never seeds >= 1000 here).
"""

from __future__ import annotations

import math

import pytest

from gcsplan.instances import TRAP_NAMES, generate, load_trap
from gcsplan.visgraph import astar, build_visgraph_naive, build_visgraph_sweep, optimal_length

FAMILIES = ("random_convex", "random_nonconvex")


def _size(seed: int) -> int:
    return 20 + (7 * seed) % 41  # 20..60


def _check_equal(inst):
    vn = build_visgraph_naive(inst)
    vs = build_visgraph_sweep(inst)
    assert vs.labels == vn.labels
    missing, extra = vn.edge_set() - vs.edge_set(), vs.edge_set() - vn.edge_set()
    assert not missing and not extra, (sorted(map(tuple, missing))[:5], sorted(map(tuple, extra))[:5])
    ln = astar(vn.adj, vn.coords, vn.s, vn.g).length
    ls = astar(vs.adj, vs.coords, vs.s, vs.g).length
    assert ln == ls or (math.isinf(ln) and math.isinf(ls))
    return vs


@pytest.mark.parametrize("family", FAMILIES)
@pytest.mark.parametrize("seed", range(100))
def test_sweep_equals_naive_random(family, seed):
    _check_equal(generate(family, _size(seed), seed))


@pytest.mark.parametrize("seed", range(12))
def test_sweep_equals_naive_maze(seed):
    _check_equal(generate("maze", 4 + seed % 8, seed))


@pytest.mark.parametrize("name", TRAP_NAMES)
def test_sweep_equals_naive_traps(name):
    _check_equal(load_trap(name))


def test_trap_feasibility():
    assert optimal_length(load_trap("enclosed_goal"))[0] == math.inf
    assert math.isfinite(optimal_length(load_trap("narrow_gap"))[0])


@pytest.mark.parametrize("family", FAMILIES)
@pytest.mark.parametrize("seed", range(25))
def test_prune_keeps_optimum(family, seed):
    inst = generate(family, _size(seed), seed)
    L0, _, s0 = optimal_length(inst)
    L1, _, s1 = optimal_length(inst, prune="supporting")
    assert s1["n_edges"] <= s0["n_edges"]
    assert L1 == pytest.approx(L0, rel=1e-12, abs=1e-12) or (math.isinf(L0) and math.isinf(L1))
