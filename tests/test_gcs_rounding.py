"""W4-B3: randomised rounding with early-stop certificate."""

import numpy as np
import pytest

from gcsplan.decomp import decompose
from gcsplan.gcs import (
    build_gcs_graph,
    candidate_paths,
    random_path,
    randomized_rounding,
    solve_gcs,
    solve_micp,
    solve_relaxation,
)
from gcsplan.gcs.solvers import mosek_available, scip_route
from gcsplan.instances import generate

HAVE_MICP = scip_route() == "cvxpy" or mosek_available()


def _setup(fam, size, seed):
    inst = generate(fam, size, seed)
    g = build_gcs_graph(decompose(inst), inst.start, inst.goal)
    return inst, g, solve_relaxation(g)


def test_random_path_is_simple_and_seeded():
    _, g, rel = _setup("random_nonconvex", 30, 8)
    p1 = random_path(g, rel.y, np.random.default_rng(3))
    p2 = random_path(g, rel.y, np.random.default_rng(3))
    assert p1 == p2 and len(set(p1)) == len(p1)
    assert p1[0] in g.start_regions and p1[-1] in g.goal_regions
    for a, b in zip(p1, p1[1:]):
        g.edge_id(a, b)
    with pytest.raises(TypeError):
        random_path(g, rel.y, 3)


def test_random_path_backtracks_and_respects_support():
    _, g, rel = _setup("random_convex", 20, 4)
    y = rel.y.copy()
    p = random_path(g, y, np.random.default_rng(0))
    assert all(y[g.edge_id(a, b)] > 1e-9 for a, b in zip(p, p[1:]))
    # uniform weights: many dead ends, still a simple s-t path
    rng = np.random.default_rng(1)
    for _ in range(20):
        q = random_path(g, np.ones(g.n_edges), rng)
        assert q is not None and len(set(q)) == len(q)
    assert random_path(g, np.zeros(g.n_edges), rng) is None


def test_same_seed_same_result():
    _, g, rel = _setup("random_convex", 33, 19)
    a = randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(7))
    b = randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(7))
    assert a.candidates == b.candidates and a.UB == b.UB and a.best.regions == b.best.regions
    assert a.n_candidates <= 10 and a.n_trials <= 100


def test_early_stop_flag():
    # a map whose relaxation is tight: the first candidate certifies optimality
    for seed in range(10):
        _, g, rel = _setup("random_convex", 12, seed)
        r = randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(0))
        if r.certified_optimal:
            assert r.gap < 1e-6 and r.n_candidates == len(r.ub_history)
            # stopped as soon as the certificate fired
            assert r.ub_history[-1] == pytest.approx(r.UB)
            assert all((u - rel.LB) / rel.LB >= 1e-6 for u in r.ub_history[:-1])
            break
    else:
        pytest.fail("no tight relaxation among 10 small maps")
    # without early stop the sampler keeps going (or runs out of distinct paths)
    r2 = randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(0), early_stop=False)
    assert r2.n_trials >= r.n_trials and r2.UB <= r.UB + 1e-9
    # a loose LB never certifies
    r3 = randomized_rounding(g, rel.y, 0.5 * rel.LB, np.random.default_rng(0))
    assert not r3.certified_optimal


@pytest.mark.skipif(not HAVE_MICP, reason="no MISOCP solver")
@pytest.mark.parametrize("fam,size,seed", [("random_convex", 15, s) for s in range(4)]
                         + [("random_nonconvex", 15, s) for s in range(4)] + [("random_convex", 33, 19)])
def test_ub_at_least_micp(fam, size, seed):
    _, g, rel = _setup(fam, size, seed)
    mic = solve_micp(g, time_limit_s=120)
    assert mic.status == "optimal"
    for s in range(3):
        r = randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(s))
        # MICP value is SCIP's incumbent: exact only up to its feasibility/gap tolerances (~1e-6 rel)
        assert r.UB >= mic.value - 1e-5 * mic.value
        assert r.UB >= mic.bound - 1e-6
        assert rel.LB <= mic.value + 1e-6


def test_extra_candidates_never_worse_and_solve_gcs_modes():
    inst, g, rel = _setup("random_convex", 28, 15)
    extra = candidate_paths(g, rel.y)
    r = randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(0), extra_candidates=extra)
    assert r.candidates[: len(extra)] == extra[: len(r.candidates)]
    flow = solve_gcs(inst, rounding="flow")
    mixed = solve_gcs(inst)  # default "mixed"
    assert mixed["rounding"] == "mixed" and mixed["rounding_seed"] == 0
    assert mixed["UB"] <= flow["UB"] + 1e-9
    a = solve_gcs(inst, rounding="random", seed=5)
    b = solve_gcs(inst, rounding="random", rng=np.random.default_rng(5))
    assert a["regions"] == b["regions"] and a["rounding_seed"] == 5 and b["rounding_seed"] is None
    assert {"certified_optimal", "n_trials"} <= set(a)
    with pytest.raises(ValueError):
        solve_gcs(inst, rounding="nope")
