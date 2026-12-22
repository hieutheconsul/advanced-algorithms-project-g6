"""W3-B4: convex restriction and temporary rounding (UB >= LB, UB = L* on exact partitions)."""

import cvxpy as cp
import numpy as np
import pytest

from gcsplan.decomp import available_kinds, decompose
from gcsplan.gcs import (
    best_restriction,
    build_gcs_graph,
    candidate_paths,
    flow_paths,
    greedy_path,
    solve_gcs,
    solve_gcs_program,
    solve_relaxation,
    solve_restriction,
)
from gcsplan.instances import generate
from gcsplan.visgraph import shortest_path_naive

try:  # HM registers itself when its module is imported (W3-B1, parallel track)
    import gcsplan.decomp.hertel_mehlhorn  # noqa: F401
except ImportError:
    pass

MAPS50 = [(fam, 10 + (seed * 30) // 24, seed) for fam in ("random_convex", "random_nonconvex") for seed in range(25)]
# Map where, without the two-cycle rows, the relaxation was weak and neither the
# greedy nor the flow-decomposition paths contained the optimal region sequence
# (the MICP does: see test below). W4-B3 (rng seeds 0-29, N=10, M=100), no
# cycle cuts: rounding="random" found L* for 17/30 (CDT) and 28/30 (HM) seeds,
# "mixed" for 24/30 (CDT) and 30/30 (HM). With the core cycle_cuts (E1 freeze,
# decision 5) both roundings find L* for 30/30 seeds on CDT and HM, so the
# former xfail is dropped.
ROUNDING_GAP = {("random_convex", 33, 19)}
# (kind, map) where the cycle-cut relaxation splits its flow between two
# suboptimal region sequences and gives the optimal one zero flow, so no
# flow-guided rounding (ours or Drake's: same UB 103.958 vs L* 87.200) can find it;
# 0/30 seeds for "mixed" and "random". Without cycle cuts "mixed" finds L*.
CYCLE_CUT_ROUNDING_GAP = {("hm", "random_convex", 13, 3)}
KINDS = ["cdt", "hm"]


def _params():
    out = []
    for kind in KINDS:
        for m in MAPS50:
            marks = []
            if kind not in available_kinds():
                marks.append(pytest.mark.skip(reason=f"decomposition {kind!r} not available"))
            elif (kind, *m) in CYCLE_CUT_ROUNDING_GAP:
                marks.append(pytest.mark.xfail(reason="optimal region sequence has zero relaxed flow with cycle "
                                                      "cuts; flow-guided rounding cannot reach it", strict=False))
            out.append(pytest.param(kind, *m, marks=marks, id=f"{kind}-{m[0]}-{m[1]}-{m[2]}"))
    return out


def _check_waypoints(g, res, eps):
    wp = res.waypoints
    regs = res.regions
    np.testing.assert_array_equal(wp[0], g.start)
    np.testing.assert_array_equal(wp[-1], g.goal)
    assert len(wp) == len(regs) + 1
    # segment i (wp[i] -> wp[i+1]) lies in region regs[i]: both endpoints in it
    for i, r in enumerate(regs):
        R = g.region(r)
        assert R.contains(wp[i], eps) and R.contains(wp[i + 1], eps)


@pytest.mark.parametrize("kind,fam,size,seed", _params())
def test_ub_equals_optimum_on_exact_partition(kind, fam, size, seed):
    inst = generate(fam, size, seed)
    L, _, _ = shortest_path_naive(inst)
    out = solve_gcs(inst, kind=kind)
    assert out["status"] == "optimal" and out["feasible"]
    assert out["UB"] >= out["LB"] - 1e-6
    assert out["UB"] >= L - 1e-6  # a restriction path is collision-free
    dec = decompose(inst, kind=kind)
    g = build_gcs_graph(dec, inst.start, inst.goal)
    res = solve_restriction(g, out["regions"])
    _check_waypoints(g, res, dec.eps)
    assert abs(out["UB"] - L) < 1e-6


def test_greedy_path_is_simple_and_deterministic():
    inst = generate("random_nonconvex", 30, 8)
    g = build_gcs_graph(decompose(inst), inst.start, inst.goal)
    y = solve_relaxation(g).y
    p1, p2 = greedy_path(g, y), greedy_path(g, y)
    assert p1 == p2 and len(set(p1)) == len(p1)
    assert p1[0] in g.start_regions and p1[-1] in g.goal_regions
    for a, b in zip(p1, p1[1:]):
        g.edge_id(a, b)  # consecutive regions are adjacent
    # backtracking: works even with y = 0 everywhere
    assert greedy_path(g, np.zeros(g.n_edges)) is not None


def test_flow_paths_and_best_restriction():
    inst = generate("random_convex", 28, 15)
    g = build_gcs_graph(decompose(inst), inst.start, inst.goal)
    rel = solve_relaxation(g)
    fps = flow_paths(g, rel.y)
    assert fps and all(len(set(p)) == len(p) for p in fps)
    cands = candidate_paths(g, rel.y)
    assert cands[0] == greedy_path(g, rel.y)
    best, n = best_restriction(g, rel.y)
    assert n == len(cands)
    assert best.UB <= solve_restriction(g, cands[0]).UB + 1e-9
    assert best.UB >= rel.LB - 1e-6


def test_restriction_single_region_and_bad_sequence():
    inst = generate("random_convex", 10, 0)
    g = build_gcs_graph(decompose(inst), inst.start, inst.goal)
    r0 = g.start_regions[0]
    res = solve_restriction(g, [r0])
    assert res.UB == pytest.approx(np.linalg.norm(g.goal - g.start))
    nonadj = next(r for r in range(g.n_regions) if r != r0 and r not in g.decomposition.neighbors(r0))
    with pytest.raises(KeyError):
        solve_restriction(g, [r0, nonadj])


@pytest.mark.skipif("SCIP" not in cp.installed_solvers(), reason="SCIP not installed")
def test_restriction_on_micp_sequence_is_exact():
    # the known rounding-gap map: the model and the facet constraint are right,
    # only the rounding misses the sequence
    fam, size, seed = next(iter(ROUNDING_GAP))
    inst = generate(fam, size, seed)
    L, _, _ = shortest_path_naive(inst)
    g = build_gcs_graph(decompose(inst), inst.start, inst.goal)
    mic = solve_gcs_program(g, relax=False, solver="SCIP")
    seq = greedy_path(g, np.round(mic.y))
    assert abs(solve_restriction(g, seq).UB - L) < 1e-6


# --------------------------------------------------------------------------- #
# G4 amendment decision 9: direct Clarabel restriction == cvxpy reference
# --------------------------------------------------------------------------- #
DIRECT_CASES = [
    ("cdt", {}), ("hm", {}), ("trapezoid", {}), ("boxes", {"n_cells": 16}), ("boxes", {"n_cells": 32}),
    ("cdt", {"max_area": 20}),
]


def _direct_case_graphs(kind, kw, seeds=range(4)):
    for fam in ("random_convex", "random_nonconvex"):
        for seed in seeds:
            inst = generate(fam, 20 + seed, seed)
            g = build_gcs_graph(decompose(inst, kind=kind, **kw), inst.start, inst.goal)
            if g.reachable():
                yield g, seed


@pytest.mark.parametrize("kind,kw", DIRECT_CASES, ids=[f"{k}-{'-'.join(f'{a}{b}' for a, b in kw.items()) or 'plain'}"
                                                       for k, kw in DIRECT_CASES])
def test_direct_matches_cvxpy(kind, kw):
    if kind not in available_kinds():
        pytest.skip(f"decomposition {kind!r} not available")
    from gcsplan.gcs.rounding import random_path

    n = n_overlap = 0
    for g, seed in _direct_case_graphs(kind, kw):
        rel = solve_relaxation(g)
        rng = np.random.default_rng(seed)
        cands = candidate_paths(g, rel.y) + [random_path(g, rel.y, rng) for _ in range(3)]
        for seq in cands:
            ref = solve_restriction(g, seq, method="cvxpy")
            new = solve_restriction(g, seq)  # default: direct Clarabel
            assert new.status == ref.status == "optimal"
            assert abs(new.UB - ref.UB) <= 1e-8 * ref.UB
            scale = max(1.0, float(np.abs(ref.waypoints).max()))
            assert np.abs(new.waypoints - ref.waypoints).max() <= 1e-8 * scale
            assert new.regions == ref.regions
            n += 1
            n_overlap += sum(g.facet(g.edge_id(a, b)) is None for a, b in zip(seq, seq[1:]))
    assert n > 0
    if kind == "boxes":
        assert n_overlap > 0  # the overlap (H-form) branch is exercised


def test_conic_data_layout_matches_cvxpy():
    """The assembled data are cvxpy's own canonical data (why the solutions coincide)."""
    import gcsplan.gcs.restriction as R

    inst = generate("random_nonconvex", 24, 3)
    for kind, kw in (("cdt", {}), ("boxes", {"n_cells": 16}), ("trapezoid", {})):
        if kind not in available_kinds():
            continue
        g = build_gcs_graph(decompose(inst, kind=kind, **kw), inst.start, inst.goal)
        seq = candidate_paths(g, solve_relaxation(g).y)[0]
        if len(seq) < 2:
            continue
        edges = [g.edge_id(a, b) for a, b in zip(seq, seq[1:])]
        d = R.restriction_conic_data(g, seq, edges)
        # rebuild the reference model and let cvxpy canonicalise it
        k = len(seq)
        x = cp.Variable((k - 1, 2), name="x")
        cons = []
        for i, e in enumerate(edges):
            f = g.facet(e)
            if f is not None:
                lam = cp.Variable(name=f"lam{i}")
                cons += [x[i] == f[0] + lam * (f[1] - f[0]), lam >= 0, lam <= 1]
            else:
                Ru, Rv = g.region(seq[i]), g.region(seq[i + 1])
                cons += [Ru.A @ x[i] <= Ru.b, Rv.A @ x[i] <= Rv.b]
        pts = cp.vstack([g.start.reshape(1, 2), x, g.goal.reshape(1, 2)])
        prob = cp.Problem(cp.Minimize(cp.sum(cp.norm(pts[1:] - pts[:-1], 2, axis=1))), cons)
        data, _, _ = prob.get_problem_data("CLARABEL")
        assert (data["dims"].zero, data["dims"].nonneg, list(data["dims"].soc)) == (d.n_zero, d.n_nonneg, [3] * k)
        np.testing.assert_array_equal(data["c"], d.q)
        np.testing.assert_array_equal(data["b"], d.b)
        assert (abs(sp_csc(data["A"]) - d.A)).max() == 0


def sp_csc(a):
    import scipy.sparse as sp

    return sp.csc_matrix(a)


def test_restriction_method_and_settings_validation():
    inst = generate("random_nonconvex", 24, 3)
    g = build_gcs_graph(decompose(inst), inst.start, inst.goal)
    seq = candidate_paths(g, solve_relaxation(g).y)[0]
    assert len(seq) >= 3
    with pytest.raises(ValueError):
        solve_restriction(g, seq, method="mosek")
    with pytest.raises(TypeError):
        solve_restriction(g, seq, solver_opts={"no_such_setting": 1})
    loose = solve_restriction(g, seq, solver_opts={"tol_gap_abs": 1e-6, "tol_gap_rel": 1e-6})
    assert loose.status in ("optimal", "optimal_inaccurate")
    assert loose.UB == pytest.approx(solve_restriction(g, seq).UB, rel=1e-5)
