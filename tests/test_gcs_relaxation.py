"""W3-B3: GCS convex relaxation (LB <= L*, infeasibility, timing fields, shared model)."""

import cvxpy as cp
import numpy as np
import pytest

from gcsplan.decomp import decompose
from gcsplan.gcs import build_gcs_graph, build_gcs_program, solve_gcs_program, solve_relaxation
from gcsplan.instances import generate, load_trap
from gcsplan.visgraph import shortest_path_naive

# 50 maps: two families, seeds 0-24 (tuning seeds), sizes spread over 10-40
MAPS50 = [(fam, 10 + (seed * 30) // 24, seed) for fam in ("random_convex", "random_nonconvex") for seed in range(25)]
IDS50 = [f"{f}-{n}-{s}" for f, n, s in MAPS50]


def _graph(inst, kind="cdt"):
    return build_gcs_graph(decompose(inst, kind=kind), inst.start, inst.goal)


@pytest.mark.parametrize("fam,size,seed", MAPS50, ids=IDS50)
def test_lb_below_optimum(fam, size, seed):
    inst = generate(fam, size, seed)
    L, _, _ = shortest_path_naive(inst)
    res = solve_relaxation(_graph(inst))
    assert res.status == "optimal"
    assert res.LB <= L + 1e-6
    assert res.LB >= np.linalg.norm(np.subtract(inst.goal, inst.start)) - 1e-6  # straight line is a lower bound too
    assert res.y.shape == res.z[:, 0].shape and res.zp.shape == res.z.shape
    assert np.all((res.y >= 0) & (res.y <= 1))
    assert res.compile_time_s > 0 and res.solve_time_s > 0


def test_flow_and_perspective_hold():
    inst = generate("random_nonconvex", 30, 4)
    g = _graph(inst)
    res = solve_relaxation(g)
    y, z, zp = res.y, res.z, res.zp
    tol = 1e-6
    assert abs(y[g.source_edges].sum() - 1) < tol and abs(y[g.target_edges].sum() - 1) < tol
    for v in range(g.n_regions):
        ie, oe = g.in_edges(v), g.out_edges(v)
        assert abs(y[ie].sum() - y[oe].sum()) < tol
        assert y[ie].sum() <= 1 + tol
        np.testing.assert_allclose(zp[ie].sum(axis=0), z[oe].sum(axis=0), atol=1e-5)
    for e in range(g.n_edges):
        u, v = int(g.tail[e]), int(g.head[e])
        if g.is_region(u):
            R = g.region(u)
            assert np.all(R.A @ z[e] <= R.b * y[e] + 1e-5)
            if g.is_region(v):  # edge intersection: entry point also in X_u
                assert np.all(R.A @ zp[e] <= R.b * y[e] + 1e-5)
        if g.is_region(v):
            R = g.region(v)
            assert np.all(R.A @ zp[e] <= R.b * y[e] + 1e-5)
    np.testing.assert_allclose(z[g.source_edges], np.outer(y[g.source_edges], g.start), atol=1e-6)
    np.testing.assert_allclose(zp[g.target_edges], np.outer(y[g.target_edges], g.goal), atol=1e-6)


def test_constraints_are_vectorised():
    # the number of cvxpy constraints must not grow with the number of edges
    counts = []
    for size in (10, 40):
        inst = generate("random_convex", size, 0)
        counts.append(len(build_gcs_program(_graph(inst)).problem.constraints))
    assert counts[0] == counts[1] <= 16


def test_enclosed_goal_reported_cleanly():
    inst = load_trap("enclosed_goal")
    g = _graph(inst)
    res = solve_relaxation(g)
    assert res.status == "disconnected" and not res.feasible
    assert res.LB == float("inf") and res.y is None and res.reason
    # without the BFS precheck the solver itself certifies infeasibility
    res2 = solve_relaxation(g, precheck=False)
    assert res2.status in ("infeasible", "infeasible_inaccurate") and res2.LB == float("inf") and res2.reason


def test_start_outside_free_space():
    inst = generate("random_convex", 10, 0)
    g = build_gcs_graph(decompose(inst), np.asarray(inst.obstacles[0].vertices).mean(axis=0), inst.goal)
    res = solve_relaxation(g)
    assert res.status == "disconnected" and "start" in res.reason


def test_relax_switch_builds_boolean_model():
    inst = generate("random_convex", 10, 0)
    prog = build_gcs_program(_graph(inst), relax=False, two_cycle_cut=True)
    assert prog.y.attributes["boolean"] and prog.problem.is_mixed_integer()
    assert prog.constraints_on["relax"] is False and prog.constraints_on["two_cycle_cut"] is True
    assert prog.constraints_on["cycle_cuts"] is True  # on by default for the MICP too


@pytest.mark.parametrize("fam,size,seed", [("random_convex", 30, 1), ("random_nonconvex", 30, 1)])
def test_cycle_cuts_tighten_and_ablation_flag(fam, size, seed):
    inst = generate(fam, size, seed)
    L, _, _ = shortest_path_naive(inst)
    g = _graph(inst)
    on = solve_relaxation(g)
    off = solve_relaxation(g, cycle_cuts=False)
    assert on.constraints_on["cycle_cuts"] is True and off.constraints_on["cycle_cuts"] is False
    assert off.LB <= on.LB * (1 + 1e-7) and on.LB <= L + 1e-6
    assert on.LB > off.LB * (1 + 1e-4)  # strictly tighter on these maps
    n_on = len(build_gcs_program(g).problem.constraints)
    assert len(build_gcs_program(g, cycle_cuts=False).problem.constraints) == n_on - 1  # one vectorised block


@pytest.mark.skipif("SCIP" not in cp.installed_solvers(), reason="SCIP not installed")
@pytest.mark.parametrize("fam,size,seed", [("random_convex", 12, 2), ("random_nonconvex", 14, 5)])
def test_micp_equals_optimum_on_cdt(fam, size, seed):
    # exactness of the model (with edge_intersection) on an exact partition
    inst = generate(fam, size, seed)
    L, _, _ = shortest_path_naive(inst)
    g = _graph(inst)
    lb = solve_relaxation(g).LB
    res = solve_gcs_program(g, relax=False, solver="SCIP")
    assert res.status == "optimal"
    assert lb <= res.LB + 1e-6
    assert abs(res.LB - L) <= 1e-5 * max(1.0, L)


# --------------------------------------------------------------------------- #
# G4 amendment decision 10: Clarabel accuracy on larger graphs
# --------------------------------------------------------------------------- #
def test_clarabel_settings_on_refined_cdt():
    """~160-region refined CDT (an E2 size): optimal with the adopted Clarabel settings, LB <= L*."""
    from gcsplan.gcs.solvers import CLARABEL_STATIC_REG, clarabel_opts

    inst = generate("random_nonconvex", 60, 0)
    g = build_gcs_graph(decompose(inst, kind="cdt", max_area=100), inst.start, inst.goal)
    assert g.n_regions > 150
    res = solve_relaxation(g)
    assert res.status == "optimal"
    assert res.solver_options["static_regularization_constant"] == CLARABEL_STATIC_REG
    assert clarabel_opts(static_reg=None).get("static_regularization_constant") is None
    L, _, _ = shortest_path_naive(inst)
    assert res.LB <= L * (1 + 1e-8)


def test_normalized_frame_gives_same_solution():
    inst = generate("random_nonconvex", 30, 4)
    g = _graph(inst)
    a = solve_relaxation(g)
    b = solve_relaxation(g, normalize=True)
    assert b.constraints_on["normalize"] and not a.constraints_on["normalize"]
    assert b.LB == pytest.approx(a.LB, rel=1e-5)
    # z, zp are mapped back to map coordinates: singleton rows are y * start / y * goal
    se, te = g.source_edges, g.target_edges
    np.testing.assert_allclose(b.z[se], b.y[se, None] * g.start, atol=1e-5)
    np.testing.assert_allclose(b.zp[te], b.y[te, None] * g.goal, atol=1e-5)
    np.testing.assert_allclose(b.y, a.y, atol=1e-4)
