"""W4-B1 / W4-B2: full GCS MICP and the solver adapter."""

import math

import cvxpy as cp
import numpy as np
import pytest

from gcsplan.decomp import available_kinds, decompose
from gcsplan.gcs import build_gcs_graph, solve_micp, solve_relaxation
from gcsplan.gcs.solvers import (
    clarabel_opts,
    micp_solver_opts,
    mosek_available,
    pick_micp_solver,
    scip_route,
    solve_problem,
    solver_version,
)
from gcsplan.instances import generate, load_trap
from gcsplan.visgraph import optimal_length

try:  # HM registers itself on import
    import gcsplan.decomp.hertel_mehlhorn  # noqa: F401
except ImportError:
    pass

pytestmark = pytest.mark.skipif(scip_route() != "cvxpy" and not mosek_available(), reason="no MISOCP solver")

# 30 small maps (<= 40 regions on CDT), tuning seeds only
SMALL = [(fam, 6 + seed % 5, seed) for fam in ("random_convex", "random_nonconvex") for seed in range(15)]


def _graph(inst, kind="cdt"):
    return build_gcs_graph(decompose(inst, kind=kind), inst.start, inst.goal)


@pytest.mark.parametrize("fam,size,seed", SMALL, ids=[f"{f}-{n}-{s}" for f, n, s in SMALL])
def test_lb_below_micp_small_maps(fam, size, seed):
    inst = generate(fam, size, seed)
    g = _graph(inst)
    assert g.n_regions <= 40
    lb = solve_relaxation(g).LB
    mic = solve_micp(g, time_limit_s=120)
    assert mic.status == "optimal", mic.reason
    assert lb <= mic.value + 1e-6
    assert mic.constraints_on["degree_cap"] and mic.constraints_on["two_cycle_cut"]
    assert mic.constraints_on["relax"] is False
    # returned polyline: starts/ends right, its length is the objective
    wp = mic.waypoints
    np.testing.assert_allclose(wp[0], inst.start)
    np.testing.assert_allclose(wp[-1], inst.goal)
    assert len(wp) == len(mic.regions) + 1
    assert abs(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum() - mic.value) <= 1e-5 * max(1.0, mic.value)


EXACT = [("random_convex", 12, 2), ("random_nonconvex", 14, 5), ("random_convex", 20, 7), ("random_nonconvex", 18, 11)]


@pytest.mark.parametrize("kind", ["cdt", "hm"])
@pytest.mark.parametrize("fam,size,seed", EXACT, ids=[f"{f}-{n}-{s}" for f, n, s in EXACT])
def test_micp_equals_optimum_on_exact_partition(kind, fam, size, seed):
    if kind not in available_kinds():
        pytest.skip(f"decomposition {kind!r} not available")
    inst = generate(fam, size, seed)
    L, _, _ = optimal_length(inst)
    mic = solve_micp(_graph(inst, kind), time_limit_s=120)
    assert mic.status == "optimal"
    assert abs(mic.value - L) <= 1e-5 * max(1.0, L)
    assert mic.solver in ("SCIP", "MOSEK") and mic.solver_version


def test_micp_disconnected_and_flags():
    g = _graph(load_trap("enclosed_goal"))
    mic = solve_micp(g)
    assert mic.status == "disconnected" and mic.value == math.inf and not mic.feasible and mic.reason
    mic2 = solve_micp(g, precheck=False, time_limit_s=30)
    assert mic2.status in ("infeasible", "infeasible_inaccurate") and mic2.value == math.inf


def test_time_limit_never_crashes():
    inst = generate("random_convex", 33, 19)
    mic = solve_micp(_graph(inst), time_limit_s=0.01)
    assert mic.status in ("time_limit", "optimal")
    if mic.status == "time_limit":
        assert mic.reason
        if mic.feasible:  # incumbent kept
            assert math.isfinite(mic.value)


def test_adapter_choice_and_options():
    name = pick_micp_solver("auto")
    assert name == ("MOSEK" if mosek_available() else "SCIP")
    with pytest.raises(ValueError):
        pick_micp_solver("GUROBI")
    o = micp_solver_opts("SCIP", 10, 1e-6)["scip_params"]
    assert o["limits/time"] == 10 and o["limits/gap"] == 1e-6 and o["lp/threads"] == 1
    m = micp_solver_opts("MOSEK", 10, 1e-6)["mosek_params"]
    assert m["MSK_IPAR_NUM_THREADS"] == 1 and m["MSK_DPAR_MIO_TOL_REL_GAP"] == 1e-6
    assert clarabel_opts()["max_threads"] == 1
    assert solver_version("CLARABEL") and solver_version("SCIP")


def test_solve_problem_reports_status_and_relaxation_flag():
    x = cp.Variable(2)
    prob = cp.Problem(cp.Minimize(cp.norm(x - np.array([1.0, 2.0]))), [cp.sum(x) == 1])
    info = solve_problem(prob, "CLARABEL", clarabel_opts())
    assert info.status == "optimal" and info.has_solution and not info.inaccurate
    assert info.value == pytest.approx(math.sqrt(2.0), abs=1e-6)
    res = solve_relaxation(_graph(generate("random_convex", 10, 0)))
    assert res.solver_options["max_threads"] == 1 and res.inaccurate is False


@pytest.mark.skipif(not (mosek_available() and scip_route() == "cvxpy"), reason="needs both MOSEK and SCIP")
@pytest.mark.parametrize("seed", range(10))
def test_mosek_and_scip_agree(seed):
    g = _graph(generate("random_nonconvex", 12, seed))
    a = solve_micp(g, solver="MOSEK", time_limit_s=120)
    b = solve_micp(g, solver="SCIP", time_limit_s=120)
    assert a.status == b.status == "optimal"
    assert abs(a.value - b.value) <= 1e-5 * max(1.0, a.value)
