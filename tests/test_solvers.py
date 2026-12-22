"""Solver smoke tests (W1-B3).

CI must pass with only licence-free solvers: Clarabel (SOCP) and SCIP (MISOCP).
MOSEK is the preferred exact MISOCP solver, but its licence is personal, so its
test is skipped when MOSEK is not installed or no licence is found.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest

cp = pytest.importorskip("cvxpy")

TOL = 1e-5


def _mosek_licence_found() -> bool:
    if os.environ.get("MOSEKLM_LICENSE_FILE"):
        return True
    return (Path.home() / "mosek" / "mosek.lic").is_file()


MOSEK_AVAILABLE = "MOSEK" in cp.installed_solvers() and _mosek_licence_found()
SCIP_VIA_CVXPY = "SCIP" in cp.installed_solvers()


def _socp_problem():
    """min ||x - c||_2  s.t.  sum(x) == 1, x >= 0.

    Projection of c = (1, 1, 0) onto the probability simplex: x* = (0.5, 0.5, 0),
    optimal value ||(0.5, 0.5, 0)|| = sqrt(0.5).
    """
    c = np.array([1.0, 1.0, 0.0])
    x = cp.Variable(3)
    prob = cp.Problem(cp.Minimize(cp.norm(x - c, 2)), [cp.sum(x) == 1, x >= 0])
    return prob, x, np.array([0.5, 0.5, 0.0]), np.sqrt(0.5)


def _misocp_problem():
    """3-variable MISOCP: min ||(x, y) - (0.6, 1.7)||_2 + 0.1 z
    s.t. x, y integer, z binary, x + y <= 2 + z, 0 <= x, y <= 3.

    With z = 0 the best integer point with x + y <= 2 is (0, 2) or (1, 1):
    distances sqrt(0.36 + 0.09) = sqrt(0.45) and sqrt(0.16 + 0.49) = sqrt(0.65).
    With z = 1 (cost 0.1) the point (1, 2) has distance sqrt(0.16 + 0.09) = 0.5,
    total 0.6 < sqrt(0.45) ~ 0.6708. Optimum: x = 1, y = 2, z = 1, value 0.6.
    """
    x = cp.Variable(integer=True)
    y = cp.Variable(integer=True)
    z = cp.Variable(boolean=True)
    target = np.array([0.6, 1.7])
    obj = cp.norm(cp.hstack([x, y]) - target, 2) + 0.1 * z
    cons = [x + y <= 2 + z, x >= 0, y >= 0, x <= 3, y <= 3]
    return cp.Problem(cp.Minimize(obj), cons), (x, y, z), (1.0, 2.0, 1.0), 0.6


def test_clarabel_socp():
    prob, x, x_star, v_star = _socp_problem()
    prob.solve(solver=cp.CLARABEL)
    assert prob.status == cp.OPTIMAL
    assert prob.value == pytest.approx(v_star, abs=TOL)
    np.testing.assert_allclose(x.value, x_star, atol=1e-4)


def _solve_misocp_pyscipopt():
    """Same MISOCP written directly in PySCIPOpt (fallback if cvxpy lacks SCIP)."""
    pyscipopt = pytest.importorskip(
        "pyscipopt", reason="SCIP not available via cvxpy and PySCIPOpt not importable"
    )
    m = pyscipopt.Model()
    m.hideOutput()
    x = m.addVar("x", vtype="I", lb=0, ub=3)
    y = m.addVar("y", vtype="I", lb=0, ub=3)
    z = m.addVar("z", vtype="B")
    t = m.addVar("t", lb=0)
    m.addCons(x + y <= 2 + z)
    m.addCons((x - 0.6) * (x - 0.6) + (y - 1.7) * (y - 1.7) <= t * t)
    m.setObjective(t + 0.1 * z, "minimize")
    m.optimize()
    assert m.getStatus() == "optimal"
    return m.getObjVal(), (m.getVal(x), m.getVal(y), m.getVal(z))


def test_scip_misocp():
    if SCIP_VIA_CVXPY:
        prob, (x, y, z), sol_star, v_star = _misocp_problem()
        prob.solve(solver=cp.SCIP)
        assert prob.status == cp.OPTIMAL
        value = prob.value
        sol = (x.value, y.value, z.value)
    else:
        _, _, sol_star, v_star = _misocp_problem()
        value, sol = _solve_misocp_pyscipopt()
    assert value == pytest.approx(v_star, abs=1e-4)
    np.testing.assert_allclose(np.asarray(sol, dtype=float), sol_star, atol=1e-4)


@pytest.mark.skipif(not MOSEK_AVAILABLE, reason="MOSEK not installed or no licence found")
def test_mosek_misocp():
    prob, (x, y, z), sol_star, v_star = _misocp_problem()
    prob.solve(solver=cp.MOSEK)
    assert prob.status == cp.OPTIMAL
    assert prob.value == pytest.approx(v_star, abs=1e-4)
    np.testing.assert_allclose(
        np.array([x.value, y.value, z.value], dtype=float), sol_star, atol=1e-4
    )
