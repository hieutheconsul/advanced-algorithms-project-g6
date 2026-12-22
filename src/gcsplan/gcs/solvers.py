"""Solver adapter for the GCS programs (W4-B2).

One place that decides *which* solver runs, *with which settings*, and turns
whatever the solver returns into a small, uniform :class:`SolveInfo`.

MICP (mixed-integer SOCP)
    ``solver="auto"`` picks MOSEK when cvxpy lists it **and** a licence file
    is found, otherwise SCIP. SCIP is called **through cvxpy**: this cvxpy
    build (1.10) lists ``SCIP`` in ``cp.installed_solvers()`` and its SCIP
    interface accepts SOC constraints together with boolean variables
    (checked on our GCS MICP and in ``tests/test_solvers.py``), so the
    PySCIPOpt-direct fallback of the plan is not needed. :func:`scip_route`
    reports which route is in use (``"cvxpy"``, ``"pyscipopt"`` = only the raw
    package is importable, or ``None``); only ``"cvxpy"`` is wired.

    Settings (Plan W4 pitfalls, Task Breakdown §1 rule 5): one thread, a wall
    time limit and a relative MIP gap of 1e-6.

    * MOSEK: ``MSK_IPAR_NUM_THREADS=1``, ``MSK_DPAR_OPTIMIZER_MAX_TIME``,
      ``MSK_DPAR_MIO_TOL_REL_GAP``.
    * SCIP: ``limits/time``, ``limits/gap``, ``lp/threads=1`` and
      ``parallel/maxnthreads=1`` (SCIP's B&B itself is sequential).

    A time-out is never an exception: the status becomes ``"time_limit"``,
    with the incumbent value (if SCIP/MOSEK found one) and the best dual bound
    when the solver exposes it (SCIP does, through cvxpy's ``extra_stats``).
    When SCIP times out *without* an incumbent cvxpy raises ``SolverError``;
    we map that to ``"time_limit"`` with ``value = inf`` and ``bound = nan``.

Convex relaxation / restriction (SOCP)
    Clarabel, single thread (``max_threads=1``). :func:`clarabel_opts` sets the
    tolerances explicitly (defaults = Clarabel's own 1e-8) so they are logged.
    ``optimal_inaccurate`` (Clarabel hit only its *reduced* tolerances) is kept
    as a feasible result but flagged with ``SolveInfo.inaccurate = True``.

    Relaxation accuracy (G4 amendment decision 10, 2026-12-22): with
    Clarabel's defaults the relaxation stalled just above ``tol_feas`` (dual
    residual ~1.4e-8 vs 1e-8, final step length 0) and ended
    ``optimal_inaccurate`` on most CDT maps from ~150 regions, with
    ``solver_error`` on some ~5k-region maps. Raising the static KKT
    regularisation from 1e-8 to :data:`CLARABEL_STATIC_REG` = 1e-7 removes
    these on the E2 CDT sizes at unchanged tolerances (iterative refinement
    compensates the larger shift) and keeps ``LB <= L*`` within ~1e-9
    relative; coordinate normalisation, ``max_iter``, equilibration and
    dynamic-regularisation changes did not help (see
    ``scripts/check_clarabel.py`` and ``results/e2/clarabel_check.json``).

Statuses returned in ``SolveInfo.status``: cvxpy's (``optimal``,
``optimal_inaccurate``, ``infeasible`` ...) plus ``time_limit`` and
``solver_error``.
"""

from __future__ import annotations

import math
import os
import time
import warnings
from dataclasses import dataclass, field
from functools import lru_cache
from importlib import metadata
from pathlib import Path
from typing import Any

import cvxpy as cp

MIP_GAP = 1e-6
DEFAULT_TIME_LIMIT_S = 600.0
# Clarabel's own defaults, written out so every result row can log them
CLARABEL_TOL = 1e-8
# Clarabel's default static regularisation is 1e-8; 1e-7 removes the relaxation's
# optimal_inaccurate / solver_error statuses (module docstring, scripts/check_clarabel.py)
CLARABEL_STATIC_REG = 1e-7


# --------------------------------------------------------------------------- #
# availability / versions
# --------------------------------------------------------------------------- #
def _mosek_licence_found() -> bool:
    if os.environ.get("MOSEKLM_LICENSE_FILE"):
        return True
    return (Path.home() / "mosek" / "mosek.lic").is_file()


@lru_cache(maxsize=None)
def installed() -> tuple[str, ...]:
    return tuple(cp.installed_solvers())


def mosek_available() -> bool:
    """MOSEK listed by cvxpy and a licence file present."""
    return "MOSEK" in installed() and _mosek_licence_found()


def scip_route() -> str | None:
    """How SCIP can be reached: ``"cvxpy"`` (used), ``"pyscipopt"`` (package only) or ``None``."""
    if "SCIP" in installed():
        return "cvxpy"
    try:
        import pyscipopt  # noqa: F401
    except ImportError:
        return None
    return "pyscipopt"


def pick_micp_solver(solver: str = "auto") -> str:
    """Resolve ``"auto"`` to ``"MOSEK"`` (licensed) or ``"SCIP"``; validate explicit names."""
    s = solver.upper()
    if s == "AUTO":
        if mosek_available():
            return "MOSEK"
        if scip_route() == "cvxpy":
            return "SCIP"
        raise RuntimeError("no MISOCP solver: MOSEK unlicensed and SCIP not available through cvxpy")
    if s not in ("MOSEK", "SCIP"):
        raise ValueError(f"unsupported MICP solver {solver!r}; use 'auto', 'MOSEK' or 'SCIP'")
    if s not in installed():
        raise RuntimeError(f"{s} is not installed for cvxpy")
    return s


@lru_cache(maxsize=None)
def solver_version(name: str) -> str | None:
    """Version string of a solver package (``None`` if unknown)."""
    name = name.upper()
    try:
        if name == "SCIP":
            import pyscipopt

            try:
                core = pyscipopt.Model().version()  # SCIP library version
            except Exception:  # pragma: no cover - very old PySCIPOpt
                core = None
            return f"SCIP {core} / PySCIPOpt {pyscipopt.__version__}" if core else f"PySCIPOpt {pyscipopt.__version__}"
        dist = {"MOSEK": "mosek", "CLARABEL": "clarabel"}.get(name, name.lower())
        return metadata.version(dist)
    except Exception:
        return None


# --------------------------------------------------------------------------- #
# options
# --------------------------------------------------------------------------- #
def micp_solver_opts(solver: str, time_limit_s: float = DEFAULT_TIME_LIMIT_S, mip_gap: float = MIP_GAP,
                     threads: int = 1) -> dict[str, Any]:
    """cvxpy ``solve(**opts)`` keyword arguments for a MICP solve."""
    s = solver.upper()
    if s == "MOSEK":
        return {"mosek_params": {
            "MSK_IPAR_NUM_THREADS": int(threads),
            "MSK_DPAR_OPTIMIZER_MAX_TIME": float(time_limit_s),
            "MSK_DPAR_MIO_TOL_REL_GAP": float(mip_gap),
        }}
    if s == "SCIP":
        return {"scip_params": {
            "limits/time": float(time_limit_s),
            "limits/gap": float(mip_gap),
            "lp/threads": int(threads),
            "parallel/maxnthreads": int(threads),
        }}
    raise ValueError(f"no MICP options for solver {solver!r}")


def clarabel_opts(tol: float = CLARABEL_TOL, *, time_limit_s: float | None = None, max_iter: int | None = None,
                  threads: int = 1, static_reg: float | None = CLARABEL_STATIC_REG) -> dict[str, Any]:
    """Clarabel settings for the relaxation (single thread, explicit tolerances).

    ``static_reg`` sets ``static_regularization_constant`` (``None`` keeps
    Clarabel's default 1e-8, the pre-amendment behaviour)."""
    opts: dict[str, Any] = {"tol_gap_abs": tol, "tol_gap_rel": tol, "tol_feas": tol, "max_threads": int(threads)}
    if static_reg is not None:
        opts["static_regularization_constant"] = float(static_reg)
    if time_limit_s is not None:
        opts["time_limit"] = float(time_limit_s)
    if max_iter is not None:
        opts["max_iter"] = int(max_iter)
    return opts


# --------------------------------------------------------------------------- #
# solve
# --------------------------------------------------------------------------- #
@dataclass
class SolveInfo:
    """Uniform outcome of one cvxpy solve.

    ``value`` is the objective of the returned point (the incumbent for a
    MICP), ``inf`` when there is none. ``bound`` is the solver's best dual
    bound for a MICP (``nan`` when unknown; equals ``value`` up to the gap when
    optimal). ``has_solution`` says whether the cvxpy variables hold values.
    """

    status: str
    value: float
    bound: float
    solver: str
    solver_version: str | None
    raw_status: str | None
    has_solution: bool
    inaccurate: bool
    compile_time_s: float = 0.0
    solve_time_s: float = 0.0
    wall_time_s: float = 0.0
    time_limit_s: float | None = None
    mip_gap: float | None = None
    reason: str | None = None
    options: dict = field(default_factory=dict)

    @property
    def rel_gap(self) -> float:
        """(value - bound) / |value| (``nan`` if the bound is unknown)."""
        if not (math.isfinite(self.value) and math.isfinite(self.bound)):
            return math.nan
        return (self.value - self.bound) / max(abs(self.value), 1e-12)


def _scip_extra(prob: cp.Problem) -> tuple[str | None, float]:
    st = prob.solver_stats
    extra = getattr(st, "extra_stats", None) if st is not None else None
    if not isinstance(extra, dict):
        return None, math.nan
    raw = extra.get("scip_status")
    bound = math.nan
    model = extra.get("model")
    if model is not None:
        try:
            bound = float(model.getDualbound())
        except Exception:
            pass
    return raw, bound


def solve_problem(prob: cp.Problem, solver: str, opts: dict[str, Any] | None = None, *,
                  time_limit_s: float | None = None, mip_gap: float | None = None,
                  verbose: bool = False) -> SolveInfo:
    """Solve ``prob`` with ``solver`` and never raise on solver failure / time-out."""
    opts = dict(opts or {})
    name = solver.upper()
    ver = solver_version(name)
    t0 = time.perf_counter()
    logged = {k: (dict(v) if isinstance(v, dict) else v) for k, v in opts.items()}
    try:
        with warnings.catch_warnings():
            # SCIP stopping at limits/gap maps to optimal_inaccurate in cvxpy; we re-map it below
            warnings.filterwarnings("ignore", message="Solution may be inaccurate")
            prob.solve(solver=name, verbose=verbose, **opts)
    except cp.error.SolverError as exc:
        wall = time.perf_counter() - t0
        timed_out = time_limit_s is not None and wall >= 0.95 * time_limit_s
        return SolveInfo("time_limit" if timed_out else "solver_error", math.inf, math.nan, name, ver,
                         "timelimit" if timed_out else None, False, False,
                         wall_time_s=wall, time_limit_s=time_limit_s, mip_gap=mip_gap,
                         reason=("time limit reached without an incumbent" if timed_out else str(exc)),
                         options=logged)
    wall = time.perf_counter() - t0
    status = prob.status
    compile_t = float(getattr(prob, "compilation_time", 0.0) or 0.0)
    st = prob.solver_stats
    solve_t = float(st.solve_time) if st is not None and st.solve_time is not None else 0.0
    raw, bound = (None, math.nan)
    if name == "SCIP":
        raw, bound = _scip_extra(prob)
    value = math.inf
    has_sol = False
    if status in ("optimal", "optimal_inaccurate", "user_limit"):
        v = prob.value
        if v is None or not math.isfinite(float(v)):
            try:  # SCIP time-out: cvxpy stores nan, the variables hold the incumbent
                v = prob.objective.value
            except Exception:
                v = None
        if v is not None and math.isfinite(float(v)):
            value, has_sol = float(v), True
    out_status = status
    reason = None
    if raw == "timelimit" or (name == "MOSEK" and status in ("user_limit",)):
        out_status = "time_limit"
        reason = "time limit reached; value is the incumbent"
    elif raw == "gaplimit":
        out_status = "optimal"  # stopped at the requested MIP gap = optimal for our purposes
    inaccurate = out_status == "optimal_inaccurate"
    if out_status == "optimal" and not math.isfinite(bound):
        bound = value if prob.is_mixed_integer() else math.nan
    return SolveInfo(out_status, value, bound, name, ver, raw or status, has_sol, inaccurate,
                     compile_t, solve_t, wall, time_limit_s, mip_gap, reason, logged)
