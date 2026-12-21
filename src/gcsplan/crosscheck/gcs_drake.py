"""Drake ``GraphOfConvexSets`` cross-check of our GCS relaxation, rounding and MICP (W4-B6).

Drake (``pip install drake``, ``requirements-extra.txt``) is **called** here
through its public API only; none of its code (nor gcs-science-robotics) is
copied. Run::

    python -m gcsplan.crosscheck.gcs_drake --out crosscheck/gcs_table.csv

which also writes ``crosscheck/gcs_summary.md`` (``--summary``).

Drake model (one per map and decomposition, :func:`drake_gcs`)
    * one vertex ``HPolyhedron(A_r, b_r)`` per region of our decomposition,
      ``Point(start)`` and ``Point(goal)`` for ``s`` and ``t``;
    * exactly our directed edges (:class:`~gcsplan.gcs.graph.GCSGraph`, same
      order): both directions of every adjacency, ``s -> r`` for every region
      containing the start, ``r -> t`` for every region containing the goal;
    * edge cost ``L2NormCost`` on ``x_v - x_u`` (Drake takes its perspective
      ``||z'_e - z_e||_2``, the same as our cost);
    * our ``edge_intersection`` constraint is replicated with
      ``edge.AddConstraint(A_u x_v <= b_u)`` on every region -> region edge
      (``x_v`` in ``X_u``; with ``x_v`` in ``X_v`` from the vertex set, the
      entry point lies in ``X_u ∩ X_v``). Drake turns an edge constraint into
      its perspective ``A_u z'_e <= b_u y_e``, which is exactly our row.

Options: ``parallelism = 1``; Clarabel (bundled with Drake) with
``CommonSolverOption.kMaxThreads = 1`` and its default 1e-8 tolerances (= our
:func:`~gcsplan.gcs.solvers.clarabel_opts`). Per row Drake is run

* ``convex_relaxation=True, preprocessing=False, max_rounded_paths=0``: ``LB_drake``;
* the same with ``preprocessing=True``: ``LB_drake_pre`` (Drake drops edges
  that lie on no s-t path; the relaxation value does not have to change);
* ``convex_relaxation=True, preprocessing=False, max_rounded_paths=10``
  (``rounding_seed=0``, 100 trials): ``UB_drake`` (best restriction);
* ``convex_relaxation=False``: the MICP. Drake picks MOSEK or Gurobi for a
  mixed-integer SOCP; without a licence it raises, and the row records
  ``drake_mip_status = "no_mip_solver"``. The exact value then comes from our
  own :func:`~gcsplan.gcs.micp.solve_micp` (SCIP), and Drake is compared on
  ``LB <= MICP <= UB``.

Model difference found (and how the table shows it)
    Drake's relaxation also contains the **two-cycle elimination
    constraints** of Marcucci et al.: for every region ``v`` and every
    neighbour ``u`` with both edges ``uv`` and ``vu``, the perspective of
    ``x_v in X_v`` holds for ``(sum_in(v) z'_e - z'_uv - z_vu,
    sum_in(v) y_e - y_uv - y_vu)``. Our default relaxation does not have them
    (its optional ``two_cycle_cut`` is the weaker ``y_uv + y_vu <= 1``), so
    ``LB_drake >= LB_ours`` and the default models are **not** equivalent.
    :func:`ours_with_drake_cycles` adds exactly these rows to our own
    :func:`~gcsplan.gcs.relaxation.build_gcs_program` (here, in the
    cross-check module; the core model is unchanged) and gives
    ``LB_ours_2cyc``; the acceptance ``|LB_ours_2cyc - LB_drake| / LB_drake <
    1e-4`` is checked on that equivalent pair (``pass_equiv``).
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from importlib import metadata
from pathlib import Path
from typing import Any

import cvxpy as cp
import numpy as np
import scipy.sparse as sp

from ..decomp import decompose
from ..gcs import build_gcs_graph, build_gcs_program, solve_gcs, solve_micp, solve_relaxation
from ..gcs.graph import GCSGraph
from ..gcs.solvers import clarabel_opts

__all__ = [
    "ACCEPT_TOL",
    "CSV_COLUMNS",
    "drake_gcs",
    "drake_solve",
    "ours_with_drake_cycles",
    "compare",
    "tuning_maps",
    "run",
    "write_summary",
]

ACCEPT_TOL = 1e-4
KINDS = ("cdt", "hm")
MAX_ROUNDED_PATHS = 10
MAX_ROUNDING_TRIALS = 100
ROUNDING_SEED = 0
MICP_TIME_LIMIT_S = 120.0
BOUNDS_TOL = 1e-5  # relative slack for LB <= MICP <= UB (solver feasibility tolerances, MIP gap 1e-6)

CSV_COLUMNS = [
    "map", "family", "n", "seed", "kind", "n_regions", "n_edges",
    "status_ours", "LB_ours", "LB_ours_2cyc", "status_drake", "LB_drake", "LB_drake_pre",
    "reldiff_default", "reldiff_equiv", "reldiff_pre", "pass_equiv",
    "UB_ours", "UB_drake", "gap_ours", "gap_drake",
    "MICP_ours", "MICP_bound", "micp_status", "drake_mip_status", "bounds_ok",
    "t_ours_s", "t_drake_s", "t_drake_pre_s",
]


# --------------------------------------------------------------------------- #
# Drake side
# --------------------------------------------------------------------------- #
def _quiet_drake() -> None:
    """Drop Drake's per-solve INFO lines (its records also break pytest's log formatter)."""
    import logging

    import pydrake.geometry.optimization  # noqa: F401  (configures the "drake" logger first)

    logging.getLogger("drake").setLevel(logging.WARNING)


def drake_gcs(g: GCSGraph):
    """``(gcs, source, target)``: Drake ``GraphOfConvexSets`` with our vertices, edges,
    L2 edge costs and the ``edge_intersection`` constraint (module docstring)."""
    from pydrake.geometry.optimization import GraphOfConvexSets, HPolyhedron, Point
    from pydrake.solvers import Binding, Constraint, Cost, L2NormCost, LinearConstraint

    _quiet_drake()
    gcs = GraphOfConvexSets()
    verts = [gcs.AddVertex(HPolyhedron(r.A, r.b), f"r{i}") for i, r in enumerate(g.decomposition.regions)]
    verts.append(gcs.AddVertex(Point(g.start), "s"))
    verts.append(gcs.AddVertex(Point(g.goal), "t"))
    cost = L2NormCost(np.hstack([-np.eye(2), np.eye(2)]), np.zeros(2))  # ||x_v - x_u||_2
    for e, (u, v) in enumerate(zip(g.tail.tolist(), g.head.tolist())):
        edge = gcs.AddEdge(verts[u], verts[v], f"e{e}")
        edge.AddCost(Binding[Cost](cost, np.concatenate([edge.xu(), edge.xv()])))
        if e < g.n_region_edges:  # edge_intersection: x_v in X_u
            reg = g.region(u)
            lin = LinearConstraint(reg.A, np.full(len(reg.b), -np.inf), reg.b)
            edge.AddConstraint(Binding[Constraint](lin, edge.xv()))
    return gcs, verts[g.s], verts[g.t]


def _options(*, relax: bool, preprocessing: bool = False, rounded_paths: int = 0):
    from pydrake.common import Parallelism
    from pydrake.geometry.optimization import GraphOfConvexSetsOptions
    from pydrake.solvers import ClarabelSolver, CommonSolverOption, SolverOptions

    o = GraphOfConvexSetsOptions()
    o.convex_relaxation = relax
    o.preprocessing = preprocessing
    o.max_rounded_paths = rounded_paths
    o.max_rounding_trials = MAX_ROUNDING_TRIALS
    o.rounding_seed = ROUNDING_SEED
    o.parallelism = Parallelism(1)
    so = SolverOptions()
    so.SetOption(CommonSolverOption.kMaxThreads, 1)
    o.solver_options = so
    if relax:  # MIP: let Drake choose (MOSEK/Gurobi); relaxation/restriction: Clarabel
        o.solver = ClarabelSolver()
        o.restriction_solver = ClarabelSolver()
        o.restriction_solver_options = so
    return o


def drake_solve(gcs, source, target, *, relax: bool = True, preprocessing: bool = False,
                rounded_paths: int = 0) -> dict[str, Any]:
    """One ``SolveShortestPath`` call; returns ``{"status", "value", "time_s"}``.

    ``status`` is the Drake ``SolutionResult`` name (``kSolutionFound`` ...) or
    ``"no_mip_solver"`` when Drake has no licensed mixed-integer SOCP solver.
    """
    t0 = time.perf_counter()
    try:
        res = gcs.SolveShortestPath(source, target, _options(relax=relax, preprocessing=preprocessing,
                                                             rounded_paths=rounded_paths))
    except RuntimeError as exc:
        msg = str(exc)
        status = "no_mip_solver" if "no solver available" in msg.lower() else f"error: {msg[:80]}"
        return {"status": status, "value": math.inf, "time_s": time.perf_counter() - t0}
    ok = res.is_success()
    return {"status": res.get_solution_result().name, "value": float(res.get_optimal_cost()) if ok else math.inf,
            "time_s": time.perf_counter() - t0}


# --------------------------------------------------------------------------- #
# Our side, made equivalent to Drake
# --------------------------------------------------------------------------- #
def _two_cycle_rows(g: GCSGraph, prog) -> list:
    """Drake's two-cycle rows on our program variables (see module docstring).

    For region-region edge ``e = (u, v)`` with reverse ``r = (v, u)``:
    ``A_v (sum_in(v) z' - z'_e - z_r) <= b_v (sum_in(v) y - y_e - y_r)``.
    """
    E = g.n_edges
    R: list[int] = []  # rows/cols/values of the z' and y blocks
    C: list[int] = []
    Vx: list[float] = []
    Vy: list[float] = []
    Vb: list[float] = []
    Zr: list[int] = []  # rows/cols/values of the z block (the -z_r term)
    Zc: list[int] = []
    Zx: list[float] = []
    Zy: list[float] = []
    r0 = 0
    for e in range(g.n_region_edges):
        u, v = int(g.tail[e]), int(g.head[e])
        r = g.edge_id(v, u)
        reg = g.region(v)
        cols = [int(i) for i in g.in_edges(v) if int(i) != e]  # sum_in(v) minus edge e itself
        for row in range(reg.n_facets):
            ax, ay, b = reg.A[row, 0], reg.A[row, 1], reg.b[row]
            for col in cols:
                R.append(r0 + row); C.append(col); Vx.append(ax); Vy.append(ay); Vb.append(b)
            R.append(r0 + row); C.append(r); Vx.append(0.0); Vy.append(0.0); Vb.append(-b)  # - y_r
            Zr.append(r0 + row); Zc.append(r); Zx.append(-ax); Zy.append(-ay)  # - z_r
        r0 += reg.n_facets
    if r0 == 0:
        return []
    shape = (r0, E)
    Px = sp.csr_matrix((Vx, (R, C)), shape=shape)
    Py = sp.csr_matrix((Vy, (R, C)), shape=shape)
    Pb = sp.csr_matrix((Vb, (R, C)), shape=shape)
    Qx = sp.csr_matrix((Zx, (Zr, Zc)), shape=shape)
    Qy = sp.csr_matrix((Zy, (Zr, Zc)), shape=shape)
    return [Px @ prog.zpx + Py @ prog.zpy + Qx @ prog.zx + Qy @ prog.zy <= Pb @ prog.y]


def ours_with_drake_cycles(g: GCSGraph) -> dict[str, Any]:
    """Our relaxation (:func:`build_gcs_program`, defaults) plus Drake's two-cycle rows,
    solved with Clarabel (:func:`clarabel_opts`). Returns ``{"status", "value", "time_s"}``."""
    t0 = time.perf_counter()
    prog = build_gcs_program(g, relax=True)
    prob = cp.Problem(prog.problem.objective, prog.problem.constraints + _two_cycle_rows(g, prog))
    prob.solve(solver="CLARABEL", **clarabel_opts())
    ok = prob.status in ("optimal", "optimal_inaccurate")
    return {"status": prob.status, "value": float(prob.value) if ok else math.inf,
            "time_s": time.perf_counter() - t0}


# --------------------------------------------------------------------------- #
# comparison
# --------------------------------------------------------------------------- #
def _rel(a: float, b: float) -> float:
    if not (math.isfinite(a) and math.isfinite(b)):
        return 0.0 if a == b else math.inf
    return abs(a - b) / max(abs(b), 1e-12)


def _gap(ub: float, lb: float) -> float:
    if not (math.isfinite(ub) and math.isfinite(lb)) or lb <= 0:
        return math.inf
    return (ub - lb) / lb


def compare(instance: Any, kind: str, name: str = "", *, micp: bool = True,
            micp_time_limit_s: float = MICP_TIME_LIMIT_S) -> dict[str, Any]:
    """One row of the table for ``instance`` decomposed with ``kind``."""
    dec = decompose(instance, kind=kind)
    g = build_gcs_graph(dec, instance.start, instance.goal)
    t0 = time.perf_counter()
    rel = solve_relaxation(g)
    t_ours = time.perf_counter() - t0
    eq = ours_with_drake_cycles(g)
    ours = solve_gcs(instance, kind=kind, seed=ROUNDING_SEED)  # same graph; UB from our rounding

    gcs, s, t = drake_gcs(g)
    d = drake_solve(gcs, s, t)
    dp = drake_solve(gcs, s, t, preprocessing=True)
    dr = drake_solve(gcs, s, t, rounded_paths=MAX_ROUNDED_PATHS)
    dm = drake_solve(gcs, s, t, relax=False)

    m_val, m_bound, m_status = math.nan, math.nan, "skipped"
    if micp:
        m = solve_micp(g, time_limit_s=micp_time_limit_s)
        m_val, m_bound, m_status = m.value, m.bound, m.status
    lb_ours, lb_d = rel.LB, d["value"]
    ub_ours, ub_d = float(ours["UB"]), dr["value"]
    tol = BOUNDS_TOL
    lbs = [x for x in (lb_ours, eq["value"], lb_d) if math.isfinite(x)]
    ubs = [x for x in (ub_ours, ub_d) if math.isfinite(x)]
    if m_status == "optimal" and math.isfinite(m_val):
        # the incumbent may sit above OPT and the dual bound below it by up to the MIP gap
        lo = m_bound if math.isfinite(m_bound) else m_val
        bounds_ok = all(x <= m_val * (1 + tol) for x in lbs) and all(x >= lo * (1 - tol) for x in ubs)
    else:
        bounds_ok = bool(lbs and ubs and max(lbs) <= min(ubs) * (1 + tol))
    re_eq = _rel(eq["value"], lb_d)
    return {
        "map": name, "family": getattr(instance, "family", None) or name.rsplit("_n", 1)[0],
        "n": None, "seed": None, "kind": kind,
        "n_regions": g.n_regions, "n_edges": g.n_edges,
        "status_ours": rel.status, "LB_ours": lb_ours, "LB_ours_2cyc": eq["value"],
        "status_drake": d["status"], "LB_drake": lb_d, "LB_drake_pre": dp["value"],
        "reldiff_default": _rel(lb_ours, lb_d), "reldiff_equiv": re_eq, "reldiff_pre": _rel(dp["value"], lb_d),
        "pass_equiv": bool(re_eq < ACCEPT_TOL),
        "UB_ours": ub_ours, "UB_drake": ub_d, "gap_ours": _gap(ub_ours, lb_ours), "gap_drake": _gap(ub_d, lb_d),
        "MICP_ours": m_val, "MICP_bound": m_bound, "micp_status": m_status, "drake_mip_status": dm["status"], "bounds_ok": bounds_ok,
        "t_ours_s": t_ours, "t_drake_s": d["time_s"], "t_drake_pre_s": dp["time_s"],
    }


def tuning_maps(n_seeds: int = 10) -> list[tuple[str, str, int, int, Any]]:
    """The 20 tuning maps ``(name, family, size, seed, instance)``: random_convex and
    random_nonconvex, seeds ``0..n_seeds-1``, size cycling 20, 30, 40 with the seed
    (tuning seeds only, Plan §2.4; same naming as the W4-A3 pyvisgraph table)."""
    from ..instances import generate

    out = []
    for family in ("random_convex", "random_nonconvex"):
        for seed in range(n_seeds):
            size = (20, 30, 40)[seed % 3]
            out.append((f"{family}_n{size}_s{seed}", family, size, seed, generate(family, size, seed)))
    return out


def _fmt(v: Any) -> Any:
    if isinstance(v, float):
        return repr(v) if math.isfinite(v) else str(v)
    return v


def run(out: str | Path, summary: str | Path | None = None, n_seeds: int = 10, kinds=KINDS,
        micp: bool = True, verbose: bool = True) -> list[dict]:
    """Compare on :func:`tuning_maps` x ``kinds``; write the CSV (and the summary)."""
    rows = []
    for name, family, size, seed, inst in tuning_maps(n_seeds):
        for kind in kinds:
            r = compare(inst, kind, name, micp=micp)
            r.update(family=family, n=size, seed=seed)
            rows.append(r)
            if verbose:
                print(f"{name:28s} {kind:3s} LB {r['LB_ours']:.6f} 2cyc {r['LB_ours_2cyc']:.6f} "
                      f"drake {r['LB_drake']:.6f} eq {r['reldiff_equiv']:.1e} def {r['reldiff_default']:.1e} "
                      f"UB {r['UB_ours']:.4f}/{r['UB_drake']:.4f} MICP {r['MICP_ours']:.4f}", flush=True)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: _fmt(v) for k, v in r.items()})
    if summary is not None:
        write_summary(rows, summary, csv_path=out)
    if verbose:
        print(f"{len(rows)} rows -> {out}")
    return rows


def _versions() -> dict[str, str | None]:
    out = {}
    for dist in ("drake", "cvxpy", "clarabel", "pyscipopt"):
        try:
            out[dist] = metadata.version(dist)
        except metadata.PackageNotFoundError:
            out[dist] = None
    return out


def write_summary(rows: list[dict], path: str | Path, csv_path: str | Path = "crosscheck/gcs_table.csv") -> Path:
    """Markdown summary of the comparison (all numbers computed from ``rows``)."""
    import platform

    from ..envinfo import collect

    env = collect()
    ver = _versions()
    n = len(rows)

    def mx(key: str) -> float:
        vals = [r[key] for r in rows if math.isfinite(r[key])]
        return max(vals) if vals else math.nan

    def med(key: str) -> float:
        vals = [r[key] for r in rows if math.isfinite(r[key])]
        return float(np.median(vals)) if vals else math.nan

    n_pass = sum(r["pass_equiv"] for r in rows)
    n_def = sum(r["reldiff_default"] < ACCEPT_TOL for r in rows)
    n_higher = sum(r["LB_drake"] >= r["LB_ours"] * (1 - 1e-7) for r in rows)
    n_bounds = sum(r["bounds_ok"] for r in rows)
    n_status = sum(r["status_ours"] == "optimal" and r["status_drake"] == "kSolutionFound" for r in rows)
    mip_st = sorted({r["drake_mip_status"] for r in rows})
    micp_st = sorted({r["micp_status"] for r in rows})
    n_ub_eq = sum(_rel(r["UB_ours"], r["UB_drake"]) < ACCEPT_TOL for r in rows)
    n_ub_ours_better = sum(r["UB_ours"] < r["UB_drake"] * (1 - ACCEPT_TOL) for r in rows)
    n_ub_drake_better = sum(r["UB_drake"] < r["UB_ours"] * (1 - ACCEPT_TOL) for r in rows)
    n_ours_opt = sum(r["micp_status"] == "optimal" and _rel(r["UB_ours"], r["MICP_ours"]) < BOUNDS_TOL for r in rows)
    n_drake_opt = sum(r["micp_status"] == "optimal" and _rel(r["UB_drake"], r["MICP_ours"]) < BOUNDS_TOL for r in rows)
    git = (env.get("git") or {}).get("commit") or (env.get("git") or {}).get("hash")

    lines = [
        "<!-- AUTO-GENERATED by python -m gcsplan.crosscheck.gcs_drake @ " + str(git) + ": do not edit -->",
        "# Drake GCS cross-check (W4-B6)",
        "",
        f"Source table: `{csv_path}` ({n} rows = 20 tuning maps x {{CDT, HM}}; random_convex and "
        "random_nonconvex, seeds 0-9, n = 20/30/40 cycling with the seed).",
        "",
        "## Environment",
        f"- Machine: {platform.platform()} / {platform.machine()}, CPU {env['cpu'].get('brand')}, "
        f"Python {platform.python_version()}",
        f"- drake {ver['drake']} (pip wheel), cvxpy {ver['cvxpy']}, clarabel {ver['clarabel']}, "
        f"pyscipopt {ver['pyscipopt']}",
        "- Drake options: `parallelism=1`, `CommonSolverOption.kMaxThreads=1`, Clarabel (bundled) for the "
        "relaxation and the restrictions, default tolerances (1e-8, as ours); rounding "
        f"`max_rounded_paths={MAX_ROUNDED_PATHS}`, `max_rounding_trials={MAX_ROUNDING_TRIALS}`, "
        f"`rounding_seed={ROUNDING_SEED}`.",
        "",
        "## How the Drake model is built",
        "- `HPolyhedron(A, b)` per region, `Point` for s and t, exactly our directed edges.",
        "- Edge cost `L2NormCost` on `x_v - x_u` (Drake applies the perspective `||z'_e - z_e||`).",
        "- Our `edge_intersection` constraint: `edge.AddConstraint(A_u x_v <= b_u)` on every region -> region "
        "edge; Drake's perspective of it is `A_u z'_e <= b_u y_e`, the same row as ours.",
        "",
        "## Results",
        f"- Status: ours `optimal` and Drake `kSolutionFound` on {n_status}/{n} rows.",
        f"- **Default models** (our relaxation as used in E1 vs Drake): |dLB|/LB < 1e-4 on {n_def}/{n} rows; "
        f"max {mx('reldiff_default'):.3e}, median {med('reldiff_default'):.3e}; "
        f"LB_drake >= LB_ours on {n_higher}/{n} rows.",
        f"- **Equivalent models** (ours + Drake's two-cycle rows vs Drake): |dLB|/LB < 1e-4 on {n_pass}/{n} "
        f"rows; max {mx('reldiff_equiv'):.3e}. **Acceptance: {'PASS' if n_pass == n else 'FAIL'}.**",
        f"- Preprocessing on vs off (Drake): max |dLB|/LB = {mx('reldiff_pre'):.3e}; "
        f"median time {med('t_drake_s'):.4f} s (off) vs {med('t_drake_pre_s'):.4f} s (on); "
        f"our relaxation (cvxpy + Clarabel, incl. compile) median {med('t_ours_s'):.4f} s.",
        f"- MICP: Drake `convex_relaxation=False` status {mip_st} (Drake 1.60 needs MOSEK or Gurobi for a "
        "mixed-integer SOCP; neither is licensed here). Our MICP (SCIP through cvxpy) status "
        f"{micp_st}.",
        f"- LB <= MICP <= UB for all four bounds (LB_ours, LB_ours_2cyc, LB_drake; UB_ours, UB_drake) on "
        f"{n_bounds}/{n} rows (relative slack {BOUNDS_TOL:g}; the SCIP incumbent may exceed OPT by its "
        "MIP gap, so UBs are checked against SCIP's dual bound).",
        f"- Rounding: UB_ours = UB_drake (rel. 1e-4) on {n_ub_eq}/{n} rows; ours lower on "
        f"{n_ub_ours_better}, Drake lower on {n_ub_drake_better}. UB equals the MICP optimum (rel. {BOUNDS_TOL:g}): ours "
        f"{n_ours_opt}/{n}, Drake {n_drake_opt}/{n}. Median gap (UB-LB)/LB: ours {med('gap_ours'):.3e}, "
        f"Drake {med('gap_drake'):.3e}.",
        "",
        "## Explanation of the differences",
        "- Drake's `SolveShortestPath` relaxation adds the **two-cycle elimination constraints** (for every "
        "region v and neighbour u: perspective of `x_v in X_v` on `(sum_in(v) z' - z'_uv - z_vu, "
        "sum_in(v) y - y_uv - y_vu)`). Our default relaxation has only flow, degree `in(v) <= 1`, spatial "
        "conservation, perspective cones and edge intersection, so Drake's relaxation is tighter and "
        "`LB_drake >= LB_ours`. Adding exactly these rows to our program (in the cross-check module only) "
        "reproduces Drake's LB to solver precision, which shows the rest of the two models is identical.",
        "- Both relaxations are valid lower bounds: both stay below the MICP optimum.",
        "- Preprocessing only removes edges that cannot lie on an s-t path; on these maps it leaves the "
        "relaxation value unchanged (to solver tolerance) and costs extra time (one small program per edge).",
        "- Rounding differs by design: Drake samples up to 10 distinct paths by randomised DFS on the "
        "relaxed flows of *its* (tighter) relaxation; ours (`mixed`) adds the greedy and flow-decomposition "
        "paths on our relaxed flows. Both are restriction solves along a region sequence, so any UB "
        "difference comes from the candidate paths, not from the restriction model.",
        "",
        "## Decision",
        "- The core model is unchanged. Drake's two-cycle rows are a candidate tightening of our relaxation "
        "(smaller relaxation gap at a small cost); evaluate it as an ablation in E5 rather than switch now.",
        "",
    ]
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines))
    return path


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default="crosscheck/gcs_table.csv")
    ap.add_argument("--summary", default="crosscheck/gcs_summary.md")
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--no-micp", action="store_true", help="skip our SCIP MICP (bounds check uses LB <= UB only)")
    a = ap.parse_args(argv)
    run(a.out, a.summary, a.seeds, micp=not a.no_micp)


if __name__ == "__main__":
    main()
