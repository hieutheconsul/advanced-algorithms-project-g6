"""Convex restriction for a fixed region sequence, and greedy rounding (W3-B4).

For a vertex path ``s, v_1, ..., v_k, t`` the restriction picks one point
``x_i`` in ``X_{v_i} ∩ X_{v_{i+1}}`` for ``i = 1..k-1`` and minimises the
length of the polyline ``start, x_1, ..., x_{k-1}, goal``. Every segment then
lies in one convex region (``x_{i-1}, x_i in X_{v_i}``), so the polyline is
collision-free and its length is an upper bound UB.

The intersection is encoded per adjacency type:

* ``facet`` (exact partitions: CDT, HM, trapezoids): ``x_i = p + λ_i (q - p)``
  with ``0 <= λ_i <= 1`` on the shared segment ``[p, q]``. This is the same
  set as stacking both H-forms but has no near-parallel opposite rows, so the
  SOCP stays well conditioned and the waypoints lie exactly on the facet;
* otherwise (overlapping covers): both H-forms ``A_u x <= b_u``, ``A_v x <= b_v``.

Two implementations of the same SOCP (G4 amendment decision 9):

* ``method="clarabel"`` (default): the conic data are assembled directly as
  sparse arrays (:func:`restriction_conic_data`) and passed to Clarabel,
  skipping cvxpy's per-call model build and canonicalisation. Variables
  ``τ_0..τ_{k-1}`` (segment lengths), ``x_1..x_{k-1}`` and ``λ_i`` for facet
  points; cost ``Σ τ_j``; cones: zero (``x_i - λ_i (q - p) = p``),
  non-negative (``0 <= λ_i <= 1``; both H-forms of overlap points) and ``k``
  second-order cones ``(τ_j, x_{j+1} - x_j)`` with ``x_0`` = start,
  ``x_k`` = goal. The row/column layout is the one cvxpy produces for the
  reference model, so Clarabel receives identical data. (Substituting the
  equalities would be smaller but changes Clarabel's iterates: the optimum is
  often not unique, e.g. a waypoint on a facet collinear with a straight
  stretch of the path, and the two models then stop at different optimal
  waypoints with the same UB.);
* ``method="cvxpy"``: the original cvxpy model (one expression per point,
  compiled per call), kept as the reference for the regression test
  ``tests/test_gcs_restriction.py::test_direct_matches_cvxpy``. Also used for
  any solver other than Clarabel.

``greedy_path`` is the temporary W3 rounding: depth-first from ``s``, always
trying the unvisited out-neighbour with the largest ``y_e`` first, with
backtracking (so it finds a path whenever one exists). ``flow_paths`` adds a
deterministic flow decomposition (repeated widest s-t path in the residual
``y``); ``candidate_paths`` returns the greedy path followed by those, and
``best_restriction`` keeps the shortest restriction among them. W4-B3 replaces
this with seeded randomised rounding.
"""

from __future__ import annotations

import heapq
import time
from dataclasses import dataclass
from typing import Any, Sequence

import clarabel
import cvxpy as cp
import numpy as np
import scipy.sparse as sp

from .graph import GCSGraph

DEFAULT_SOLVER = "CLARABEL"
# tight tolerances: the W3 acceptance compares UB with L* at 1e-6 absolute
DEFAULT_SOLVER_OPTS = {"tol_gap_abs": 1e-10, "tol_gap_rel": 1e-10, "tol_feas": 1e-10}
METHODS = ("clarabel", "cvxpy")
DEFAULT_METHOD = "clarabel"
# Clarabel status -> cvxpy status name (same map as cvxpy's Clarabel interface)
_CLARABEL_STATUS = {
    "Solved": "optimal",
    "AlmostSolved": "optimal_inaccurate",
    "PrimalInfeasible": "infeasible",
    "AlmostPrimalInfeasible": "infeasible_inaccurate",
    "DualInfeasible": "unbounded",
    "AlmostDualInfeasible": "unbounded_inaccurate",
    "MaxIterations": "user_limit",
    "MaxTime": "user_limit",
}


@dataclass
class RestrictionResult:
    status: str
    UB: float
    waypoints: np.ndarray | None  # (k+1, 2): start, x_1..x_{k-1}, goal
    regions: list[int]  # v_1..v_k
    solve_time_s: float = 0.0
    wall_time_s: float = 0.0


def greedy_path(g: GCSGraph, y: np.ndarray) -> list[int] | None:
    """Region sequence ``[v_1..v_k]`` of an s-t path following max ``y_e`` (DFS with backtracking).

    Returns ``None`` if ``t`` is unreachable. Ties are broken by edge index, so
    the result is deterministic.
    """
    y = np.asarray(y, dtype=np.float64)
    out: list[list[int]] = [[] for _ in range(g.n_vertices)]
    for e, a in enumerate(g.tail.tolist()):
        out[a].append(e)
    for lst in out:
        lst.sort(key=lambda e: (-y[e], e))
    visited = [False] * g.n_vertices
    visited[g.s] = True
    path = [g.s]
    it = [0] * g.n_vertices
    while path:
        u = path[-1]
        if u == g.t:
            return path[1:-1]
        lst = out[u]
        advanced = False
        while it[u] < len(lst):
            e = lst[it[u]]
            it[u] += 1
            w = int(g.head[e])
            if not visited[w]:
                visited[w] = True
                path.append(w)
                advanced = True
                break
        if not advanced:
            path.pop()
    return None


def _out_lists(g: GCSGraph) -> list[list[int]]:
    out: list[list[int]] = [[] for _ in range(g.n_vertices)]
    for e, a in enumerate(g.tail.tolist()):
        out[a].append(e)
    return out


def flow_paths(g: GCSGraph, y: np.ndarray, max_paths: int = 10, tol: float = 1e-6) -> list[list[int]]:
    """Greedy flow decomposition of ``y``: repeatedly take the widest (max-bottleneck)
    simple s-t path, subtract its bottleneck, stop when it drops to ``tol``.
    Returns distinct region sequences, widest first."""
    res = np.asarray(y, dtype=np.float64).copy()
    out = _out_lists(g)
    paths: list[list[int]] = []
    for _ in range(max_paths):
        best = np.zeros(g.n_vertices)
        best[g.s] = np.inf
        prev = np.full(g.n_vertices, -1, dtype=np.int64)
        done = np.zeros(g.n_vertices, dtype=bool)
        pq = [(-np.inf, g.s)]
        while pq:
            nb, u = heapq.heappop(pq)
            if done[u]:
                continue
            done[u] = True
            if u == g.t:
                break
            b = -nb
            for e in out[u]:
                w = int(g.head[e])
                c = min(b, res[e])
                if not done[w] and c > best[w]:
                    best[w] = c
                    prev[w] = e
                    heapq.heappush(pq, (-c, w))
        if best[g.t] <= tol:
            break
        es: list[int] = []
        v = g.t
        while v != g.s:
            e = int(prev[v])
            es.append(e)
            v = int(g.tail[e])
        es.reverse()
        seq = [int(g.head[e]) for e in es[:-1]]
        if seq not in paths:
            paths.append(seq)
        res[es] -= best[g.t]
    return paths


def candidate_paths(g: GCSGraph, y: np.ndarray, max_paths: int = 10) -> list[list[int]]:
    """Greedy max-y path first, then the flow-decomposition paths (distinct)."""
    cands: list[list[int]] = []
    gp = greedy_path(g, y)
    if gp is not None:
        cands.append(gp)
    for p in flow_paths(g, y, max_paths=max_paths):
        if p not in cands:
            cands.append(p)
    return cands


def best_restriction(g: GCSGraph, y: np.ndarray, max_paths: int = 10, **kw: Any) -> tuple[RestrictionResult | None, int]:
    """Shortest restriction over :func:`candidate_paths`; returns ``(best, n_candidates)``."""
    best: RestrictionResult | None = None
    cands = candidate_paths(g, y, max_paths=max_paths)
    for seq in cands:
        r = solve_restriction(g, seq, **kw)
        if r.waypoints is not None and (best is None or r.UB < best.UB):
            best = r
    return best, len(cands)


def solve_restriction(
    g: GCSGraph,
    regions: Sequence[int],
    *,
    solver: str = DEFAULT_SOLVER,
    solver_opts: dict[str, Any] | None = None,
    method: str = DEFAULT_METHOD,
) -> RestrictionResult:
    """Shortest polyline through the region sequence ``regions`` (``v_1..v_k``).

    ``method`` picks the implementation (module docstring); a solver other
    than Clarabel always goes through cvxpy. ``solver_opts`` are Clarabel
    settings (default :data:`DEFAULT_SOLVER_OPTS`) or, for another solver,
    cvxpy ``solve`` keyword arguments.
    """
    if method not in METHODS:
        raise ValueError(f"unknown restriction method {method!r}; use one of {METHODS}")
    t0 = time.perf_counter()
    regs = [int(r) for r in regions]
    s, t = g.start, g.goal
    if not regs:
        return RestrictionResult("invalid", float("inf"), None, regs, 0.0, time.perf_counter() - t0)
    if len(regs) == 1:
        wp = np.array([s, t])
        return RestrictionResult("optimal", float(np.linalg.norm(t - s)), wp, regs, 0.0, time.perf_counter() - t0)
    # KeyError if two consecutive regions are not adjacent
    edges = [g.edge_id(u, v) for u, v in zip(regs[:-1], regs[1:])]
    if method == "clarabel" and solver.upper() == "CLARABEL":
        return _solve_clarabel(g, regs, edges, solver_opts, t0)
    return _solve_cvxpy(g, regs, edges, solver, solver_opts, t0)


def _finish(g: GCSGraph, regs: list[int], status: str, xs: np.ndarray, solve_t: float, t0: float) -> RestrictionResult:
    wp = np.vstack([g.start, xs, g.goal])
    ub = float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum())  # length of the returned polyline
    return RestrictionResult(status, ub, wp, regs, solve_t, time.perf_counter() - t0)


def _clarabel_settings(solver_opts: dict[str, Any] | None) -> clarabel.DefaultSettings:
    st = clarabel.DefaultSettings()
    st.verbose = False
    for k, v in (DEFAULT_SOLVER_OPTS if solver_opts is None else solver_opts).items():
        if not hasattr(st, k):
            raise TypeError(f"unknown Clarabel setting {k!r}")
        setattr(st, k, v)
    return st


@dataclass
class ConicData:
    """Clarabel data ``min q'w  s.t.  b - A w in K`` of one restriction (module docstring).

    ``K`` = zero cone (``n_zero`` rows), non-negative cone (``n_nonneg``), then
    ``k`` second-order cones of size 3. Column layout: ``τ_0..τ_{k-1}``, then
    ``x`` column-major (``x[i, c]`` at ``k + c (k-1) + i``), then the ``λ``
    of the facet points in path order (``lam_col``).
    """

    q: np.ndarray
    A: sp.csc_matrix
    b: np.ndarray
    n_zero: int
    n_nonneg: int
    k: int
    facet_pts: np.ndarray  # indices i of the facet points
    lam_col: np.ndarray  # column of λ_i for each facet point
    P0: np.ndarray  # (n_f, 2) facet start points p
    D: np.ndarray  # (n_f, 2) facet directions q - p

    def cones(self) -> list:
        return (([clarabel.ZeroConeT(self.n_zero)] if self.n_zero else [])
                + ([clarabel.NonnegativeConeT(self.n_nonneg)] if self.n_nonneg else [])
                + [clarabel.SecondOrderConeT(3)] * self.k)


def restriction_conic_data(g: GCSGraph, regs: Sequence[int], edges: Sequence[int]) -> ConicData:
    """Assemble the restriction SOCP for ``regs`` (consecutive edges ``edges``) as sparse arrays.

    Rows and columns are laid out exactly as cvxpy 1.10 canonicalises the
    reference model of :func:`_solve_cvxpy` for Clarabel, so both
    implementations hand Clarabel the same data and return the same solution
    (checked by ``tests/test_gcs_restriction.py``). Only the overlap points'
    H-form rows are gathered in a Python loop; everything else is array code.
    """
    k = len(regs)
    m = k - 1  # interior points x_1..x_{k-1} (0-based i = 0..m-1)
    facets = [g.facet(e) for e in edges]
    is_f = np.array([f is not None for f in facets], dtype=bool)
    fi = np.flatnonzero(is_f)
    nf = len(fi)
    F = np.stack([facets[i] for i in fi]) if nf else np.zeros((0, 2, 2))
    P0, D = F[:, 0], F[:, 1] - F[:, 0]

    def xcol(i: np.ndarray, c: int) -> np.ndarray:
        return k + c * m + i

    lam_col = k + 2 * m + np.arange(nf)
    n = k + 2 * m + nf
    rows: list[np.ndarray] = []
    cols: list[np.ndarray] = []
    vals: list[np.ndarray] = []
    bs: list[np.ndarray] = []

    # zero cone: x_i - λ_i (q - p) = p, rows (2j, 2j+1) for the j-th facet point
    r_eq = np.arange(2 * nf).reshape(nf, 2)
    for c in range(2):
        rows += [r_eq[:, c], r_eq[:, c]]
        cols += [xcol(fi, c), lam_col]
        vals += [np.ones(nf), -D[:, c]]
    b_eq = P0.ravel()  # (p_x, p_y) per point, matching r_eq
    n_zero = 2 * nf

    # non-negative cone, per point in path order: -λ <= 0, λ <= 1 (facet) or A_u x <= b_u, A_v x <= b_v
    r0 = n_zero
    b_nn: list[np.ndarray] = []
    j = 0
    for i in range(m):
        if is_f[i]:
            rows.append(np.array([r0, r0 + 1]))
            cols.append(np.array([lam_col[j], lam_col[j]]))
            vals.append(np.array([-1.0, 1.0]))
            b_nn.append(np.array([0.0, 1.0]))
            r0 += 2
            j += 1
        else:
            Ru, Rv = g.region(regs[i]), g.region(regs[i + 1])
            H = np.vstack([Ru.A, Rv.A])
            nh = len(H)
            rr = np.arange(r0, r0 + nh)
            rows += [rr, rr]
            cols += [np.full(nh, xcol(i, 0)), np.full(nh, xcol(i, 1))]
            vals += [H[:, 0], H[:, 1]]
            b_nn.append(np.concatenate([Ru.b, Rv.b]))
            r0 += nh
    n_nonneg = r0 - n_zero

    # SOC block j (rows r0 + 3j + {0, 1, 2}): s = (τ_j, P_{j+1} - P_j), P_0 = start, P_k = goal
    base = r0 + 3 * np.arange(k)
    rows.append(base)
    cols.append(np.arange(k))
    vals.append(-np.ones(k))
    i_pts = np.arange(m)
    for c in range(2):
        # point i is P_{j+1} of block j = i (coefficient -1) and P_j of block j = i + 1 (coefficient +1)
        rows += [base[i_pts] + 1 + c, base[i_pts + 1] + 1 + c]
        cols += [xcol(i_pts, c), xcol(i_pts, c)]
        vals += [-np.ones(m), np.ones(m)]
    b_soc = np.zeros((k, 3))
    b_soc[0, 1:] = -g.start
    b_soc[-1, 1:] = g.goal

    A = sp.csc_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                      shape=(r0 + 3 * k, n))
    A.eliminate_zeros()  # e.g. axis-parallel facets: cvxpy stores no explicit zeros either
    b = np.concatenate([b_eq] + b_nn + [b_soc.ravel()])
    q = np.zeros(n)
    q[:k] = 1.0
    return ConicData(q, A, b, n_zero, n_nonneg, k, fi, lam_col, P0, D)


def _solve_clarabel(g: GCSGraph, regs: list[int], edges: list[int], solver_opts: dict[str, Any] | None,
                    t0: float) -> RestrictionResult:
    """Direct Clarabel call on :func:`restriction_conic_data` (module docstring)."""
    settings = _clarabel_settings(solver_opts)
    d = restriction_conic_data(g, regs, edges)
    n = len(d.q)
    try:
        sol = clarabel.DefaultSolver(sp.csc_matrix((n, n)), d.q, d.A, d.b, d.cones(), settings).solve()
    except Exception:  # noqa: BLE001 - Clarabel raises plain exceptions on bad data
        return RestrictionResult("solver_error", float("inf"), None, regs, 0.0, time.perf_counter() - t0)
    status = _CLARABEL_STATUS.get(str(sol.status), "solver_error")
    solve_t = float(sol.solve_time)
    if status not in ("optimal", "optimal_inaccurate"):
        return RestrictionResult(status, float("inf"), None, regs, solve_t, time.perf_counter() - t0)
    w = np.asarray(sol.x, dtype=np.float64)
    m = d.k - 1
    xs = np.column_stack([w[d.k:d.k + m], w[d.k + m:d.k + 2 * m]])
    # snap facet points exactly onto their segment (clip λ to [0, 1])
    lam = np.clip(w[d.lam_col], 0.0, 1.0)
    xs[d.facet_pts] = d.P0 + lam[:, None] * d.D
    return _finish(g, regs, status, xs, solve_t, t0)


def _solve_cvxpy(g: GCSGraph, regs: list[int], edges: list[int], solver: str, solver_opts: dict[str, Any] | None,
                 t0: float) -> RestrictionResult:
    """Reference implementation: the cvxpy model, compiled per call (module docstring)."""
    s, t = g.start, g.goal
    k = len(regs)
    x = cp.Variable((k - 1, 2), name="x")
    cons = []
    lam_parts: list[tuple[int, cp.Variable, np.ndarray]] = []
    for i in range(k - 1):
        u, v = regs[i], regs[i + 1]
        f = g.facet(edges[i])
        if f is not None:
            lam = cp.Variable(name=f"lam{i}")
            cons += [x[i] == f[0] + lam * (f[1] - f[0]), lam >= 0, lam <= 1]
            lam_parts.append((i, lam, f))
        else:
            Ru, Rv = g.region(u), g.region(v)
            cons += [Ru.A @ x[i] <= Ru.b, Rv.A @ x[i] <= Rv.b]
    pts = cp.vstack([s.reshape(1, 2), x, t.reshape(1, 2)])
    cost = cp.sum(cp.norm(pts[1:] - pts[:-1], 2, axis=1))
    prob = cp.Problem(cp.Minimize(cost), cons)
    opts = dict(DEFAULT_SOLVER_OPTS if solver == "CLARABEL" and solver_opts is None else (solver_opts or {}))
    try:
        prob.solve(solver=solver, **opts)
    except cp.error.SolverError:
        return RestrictionResult("solver_error", float("inf"), None, regs, 0.0, time.perf_counter() - t0)
    st = prob.solver_stats
    solve_t = float(st.solve_time) if st is not None and st.solve_time is not None else 0.0
    if prob.status not in ("optimal", "optimal_inaccurate"):
        return RestrictionResult(prob.status, float("inf"), None, regs, solve_t, time.perf_counter() - t0)
    xs = np.asarray(x.value, dtype=np.float64)
    # snap facet points exactly onto their segment (clip λ to [0, 1])
    for i, lam, f in lam_parts:
        lv = float(np.clip(lam.value, 0.0, 1.0))
        xs[i] = f[0] + lv * (f[1] - f[0])
    return _finish(g, regs, prob.status, xs, solve_t, t0)
