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

import cvxpy as cp
import numpy as np

from .graph import GCSGraph

DEFAULT_SOLVER = "CLARABEL"
# tight tolerances: the W3 acceptance compares UB with L* at 1e-6 absolute
DEFAULT_SOLVER_OPTS = {"tol_gap_abs": 1e-10, "tol_gap_rel": 1e-10, "tol_feas": 1e-10}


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
) -> RestrictionResult:
    """Shortest polyline through the region sequence ``regions`` (``v_1..v_k``)."""
    t0 = time.perf_counter()
    regs = [int(r) for r in regions]
    s, t = g.start, g.goal
    if not regs:
        return RestrictionResult("invalid", float("inf"), None, regs, 0.0, time.perf_counter() - t0)
    if len(regs) == 1:
        wp = np.array([s, t])
        return RestrictionResult("optimal", float(np.linalg.norm(t - s)), wp, regs, 0.0, time.perf_counter() - t0)

    k = len(regs)
    x = cp.Variable((k - 1, 2), name="x")
    cons = []
    lam_parts: list[tuple[int, cp.Variable, np.ndarray]] = []
    for i in range(k - 1):
        u, v = regs[i], regs[i + 1]
        e = g.edge_id(u, v)  # KeyError if the regions are not adjacent
        f = g.facet(e)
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
    wp = np.vstack([s, xs, t])
    ub = float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum())  # length of the returned polyline
    return RestrictionResult(prob.status, ub, wp, regs, solve_t, time.perf_counter() - t0)
