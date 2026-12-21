"""Full GCS MICP (W4-B1): the exact model, shared with the relaxation.

The model is :func:`~gcsplan.gcs.relaxation.build_gcs_program` with
``relax=False`` (boolean ``y_e``): flow + spatial conservation, perspective
cones on both ends, edge intersection (entry point in ``X_u ∩ X_v``), degree
``in(v) <= 1``, the two-cycle elimination perspective rows (``cycle_cuts``,
decision 5 of the E1 freeze) and the 2-cycle cut ``y_uv + y_vu <= 1``; cost
``sum_e ||z'_e - z_e||_2``. Degree cap and both cycle cuts are redundant for the
MICP (a boolean simple path satisfies both) but tighten its continuous
relaxation, which is what branch-and-bound works on; they are **on** by
default here and recorded in ``MICPResult.constraints_on`` (Plan W4 pitfall:
report which constraints are used, it affects the E5 gaps).

On an exact partition (CDT, HM, trapezoids) the MICP optimum equals ``L*``
(Plan §4.4; needs ``edge_intersection``). Solver choice and settings come from
:mod:`gcsplan.gcs.solvers` (MOSEK if licensed, else SCIP; one thread, time
limit, MIP gap 1e-6). A time-out returns ``status="time_limit"`` with the
incumbent (``value``, path) if any and the best dual ``bound``; it never raises.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from .graph import GCSGraph
from .relaxation import build_gcs_program
from .solvers import DEFAULT_TIME_LIMIT_S, MIP_GAP, micp_solver_opts, pick_micp_solver, solve_problem


@dataclass
class MICPResult:
    """Outcome of :func:`solve_micp`.

    ``value``: cost of the incumbent (the GCS optimum when ``status ==
    "optimal"``), ``inf`` if none. ``bound``: best dual bound (``nan`` if the
    solver did not report one). ``regions``: region sequence ``v_1..v_k`` of the
    incumbent path; ``waypoints``: ``(k+1, 2)`` polyline ``start, x_1..x_{k-1},
    goal`` read from the lifted entry points ``z'_e``.
    """

    status: str
    value: float
    bound: float
    regions: list[int] | None
    waypoints: np.ndarray | None
    y: np.ndarray | None
    solver: str
    solver_version: str | None
    constraints_on: dict
    time_limit_s: float
    mip_gap: float
    build_time_s: float = 0.0
    compile_time_s: float = 0.0
    solve_time_s: float = 0.0
    wall_time_s: float = 0.0
    reason: str | None = None
    raw_status: str | None = None

    @property
    def feasible(self) -> bool:
        return self.waypoints is not None

    @property
    def optimal(self) -> bool:
        return self.status == "optimal"

    @property
    def rel_gap(self) -> float:
        if not (math.isfinite(self.value) and math.isfinite(self.bound)):
            return math.nan
        return (self.value - self.bound) / max(abs(self.value), 1e-12)


def path_from_y(g: GCSGraph, y: np.ndarray) -> list[int] | None:
    """Edge list of the s-t path selected by a 0/1 vector ``y`` (``y_e > 0.5``); ``None`` if broken."""
    on = np.flatnonzero(np.asarray(y) > 0.5)
    nxt: dict[int, int] = {}
    for e in on.tolist():
        nxt.setdefault(int(g.tail[e]), e)
    edges: list[int] = []
    v, seen = g.s, {g.s}
    while v != g.t:
        e = nxt.get(v)
        if e is None:
            return None
        edges.append(e)
        v = int(g.head[e])
        if v in seen:
            return None
        seen.add(v)
    return edges


def solve_micp(
    g: GCSGraph,
    solver: str = "auto",
    time_limit_s: float = DEFAULT_TIME_LIMIT_S,
    mip_gap: float = MIP_GAP,
    *,
    threads: int = 1,
    edge_intersection: bool = True,
    degree_cap: bool = True,
    cycle_cuts: bool = True,
    two_cycle_cut: bool = True,
    precheck: bool = True,
    verbose: bool = False,
) -> MICPResult:
    """Solve the GCS MICP on ``g`` exactly (up to ``mip_gap``); see :class:`MICPResult`."""
    t0 = time.perf_counter()
    on = {"relax": False, "flow": True, "spatial_conservation": True, "perspective_tail": True,
          "perspective_head": True, "edge_intersection": edge_intersection, "degree_cap": degree_cap,
          "cycle_cuts": cycle_cuts, "two_cycle_cut": two_cycle_cut}
    name = pick_micp_solver(solver)

    def _early(reason: str) -> MICPResult:
        return MICPResult("disconnected", math.inf, math.inf, None, None, None, name, None, on,
                          time_limit_s, mip_gap, wall_time_s=time.perf_counter() - t0, reason=reason)

    if not g.start_regions or not g.goal_regions:
        return _early(f"{'start' if not g.start_regions else 'goal'} lies in no region")
    if precheck and not g.reachable():
        return _early("goal region not reachable from start region in the region graph")

    prog = build_gcs_program(g, relax=False, edge_intersection=edge_intersection, degree_cap=degree_cap,
                             cycle_cuts=cycle_cuts, two_cycle_cut=two_cycle_cut)
    info = solve_problem(prog.problem, name, micp_solver_opts(name, time_limit_s, mip_gap, threads),
                         time_limit_s=time_limit_s, mip_gap=mip_gap, verbose=verbose)
    res = MICPResult(info.status, info.value, info.bound, None, None, None, name, info.solver_version,
                     prog.constraints_on, time_limit_s, mip_gap, prog.build_time_s, info.compile_time_s,
                     info.solve_time_s, 0.0, info.reason, info.raw_status)
    if info.status in ("infeasible", "infeasible_inaccurate"):
        res.value = res.bound = math.inf
        res.reason = "solver reports the MICP infeasible (s and t disconnected in the region graph)"
    if info.has_solution and prog.y.value is not None:
        y = np.asarray(prog.y.value, dtype=np.float64)
        res.y = np.round(np.clip(y, 0.0, 1.0))
        edges = path_from_y(g, y)
        if edges is not None:
            zp = np.column_stack([prog.zpx.value, prog.zpy.value])
            res.regions = [int(g.head[e]) for e in edges[:-1]]
            pts = [g.start] + [zp[e] / max(y[e], 1e-12) for e in edges[1:-1]] + [g.goal]
            res.waypoints = np.asarray(pts, dtype=np.float64)
        elif res.status == "optimal":
            res.status, res.reason = "solver_error", "solver returned y that is not a simple s-t path"
    res.wall_time_s = time.perf_counter() - t0
    return res
