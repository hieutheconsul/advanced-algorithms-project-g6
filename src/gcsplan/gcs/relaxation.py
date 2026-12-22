"""GCS program (shared by the convex relaxation, W3-B3, and the MICP, W4-B1).

Variables per directed edge ``e = (u, v)``: flow ``y_e`` and the lifted
points ``z_e = y_e x_u``, ``z'_e = y_e x_v`` (Plan §4.4). Each 2D lifted point
is stored as two length-``E`` vectors (``zx, zy`` and ``zpx, zpy``) so every
constraint family is one sparse matrix-vector product, never a Python loop
over edges (W3 pitfall: scalar loops make compile time dominate).

Constraints:

* flow: ``out(s) = 1``, ``in(t) = 1``, ``in(v) = out(v)`` and (``degree_cap``)
  ``in(v) <= 1`` for every region ``v``;
* spatial conservation: ``sum_in z' = sum_out z`` at every region;
* perspective cones: ``A_u z_e <= b_u y_e`` for region tails and
  ``A_v z'_e <= b_v y_e`` for region heads;
* **edge intersection** (``edge_intersection=True``, default): on
  region-region edges also ``A_u z'_e <= b_u y_e``, i.e. the point where the
  path enters ``v`` lies in ``X_u ∩ X_v`` (the shared facet). Without it the
  segment ``x_u -> x_v`` between two adjacent triangles may cut through an
  obstacle corner, so the MICP optimum can drop *below* L* on exact
  partitions; with it every segment lies in one convex region and the MICP
  optimum equals the restriction along the best region sequence (= L* on
  CDT/HM). The relaxation stays a valid lower bound either way;
* singletons: ``z_e = y_e * start`` on source edges and ``z'_e = y_e * goal``
  on target edges;
* ``cycle_cuts`` (**on** by default; decision 5 of
  ``docs/meetings/g4_e1_freeze.md``): the two-cycle elimination rows of
  Marcucci et al. (as in Drake's ``GraphOfConvexSets``). For every
  region-region edge ``e = (u, v)`` with reverse ``r = (v, u)`` the
  perspective of ``x_v in X_v`` holds for the flow entering ``v`` other than
  through ``e`` and not leaving back through ``r``:
  ``A_v (sum_in(v) z' - z'_e - z_r) <= b_v (sum_in(v) y - y_e - y_r)``.
  Valid for the MICP (on a simple path the bracket is ``0`` or ``x_v``
  lifted by ``1``), tighter for the relaxation; ``cycle_cuts=False`` is the
  E4/E5 ablation;
* ``two_cycle_cut`` (off by default, for W4-B1): the weaker ``y_uv + y_vu <= 1``.

Cost: ``sum_e ||z'_e - z_e||_2`` (an SOCP).

``relax=True`` gives ``y in [0, 1]`` (continuous), ``relax=False`` boolean
``y`` (the MICP; needs a mixed-integer SOCP solver such as MOSEK or SCIP).

Coordinate normalisation (``normalize=True``, **off** by default; studied for
G4 amendment decision 10 and kept as an option): the program is built in
the frame ``x' = (x - c) / L`` with ``c`` the centre and ``L`` the longer side
of the bounding box of all regions, so the map lies in ``[-1/2, 1/2]^2``.
Normals ``A`` are unchanged, ``b' = (b - A c) / L``, start/goal are mapped
the same way, and the solution is mapped back (``LB = L * value``,
``z = L z' + y c``). The feasible set and the optimum are the same up to this
affine map; only the solver's conditioning changes. Measured with
``scripts/check_clarabel.py``: on its own it does **not** remove Clarabel's
``optimal_inaccurate`` statuses, and since Clarabel's tolerances then apply in
unit-map units, the LB error grows to ~1e-7..1e-6 relative (LB above L* on
tight maps), so the adopted fix is the Clarabel setting in
:func:`~gcsplan.gcs.solvers.clarabel_opts` instead.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any

import cvxpy as cp
import numpy as np
import scipy.sparse as sp

from .graph import GCSGraph

DEFAULT_SOLVER = "CLARABEL"


@dataclass
class GCSProgram:
    problem: cp.Problem
    y: cp.Variable
    zx: cp.Variable
    zy: cp.Variable
    zpx: cp.Variable
    zpy: cp.Variable
    relax: bool
    constraints_on: dict
    build_time_s: float
    center: np.ndarray = field(default_factory=lambda: np.zeros(2))  # frame: x' = (x - center) / scale
    scale: float = 1.0

    def unscale(self, value: float, y: np.ndarray, z: np.ndarray, zp: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        """Map a solution of the (possibly normalised) program back to map coordinates."""
        yc = y[:, None] * self.center[None, :]
        return self.scale * value, self.scale * z + yc, self.scale * zp + yc


def normalization_frame(g: GCSGraph) -> tuple[np.ndarray, float]:
    """``(center, L)``: centre and longer side of the bounding box of all regions (``L >= 1e-12``)."""
    regs = g.decomposition.regions
    pts = np.vstack([r.vertices for r in regs] + [g.start[None, :], g.goal[None, :]])
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    return 0.5 * (lo + hi), float(max(np.max(hi - lo), 1e-12))


@dataclass
class GCSResult:
    """Solution of the GCS program.

    ``status`` is the cvxpy status (``"optimal"``, ``"optimal_inaccurate"``,
    ``"infeasible"`` ...) or ``"disconnected"`` when ``t`` is not reachable
    from ``s`` in the graph (the solver is then not called; ``reason`` says
    why). ``LB`` is the optimal value (``inf`` if infeasible/disconnected). The
    arrays ``y``, ``z``, ``zp`` are ``None`` unless a solution exists.
    """

    status: str
    LB: float
    y: np.ndarray | None
    z: np.ndarray | None  # (E, 2)
    zp: np.ndarray | None  # (E, 2)
    relax: bool
    compile_time_s: float = 0.0
    solve_time_s: float = 0.0
    build_time_s: float = 0.0
    wall_time_s: float = 0.0
    solver: str | None = None
    reason: str | None = None
    constraints_on: dict = field(default_factory=dict)
    solver_options: dict = field(default_factory=dict)

    @property
    def inaccurate(self) -> bool:
        """Clarabel met only its reduced tolerances (``optimal_inaccurate``); LB still usable, but flag it."""
        return self.status == "optimal_inaccurate"

    @property
    def feasible(self) -> bool:
        return self.status in ("optimal", "optimal_inaccurate")


def _incidence(idx: np.ndarray, n_rows: int, n_cols: int) -> sp.csr_matrix:
    """``M[idx[e], e] = 1``: rows = vertices, columns = edges."""
    e = np.arange(len(idx))
    return sp.csr_matrix((np.ones(len(idx)), (idx, e)), shape=(n_rows, n_cols))


def _stacked_cone(g: GCSGraph, edges: np.ndarray, region_of: np.ndarray,
                  b_of: list[np.ndarray]) -> tuple[sp.csr_matrix, sp.csr_matrix, sp.csr_matrix]:
    """Sparse ``(Px, Py, Pb)`` with ``Px @ wx + Py @ wy <= Pb @ y`` equal to
    ``A_r w_e <= b_r y_e`` for every ``e in edges`` and ``r = region_of[e]``
    (``b_r = b_of[r]``, the offsets in the program's frame)."""
    E = g.n_edges
    rows_x: list[np.ndarray] = []
    cols: list[np.ndarray] = []
    ax: list[np.ndarray] = []
    ay: list[np.ndarray] = []
    bb: list[np.ndarray] = []
    r0 = 0
    for e, r in zip(edges.tolist(), region_of.tolist()):
        reg = g.region(r)
        k = reg.n_facets
        rows_x.append(np.arange(r0, r0 + k))
        cols.append(np.full(k, e))
        ax.append(reg.A[:, 0])
        ay.append(reg.A[:, 1])
        bb.append(b_of[r])
        r0 += k
    if r0 == 0:
        z = sp.csr_matrix((0, E))
        return z, z, z
    R = np.concatenate(rows_x)
    C = np.concatenate(cols)
    shape = (r0, E)
    Px = sp.csr_matrix((np.concatenate(ax), (R, C)), shape=shape)
    Py = sp.csr_matrix((np.concatenate(ay), (R, C)), shape=shape)
    Pb = sp.csr_matrix((np.concatenate(bb), (R, C)), shape=shape)
    return Px, Py, Pb


def _region_facets(g: GCSGraph, b_of: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Stacked ``(A_all (F, 2), b_all (F,), offset (n+1,))`` of all regions' facets."""
    regs = g.decomposition.regions
    if not regs:
        return np.zeros((0, 2)), np.zeros(0), np.zeros(1, dtype=np.int64)
    A_all = np.vstack([r.A for r in regs])
    b_all = np.concatenate(b_of)
    off = np.concatenate([[0], np.cumsum([r.n_facets for r in regs])]).astype(np.int64)
    return A_all, b_all, off


def _cycle_cut_matrices(g: GCSGraph, b_of: list[np.ndarray]) -> tuple[sp.csr_matrix, ...] | None:
    """Sparse ``(Px, Py, Qx, Qy, Pb)`` with ``Px @ zpx + Py @ zpy + Qx @ zx + Qy @ zy <= Pb @ y``
    equal to the two-cycle rows (module docstring), one block of ``n_facets(v)`` rows per
    region-region edge ``e = (u, v)``; the reverse of edge ``e`` is ``e ^ 1``."""
    K = g.n_region_edges
    if K == 0:
        return None
    E, nv = g.n_edges, g.n_vertices
    A_all, b_all, off = _region_facets(g, b_of)
    edges = np.arange(K, dtype=np.int64)
    v = np.asarray(g.head[:K], dtype=np.int64)
    nf = off[v + 1] - off[v]
    n_rows = int(nf.sum())
    row_edge = np.repeat(edges, nf)  # edge e of each row
    row_start = np.repeat(np.cumsum(nf) - nf, nf)
    facet = np.repeat(off[v], nf) + (np.arange(n_rows) - row_start)  # global facet index of each row
    ax, ay, bb = A_all[facet, 0], A_all[facet, 1], b_all[facet]
    rows = np.arange(n_rows)
    ones = np.ones(n_rows)
    # S[row, i] = 1 for every edge i entering v(row), minus edge e itself
    Rsel = sp.csr_matrix((ones, (rows, v[row_edge])), shape=(n_rows, nv))
    Iin = _incidence(g.head, nv, E)
    Esel = sp.csr_matrix((ones, (rows, row_edge)), shape=(n_rows, E))
    Rrev = sp.csr_matrix((ones, (rows, row_edge ^ 1)), shape=(n_rows, E))
    S = (Rsel @ Iin - Esel).tocsr()
    Dx, Dy, Db = sp.diags(ax), sp.diags(ay), sp.diags(bb)
    Px, Py = (Dx @ S).tocsr(), (Dy @ S).tocsr()
    Qx, Qy = (-(Dx @ Rrev)).tocsr(), (-(Dy @ Rrev)).tocsr()
    Pb = (Db @ (S - Rrev)).tocsr()
    return Px, Py, Qx, Qy, Pb


def build_gcs_program(
    g: GCSGraph,
    relax: bool = True,
    *,
    edge_intersection: bool = True,
    degree_cap: bool = True,
    cycle_cuts: bool = True,
    two_cycle_cut: bool = False,
    normalize: bool = False,
) -> GCSProgram:
    """Build the cvxpy GCS program on graph ``g`` (requires ``g.start_regions`` and
    ``g.goal_regions`` non-empty). ``normalize=True`` builds it in the unit frame
    of :func:`normalization_frame` (module docstring); map a solution back with
    :meth:`GCSProgram.unscale`."""
    if not g.start_regions or not g.goal_regions:
        raise ValueError("start or goal lies in no region; check GCSGraph.reachable() first")
    t0 = time.perf_counter()
    E, n = g.n_edges, g.n_regions
    center, L = normalization_frame(g) if normalize else (np.zeros(2), 1.0)
    regs = g.decomposition.regions
    b_of = [(r.b - r.A @ center) / L for r in regs] if normalize else [r.b for r in regs]
    start, goal = (g.start - center) / L, (g.goal - center) / L
    tail, head = g.tail, g.head
    y = cp.Variable(E, boolean=not relax, name="y")
    zx, zy = cp.Variable(E, name="zx"), cp.Variable(E, name="zy")
    zpx, zpy = cp.Variable(E, name="zpx"), cp.Variable(E, name="zpy")
    cons: list = []
    if relax:
        cons += [y >= 0, y <= 1]

    # flow (rows 0..n-1 regions, n = s, n+1 = t)
    Iout = _incidence(tail, n + 2, E)
    Iin = _incidence(head, n + 2, E)
    cons += [Iout[g.s] @ y == 1, Iin[g.t] @ y == 1]
    Rout, Rin = Iout[:n], Iin[:n]
    if n:
        cons.append(Rin @ y == Rout @ y)
        if degree_cap:
            cons.append(Rin @ y <= 1)
        # spatial conservation
        cons += [Rin @ zpx == Rout @ zx, Rin @ zpy == Rout @ zy]

    # perspective cones on region tails and region heads
    tail_e = np.flatnonzero(tail < n)
    head_e = np.flatnonzero(head < n)
    for (wx, wy), edges, reg_of in (
        ((zx, zy), tail_e, tail[tail_e]),
        ((zpx, zpy), head_e, head[head_e]),
    ):
        Px, Py, Pb = _stacked_cone(g, edges, reg_of, b_of)
        if Px.shape[0]:
            cons.append(Px @ wx + Py @ wy <= Pb @ y)
    if edge_intersection:
        rr = np.arange(g.n_region_edges)
        Px, Py, Pb = _stacked_cone(g, rr, tail[rr], b_of)
        if Px.shape[0]:
            cons.append(Px @ zpx + Py @ zpy <= Pb @ y)

    # singletons
    se, te = g.source_edges, g.target_edges
    cons += [zx[se] == start[0] * y[se], zy[se] == start[1] * y[se]]
    cons += [zpx[te] == goal[0] * y[te], zpy[te] == goal[1] * y[te]]

    if cycle_cuts:
        mats = _cycle_cut_matrices(g, b_of)
        if mats is not None:
            Px, Py, Qx, Qy, Pb = mats
            cons.append(Px @ zpx + Py @ zpy + Qx @ zx + Qy @ zy <= Pb @ y)

    if two_cycle_cut and g.n_region_edges:
        # edges 2k and 2k+1 are the two directions of adjacency k
        cons.append(y[0 : g.n_region_edges : 2] + y[1 : g.n_region_edges : 2] <= 1)

    cost = cp.sum(cp.norm(cp.vstack([zpx - zx, zpy - zy]), 2, axis=0))
    prob = cp.Problem(cp.Minimize(cost), cons)
    on = {
        "relax": relax,
        "flow": True,
        "spatial_conservation": True,
        "perspective_tail": True,
        "perspective_head": True,
        "edge_intersection": edge_intersection,
        "degree_cap": degree_cap,
        "cycle_cuts": cycle_cuts,
        "two_cycle_cut": two_cycle_cut,
        "normalize": normalize,
    }
    return GCSProgram(prob, y, zx, zy, zpx, zpy, relax, on, time.perf_counter() - t0, center, L)


def solve_gcs_program(
    g: GCSGraph,
    relax: bool = True,
    *,
    solver: str = DEFAULT_SOLVER,
    solver_opts: dict[str, Any] | None = None,
    edge_intersection: bool = True,
    degree_cap: bool = True,
    cycle_cuts: bool = True,
    two_cycle_cut: bool = False,
    precheck: bool = True,
    normalize: bool = False,
) -> GCSResult:
    """Build and solve the GCS program; see :class:`GCSResult`.

    With ``precheck`` (default) an s-t reachability BFS runs first and a
    disconnected graph returns ``status="disconnected"`` without calling the
    solver. A start/goal in no region always returns early. ``normalize``
    (default off, see the module docstring) solves in the unit frame; ``LB``,
    ``z`` and ``zp`` are always returned in map coordinates. Clarabel runs with
    :func:`~gcsplan.gcs.solvers.clarabel_opts` unless ``solver_opts`` is given.
    """
    t0 = time.perf_counter()
    if not g.start_regions or not g.goal_regions:
        which = "start" if not g.start_regions else "goal"
        return GCSResult("disconnected", float("inf"), None, None, None, relax,
                         wall_time_s=time.perf_counter() - t0, reason=f"{which} lies in no region")
    if precheck and not g.reachable():
        return GCSResult("disconnected", float("inf"), None, None, None, relax,
                         wall_time_s=time.perf_counter() - t0,
                         reason="goal region not reachable from start region in the region graph")
    prog = build_gcs_program(g, relax, edge_intersection=edge_intersection, degree_cap=degree_cap,
                             cycle_cuts=cycle_cuts, two_cycle_cut=two_cycle_cut, normalize=normalize)
    if solver_opts is None and solver.upper() == "CLARABEL":
        from .solvers import clarabel_opts

        opts = clarabel_opts()  # single thread, tolerances logged (W4-B2)
    else:
        opts = dict(solver_opts or {})
    try:
        prog.problem.solve(solver=solver, **opts)
    except cp.error.SolverError as exc:
        return GCSResult("solver_error", float("inf"), None, None, None, relax,
                         build_time_s=prog.build_time_s, wall_time_s=time.perf_counter() - t0,
                         solver=solver, reason=str(exc), constraints_on=prog.constraints_on)
    status = prog.problem.status
    compile_t = float(getattr(prog.problem, "compilation_time", 0.0) or 0.0)
    st = prog.problem.solver_stats
    solve_t = float(st.solve_time) if st is not None and st.solve_time is not None else 0.0
    res = GCSResult(status, float("inf"), None, None, None, relax, compile_t, solve_t, prog.build_time_s,
                    time.perf_counter() - t0, solver, None, prog.constraints_on, dict(opts))
    if status in ("optimal", "optimal_inaccurate"):
        y_raw = np.asarray(prog.y.value, dtype=np.float64)
        res.LB, res.z, res.zp = prog.unscale(float(prog.problem.value), y_raw,
                                             np.column_stack([prog.zx.value, prog.zy.value]),
                                             np.column_stack([prog.zpx.value, prog.zpy.value]))
        res.y = np.clip(y_raw, 0.0, 1.0)
    elif status in ("infeasible", "infeasible_inaccurate"):
        res.reason = "solver reports the program infeasible (s and t disconnected in the region graph)"
    return res


def solve_relaxation(g: GCSGraph, **kw: Any) -> GCSResult:
    """Convex relaxation (``y in [0, 1]``); ``LB`` is a lower bound on the GCS optimum."""
    return solve_gcs_program(g, relax=True, **kw)
