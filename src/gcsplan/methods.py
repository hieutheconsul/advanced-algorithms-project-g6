"""Method registry for the experiment runner (owner C, W2-C6).

A *method* is a callable ``fn(instance, params, rng) -> dict`` that solves one
query on one instance and returns a flat, JSON-serialisable dict of metrics
(plan §2, ``docs/plan.md`` §2). Methods plug in by name with the decorator::

    from gcsplan.methods import register_method

    @register_method("my_method", randomized=True)
    def my_method(instance, params, rng):
        ...
        return {"length": ..., "found": ..., "offline_time_s": ..., "online_time_s": ...}

``rng`` is a ``numpy.random.Generator`` built from the run's method seed for
methods registered with ``randomized=True``; deterministic methods receive
``rng=None`` and are run once per instance (no method seeds).

Metric naming convention (shared by all methods so the analysis code can
compare them): ``length`` (``None`` if no path), ``found`` (bool),
``offline_time_s`` (query-independent work), ``online_time_s`` (per-query
work), ``collision_checks``, ``expanded``. Method-specific extras are allowed.

Heavy or not-yet-finished dependencies are imported *inside* the method, so
the registry itself always imports cleanly.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Callable

MethodFn = Callable[[Any, dict, Any], dict]


@dataclass(frozen=True)
class MethodInfo:
    name: str
    fn: MethodFn
    randomized: bool = False


_REGISTRY: dict[str, MethodInfo] = {}


def register_method(name: str, *, randomized: bool = False) -> Callable[[MethodFn], MethodFn]:
    """Decorator: register ``fn(instance, params, rng) -> dict`` under ``name``.

    Re-registering a name with a different function raises ``ValueError``.
    """

    def _add(fn: MethodFn) -> MethodFn:
        old = _REGISTRY.get(name)
        if old is not None and old.fn is not fn:
            raise ValueError(f"method {name!r} already registered")
        _REGISTRY[name] = MethodInfo(name=name, fn=fn, randomized=randomized)
        return fn

    return _add


def get_method(name: str) -> MethodInfo:
    try:
        return _REGISTRY[name]
    except KeyError:
        raise KeyError(f"unknown method {name!r}; available: {available_methods()}") from None


def available_methods() -> list[str]:
    return sorted(_REGISTRY)


def _length_or_none(x: Any) -> float | None:
    if x is None:
        return None
    x = float(x)
    return x if math.isfinite(x) else None


# --------------------------------------------------------------------------- #
# Built-in methods
# --------------------------------------------------------------------------- #


@register_method("vg_naive")
def vg_naive(instance: Any, params: dict, rng: Any) -> dict:
    """Method (a): naive O(n^3) visibility graph (offline) + A* (online)."""
    from gcsplan.visgraph import astar, build_visgraph_naive

    eps = params.get("eps")
    t0 = time.perf_counter()
    vg = build_visgraph_naive(instance, eps)
    t1 = time.perf_counter()
    res = astar(vg.adj, vg.coords, vg.s, vg.g)
    t2 = time.perf_counter()
    found = res.path is not None
    return {
        "found": found,
        "length": _length_or_none(res.length) if found else None,
        "offline_time_s": t1 - t0,
        "online_time_s": t2 - t1,
        "n_nodes": vg.n_nodes,
        "n_edges": vg.n_edges,
        "collision_checks": vg.stats.get("n_pair_tests"),
        "expanded": res.expanded,
        "pushes": res.pushes,
        "n_waypoints": len(res.path) if found else 0,
    }


@register_method("cdt_regions")
def cdt_regions(instance: Any, params: dict, rng: Any) -> dict:
    """Method (b), offline part only: convex decomposition of the free space.

    ``params``: ``kind`` (default ``"cdt"``; also ``"hm"``, ``"trapezoid"``,
    ``"boxes"``) plus that builder's keyword arguments, passed through
    unchanged (e.g. ``max_area``/``quality`` for CDT, ``n_cuts`` for
    trapezoids, ``n_cells``/``h``/``mode`` for boxes). No path: see ``gcs``.
    """
    from gcsplan.decomp import decompose

    kw = dict(params)
    kind = kw.pop("kind", "cdt")
    t0 = time.perf_counter()
    dec = decompose(instance, kind=kind, **kw)
    t1 = time.perf_counter()
    return {
        "found": None,
        "length": None,
        "offline_time_s": t1 - t0,
        "online_time_s": None,
        "kind": dec.kind,
        "n_regions": dec.n_regions,
        "n_edges": len(dec.adjacency),
        "exact": bool(dec.exact),
    }


@register_method("vg_sweep")
def vg_sweep(instance: Any, params: dict, rng: Any) -> dict:
    """Method (a), the optimum oracle: rotational-sweep visibility graph + A*.

    Wraps :func:`gcsplan.visgraph.oracle.optimal_length` (``method="sweep"``),
    so ``length`` is the exact optimum ``L*`` (``None`` + ``found=False``
    certifies infeasibility). ``params``: ``prune`` (``None`` or
    ``"supporting"``), ``eps``. Offline = VG build; online = A* query.
    """
    from gcsplan.visgraph.oracle import optimal_length

    unknown = sorted(set(params) - {"prune", "eps"})
    if unknown:
        raise TypeError(f"vg_sweep: unknown params {unknown}; allowed: ['prune', 'eps']")
    t0 = time.perf_counter()
    length, path, st = optimal_length(instance, method="sweep", eps=params.get("eps"),
                                      prune=params.get("prune"), use_cache=False)
    wall = time.perf_counter() - t0
    found = path is not None
    out: dict[str, Any] = {
        "found": found,
        "length": _length_or_none(length) if found else None,
        "offline_time_s": st.get("build_time_s"),
        "online_time_s": st.get("query_time_s"),
        "method_wall_s": wall,
        "n_nodes": st.get("n_nodes"),
        "n_edges": st.get("n_edges"),
        # The sweep has no single "pair test" counter like vg_naive; its
        # visibility tests are split into the vg_n_* counters below.
        "collision_checks": None,
        "expanded": st.get("expanded"),
        "pushes": st.get("pushes"),
        "edges_relaxed": st.get("edges_relaxed"),
        "n_waypoints": len(path) if found else 0,
        "prune": params.get("prune"),
    }
    for k in ("n_fast_blocked", "n_restricted", "n_kernel", "n_degenerate_sources"):
        if k in st:
            out[f"vg_{k}"] = st[k]
    return out


#: Keyword arguments of ``solve_gcs`` accepted in ``params`` (no ``seed``: the
#: runner's method seed drives the rounding through ``rng``).
_GCS_PARAMS = ("kind", "rounding", "max_trials", "max_paths", "decomp_kw", "relax_kw", "restriction_kw")


def _gcs_times(r: dict) -> dict[str, float]:
    return {k: float(r.get(k) or 0.0) for k in (
        "decomp_time_s", "graph_build_time_s", "attach_time_s", "model_build_time_s", "compile_time_s",
        "solve_time_s", "restriction_time_s")}


@register_method("gcs", randomized=True)
def gcs(instance: Any, params: dict, rng: Any) -> dict:
    """Method (b): convex decomposition + GCS (relaxation LB, rounding UB).

    Wraps :func:`gcsplan.gcs.solve.solve_gcs`. Randomised (W4): the runner's
    ``rng`` (built from the run's method seed) drives the randomised rounding,
    so ``seeds:`` in the config are the rounding seeds (Plan §2.4: >= 30).
    ``params``: ``kind`` (``"cdt"`` default, ``"hm"``, ``"trapezoid"``,
    ``"boxes"``; any :func:`gcsplan.decomp.available_kinds` entry),
    ``decomp_kw`` (builder kwargs, e.g. ``{n_cells: 64}`` for boxes,
    ``{n_cuts: 10}`` for trapezoids), ``rounding`` (``"mixed"`` default,
    ``"random"``, ``"flow"``, ``"greedy"``; the last two ignore ``rng``),
    ``max_paths``, ``max_trials``, ``relax_kw``, ``restriction_kw``. A
    ``seed`` key is rejected: seeds come from the runner. Called without an
    ``rng`` (direct use), ``solve_gcs`` falls back to ``default_rng(0)``.

    ``length`` = UB (rounded, collision-free path), ``lb`` = relaxation
    value, ``gap_relax`` = (UB − LB)/LB, ``certified_optimal`` = gap below the
    early-stop tolerance (UB proven optimal *for this cover*), ``n_trials`` =
    randomised DFS walks. Offline = ``decomp_time_s`` +
    ``graph_build_time_s`` (region graph, query-independent); online =
    ``attach_time_s`` (locate s/g, add source/target edges; E1 freeze
    decision 8) + ``model_build_time_s`` +
    ``compile_time_s`` + ``solve_time_s`` + ``restriction_time_s`` (each
    component is also reported; ``compile_time_s`` is cvxpy
    canonicalisation, ``solve_time_s`` the solver alone).
    """
    from gcsplan.gcs.solve import solve_gcs

    unknown = sorted(set(params) - set(_GCS_PARAMS))
    if unknown:
        raise TypeError(f"gcs: unknown params {unknown}; allowed: {list(_GCS_PARAMS)}")
    kw = dict(params)
    kind = kw.pop("kind", "cdt")
    t0 = time.perf_counter()
    r = solve_gcs(instance, kind=kind, rng=rng, **kw)
    wall = time.perf_counter() - t0
    feasible = bool(r.get("feasible"))
    path = r.get("path")
    t = _gcs_times(r)
    return {
        "found": feasible,
        "feasible": feasible,
        "length": _length_or_none(r.get("UB")) if feasible else None,
        "lb": _length_or_none(r.get("LB")),
        "gap_relax": _length_or_none(r.get("gap")) if feasible else None,
        "certified_optimal": bool(r.get("certified_optimal")),
        "n_trials": r.get("n_trials"),
        "relax_solver_options": r.get("relax_solver_options"),
        "restriction_method": r.get("restriction_method"),
        "status": r.get("status"),
        "reason": r.get("reason"),
        "kind": r.get("kind", kind),
        "rounding": r.get("rounding"),
        "n_regions": r.get("n_regions"),
        "n_edges": r.get("n_edges"),
        "n_candidates": r.get("n_candidates"),
        "n_waypoints": 0 if path is None else len(path),
        "offline_time_s": t["decomp_time_s"] + t["graph_build_time_s"],
        "online_time_s": (t["attach_time_s"] + t["model_build_time_s"] + t["compile_time_s"]
                          + t["solve_time_s"] + t["restriction_time_s"]),
        **t,
        "method_wall_s": wall,
    }


#: Keyword arguments of ``gcs_micp`` accepted in ``params``.
_GCS_MICP_PARAMS = ("kind", "time_limit_s", "decomp_kw", "solver", "mip_gap")


@register_method("gcs_micp")
def gcs_micp(instance: Any, params: dict, rng: Any) -> dict:
    """Method (b), exact: the GCS MICP (:func:`gcsplan.gcs.micp.solve_micp`).

    Deterministic. ``params``: ``kind`` (decomposition, as for ``gcs``),
    ``decomp_kw``, ``time_limit_s`` (solver time limit, default the solver
    adapter's), ``solver`` (``"auto"``: MOSEK if licensed, else SCIP),
    ``mip_gap``. One thread (adapter default).

    Metrics: ``value`` (incumbent cost, ``None`` if none), ``bound`` (best
    dual bound), ``mip_rel_gap``, ``status`` (``optimal``, ``time_limit``,
    ``disconnected``, ``infeasible``, ...), ``optimal``, ``solver``,
    ``solver_version``. ``length`` = ``value`` when an incumbent path exists
    (``found``). On an exact partition an ``optimal`` value equals ``L*``.
    Offline = decomposition + region graph (``decomp_time_s`` +
    ``graph_build_time_s``); online = ``attach_time_s`` (s/g attachment, E1
    freeze decision 8) + ``model_build_time_s`` + ``compile_time_s`` +
    ``solve_time_s`` (cvxpy compile and solver time kept separate).
    """
    from gcsplan.decomp import decompose
    from gcsplan.gcs.graph import attach, build_region_graph
    from gcsplan.gcs.micp import solve_micp

    unknown = sorted(set(params) - set(_GCS_MICP_PARAMS))
    if unknown:
        raise TypeError(f"gcs_micp: unknown params {unknown}; allowed: {list(_GCS_MICP_PARAMS)}")
    kind = params.get("kind", "cdt")
    solver_kw = {k: params[k] for k in ("time_limit_s", "solver", "mip_gap") if k in params}
    t0 = time.perf_counter()
    dec = decompose(instance, kind=kind, **(params.get("decomp_kw") or {}))
    t1 = time.perf_counter()
    rg = build_region_graph(dec)
    t2 = time.perf_counter()
    g = attach(rg, instance.start, instance.goal)
    t3 = time.perf_counter()
    res = solve_micp(g, **solver_kw)
    wall = time.perf_counter() - t0
    found = bool(res.feasible)
    value = _length_or_none(res.value)
    return {
        "found": found,
        "length": value if found else None,
        "value": value,
        "bound": _length_or_none(res.bound),
        "mip_rel_gap": _length_or_none(res.rel_gap),
        "status": res.status,
        "raw_status": res.raw_status,
        "reason": res.reason,
        "optimal": bool(res.optimal),
        "solver": res.solver,
        "solver_version": res.solver_version,
        "time_limit_s": res.time_limit_s,
        "mip_gap": res.mip_gap,
        "constraints_on": dict(res.constraints_on or {}),
        "kind": dec.kind,
        "n_regions": g.n_regions,
        "n_edges": g.n_edges,
        "n_waypoints": 0 if res.waypoints is None else len(res.waypoints),
        "decomp_time_s": t1 - t0,
        "graph_build_time_s": t2 - t1,
        "attach_time_s": t3 - t2,
        "model_build_time_s": res.build_time_s,
        "compile_time_s": res.compile_time_s,
        "solve_time_s": res.solve_time_s,
        "offline_time_s": t2 - t0,
        "online_time_s": (t3 - t2) + res.build_time_s + res.compile_time_s + res.solve_time_s,
        "micp_wall_time_s": res.wall_time_s,
        "method_wall_s": wall,
    }


# Keys looked up (in order) in ``PRMResult.stats`` for the shared metric names.
_PRM_STAT_ALIASES: dict[str, tuple[str, ...]] = {
    "offline_time_s": ("offline_time_s", "build_time_s", "roadmap_time_s"),
    "online_time_s": ("online_time_s", "query_time_s", "search_time_s"),
    "collision_checks": ("collision_checks", "n_collision_checks"),
    "expanded": ("expanded",),
    "n_components": ("n_components",),
    "n_samples": ("n_samples",),
    "n_edges": ("n_edges",),
}

#: Keyword arguments of ``prm_star`` accepted in ``params``.
_PRM_PARAMS = ("n_samples", "mode", "k_prm", "gamma_factor", "budget_s", "n_max", "eps")


@register_method("prmstar", randomized=True)
def prmstar(instance: Any, params: dict, rng: Any) -> dict:
    """Method (c): PRM* (``gcsplan.prm.prm_star``), imported lazily.

    ``params``: ``n_samples`` (fixed size; initial size in budget mode),
    ``mode`` (``"radius"`` default, or ``"knn"``), ``k_prm`` (knn, default
    2e), ``gamma_factor`` (radius, default 1.1), ``budget_s`` (equal time
    budget: grow the roadmap by doubling ``n`` until the budget is spent),
    ``n_max`` (cap in budget mode), ``eps``. Unknown keys raise ``TypeError``.

    Metrics: the shared names (``offline_time_s`` = roadmap build, all budget
    rounds included; ``online_time_s`` = union-find test + A*;
    ``collision_checks`` and ``expanded`` of the returned roadmap), plus
    ``n_samples`` (the ``n`` reached in budget mode), ``n_components``,
    ``n_edges``, and every scalar stat of ``PRMResult.stats`` prefixed with
    ``prm_`` (e.g. ``prm_k``, ``prm_radius``, ``prm_rounds``,
    ``prm_collision_checks_total``, ``prm_budget_exhausted``).
    """
    from gcsplan.prm import prm_star  # lazy: the runner works while prm is unfinished

    unknown = sorted(set(params) - set(_PRM_PARAMS))
    if unknown:
        raise TypeError(f"prmstar: unknown params {unknown}; allowed: {list(_PRM_PARAMS)}")
    t0 = time.perf_counter()
    res = prm_star(instance, rng=rng, **params)
    wall = time.perf_counter() - t0
    stats = dict(getattr(res, "stats", None) or {})
    length = _length_or_none(getattr(res, "length", None))
    path = getattr(res, "path", None)
    out: dict[str, Any] = {
        "found": path is not None and length is not None,
        "length": length,
        "method_wall_s": wall,
        "mode": stats.get("mode"),
        "budget_s": stats.get("budget_s"),
    }
    for key, aliases in _PRM_STAT_ALIASES.items():
        out[key] = next((stats[a] for a in aliases if a in stats), None)
    # Keep any other scalar stats (prefixed) for later analysis.
    for k, v in stats.items():
        if isinstance(v, (bool, int, float, str)) or v is None:
            out.setdefault(f"prm_{k}", v)
    return out


# ---------------------------------------------------------------------------
# Team methods (advanced-algorithms-project-g6): wrappers around the team's own
# modules in ``src/*.py`` with their common interface ``solve(instance_dict, seed)``.
# The team code is imported unchanged; every returned path is re-checked with our
# collision kernel (``path_valid``) so the methods double as cross-checks.
# ---------------------------------------------------------------------------

def _team_module(name: str):
    """Import ``src.<name>`` from the repo root (the team modules use ``from src.geometry import ...``)."""
    import importlib
    import sys
    from pathlib import Path

    root = str(Path(__file__).resolve().parents[2])
    if root not in sys.path:
        sys.path.insert(0, root)
    return importlib.import_module(f"src.{name}")


def _team_instance(instance) -> dict:
    """Our :class:`Instance` as the team's JSON map dict ``{name, bounds, start, goal, obstacles}``."""
    return {
        "name": instance.name or f"{instance.family}_{instance.seed}",
        "bounds": [float(v) for v in instance.bounds],
        "start": [float(v) for v in instance.start],
        "goal": [float(v) for v in instance.goal],
        "obstacles": [[[float(x), float(y)] for x, y in o.vertices] for o in instance.obstacles],
    }


def _team_metrics(instance, res: dict) -> dict[str, Any]:
    from gcsplan.geometry.visibility import segment_is_free

    path = res.get("path") or []
    found = bool(res.get("success")) and len(path) >= 2
    valid = None
    if found:
        valid = all(segment_is_free(path[i], path[i + 1], instance) for i in range(len(path) - 1))
    return {
        "found": found,
        "length": _length_or_none(res.get("path_length")) if found else None,
        "offline_time_s": res.get("offline_time"),
        "online_time_s": res.get("online_time"),
        "n_nodes": res.get("n_nodes"),
        "n_edges": res.get("n_edges"),
        "n_regions": res.get("n_regions"),
        "n_waypoints": len(path) if found else 0,
        "team_status": res.get("status"),
        "path_valid": valid,  # re-checked with gcsplan's kernel (slit rule included)
    }


@register_method("vg_hieu")
def _vg_hieu(instance, params: dict, rng) -> dict[str, Any]:
    """Hiếu's visibility graph + A* (``src/visibility_graph.py``), deterministic."""
    if params:
        raise TypeError(f"vg_hieu: takes no params, got {sorted(params)}")
    vg = _team_module("visibility_graph")
    return _team_metrics(instance, vg.solve(_team_instance(instance)))


@register_method("fpp_thu")
def _fpp_thu(instance, params: dict, rng) -> dict[str, Any]:
    """Thư's partial FPP: safe boxes + polygonal phase (``src/fpp.py``), deterministic."""
    unknown = set(params) - {"optimize_rep_points"}
    if unknown:
        raise TypeError(f"fpp_thu: unknown params {sorted(unknown)}; allowed: ['optimize_rep_points']")
    fpp = _team_module("fpp")
    res = fpp.solve(_team_instance(instance), optimize_rep_points=params.get("optimize_rep_points", True))
    return _team_metrics(instance, res)


__all__ = ["MethodInfo", "register_method", "get_method", "available_methods"]
