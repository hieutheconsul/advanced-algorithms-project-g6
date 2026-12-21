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

    ``params``: ``kind`` (default ``"cdt"``) plus builder keyword arguments
    (e.g. ``max_area``, ``quality``). No path yet; GCS is added in W3.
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


#: Keyword arguments of ``solve_gcs`` accepted in ``params``.
_GCS_PARAMS = ("kind", "rounding", "max_paths", "decomp_kw", "relax_kw", "restriction_kw")


@register_method("gcs")
def gcs(instance: Any, params: dict, rng: Any) -> dict:
    """Method (b): convex decomposition + GCS (relaxation LB, rounding UB).

    Wraps :func:`gcsplan.gcs.solve.solve_gcs`. ``params``: ``kind``
    (``"cdt"`` default, ``"hm"``), ``rounding`` (``"flow"`` default or
    ``"greedy"``), ``max_paths``, ``decomp_kw``, ``relax_kw``,
    ``restriction_kw``. Deterministic (rounding uses no randomness yet).

    ``length`` = UB (rounded, collision-free path), ``lb`` = relaxation
    value, ``gap_relax`` = (UB − LB)/LB. Offline = ``decomp_time_s`` +
    ``graph_build_time_s``; online = ``model_build_time_s`` +
    ``compile_time_s`` + ``solve_time_s`` + ``restriction_time_s`` (each
    component is also reported).
    """
    from gcsplan.gcs.solve import solve_gcs

    unknown = sorted(set(params) - set(_GCS_PARAMS))
    if unknown:
        raise TypeError(f"gcs: unknown params {unknown}; allowed: {list(_GCS_PARAMS)}")
    kw = dict(params)
    kind = kw.pop("kind", "cdt")
    t0 = time.perf_counter()
    r = solve_gcs(instance, kind=kind, **kw)
    wall = time.perf_counter() - t0
    feasible = bool(r.get("feasible"))
    path = r.get("path")
    t = {k: float(r.get(k) or 0.0) for k in (
        "decomp_time_s", "graph_build_time_s", "model_build_time_s", "compile_time_s",
        "solve_time_s", "restriction_time_s")}
    return {
        "found": feasible,
        "feasible": feasible,
        "length": _length_or_none(r.get("UB")) if feasible else None,
        "lb": _length_or_none(r.get("LB")),
        "gap_relax": _length_or_none(r.get("gap")) if feasible else None,
        "status": r.get("status"),
        "reason": r.get("reason"),
        "kind": r.get("kind", kind),
        "rounding": r.get("rounding"),
        "n_regions": r.get("n_regions"),
        "n_edges": r.get("n_edges"),
        "n_candidates": r.get("n_candidates"),
        "n_waypoints": 0 if path is None else len(path),
        "offline_time_s": t["decomp_time_s"] + t["graph_build_time_s"],
        "online_time_s": (t["model_build_time_s"] + t["compile_time_s"] + t["solve_time_s"]
                          + t["restriction_time_s"]),
        **t,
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


__all__ = ["MethodInfo", "register_method", "get_method", "available_methods"]
