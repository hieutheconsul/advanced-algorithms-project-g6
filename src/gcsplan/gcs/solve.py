"""End-to-end GCS pipeline with offline/online timing split (W3-B5).

``solve_gcs(instance, kind="cdt")`` runs decomposition -> graph -> relaxation
-> rounding (default ``"mixed"``, W4-B3) -> restriction and returns one flat ``dict`` suitable for a
runner JSONL row. Offline part (query-independent, decision 8 of the E1
freeze): ``decomp_time_s`` + ``graph_build_time_s`` (region graph and point
locator, :func:`~gcsplan.gcs.graph.build_region_graph`); online part:
``attach_time_s`` (locate start/goal, add source/target edges,
:func:`~gcsplan.gcs.graph.attach`) + ``model_build_time_s`` (cvxpy expression tree) +
``compile_time_s`` (cvxpy canonicalisation, ``problem.compilation_time``) + ``solve_time_s``
(solver only) + ``restriction_time_s``.
"""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

from ..decomp import decompose
from .graph import attach, build_region_graph
from .relaxation import solve_relaxation
from .restriction import DEFAULT_METHOD, best_restriction, candidate_paths, greedy_path, solve_restriction
from .rounding import GAP_TOL, MAX_TRIALS, randomized_rounding

ROUNDINGS = ("mixed", "random", "flow", "greedy")
DEFAULT_SEED = 0


def solve_gcs(
    instance: Any,
    kind: str = "cdt",
    *,
    decomp_kw: dict[str, Any] | None = None,
    relax_kw: dict[str, Any] | None = None,
    restriction_kw: dict[str, Any] | None = None,
    rounding: str = "mixed",
    max_paths: int = 10,
    max_trials: int = MAX_TRIALS,
    rng: np.random.Generator | None = None,
    seed: int | None = None,
    early_stop_tol: float = GAP_TOL,
) -> dict[str, Any]:
    """Solve ``instance`` with GCS over the ``kind`` decomposition.

    Returned keys: ``LB``, ``UB``, ``path`` (``(m, 2)`` waypoints or ``None``),
    ``regions`` (region sequence), ``gap`` (δ_relax = (UB − LB)/LB), ``feasible``,
    ``status``, ``reason``, ``n_regions``, ``n_edges`` (directed GCS edges incl.
    s/t), ``n_candidates``, ``decomp_time_s``, ``graph_build_time_s`` (offline
    region graph), ``attach_time_s`` (online s/t attachment),
    ``model_build_time_s`` (building the cvxpy expressions), ``compile_time_s``,
    ``solve_time_s``, ``restriction_time_s``, ``kind``, ``constraints_on``.

    Rounding (W4-B3 decision):

    * ``"mixed"`` (default): the deterministic W3 candidates (greedy max-y path
      + up to ``max_paths`` flow-decomposition paths) first, then up to
      ``max_paths`` new randomised-DFS paths within ``max_trials`` walks
      (:func:`~gcsplan.gcs.rounding.randomized_rounding`), with the early stop
      ``(UB - LB)/LB < early_stop_tol``. Never worse than ``"flow"``;
    * ``"random"``: randomised rounding only (Marcucci et al. 2023, Sec. 4;
      use this for the paper reproduction);
    * ``"flow"``: greedy + flow-decomposition paths (the W3 default);
    * ``"greedy"``: one restriction on the greedy max-y path (W3 card).

    Randomness: ``rng`` (a ``numpy.random.Generator``) if given, else
    ``default_rng(seed)`` with ``seed`` defaulting to ``0``; the global
    ``np.random`` is never used. Extra keys: ``certified_optimal`` (gap below
    the tolerance), ``n_trials``, ``rounding_seed`` (``None`` when an ``rng`` was
    passed), ``relax_solver_options`` (solver settings of the relaxation, e.g.
    :func:`~gcsplan.gcs.solvers.clarabel_opts`) and ``restriction_method``
    (``"clarabel"`` direct or ``"cvxpy"``, see :mod:`gcsplan.gcs.restriction`).
    """
    if rounding not in ROUNDINGS:
        raise ValueError(f"unknown rounding {rounding!r}; use one of {ROUNDINGS}")
    t0 = time.perf_counter()
    dec = decompose(instance, kind=kind, **(decomp_kw or {}))
    decomp_t = time.perf_counter() - t0
    rg = build_region_graph(dec)  # offline
    g = attach(rg, instance.start, instance.goal)  # online
    rel = solve_relaxation(g, **(relax_kw or {}))
    out: dict[str, Any] = {
        "kind": kind,
        "n_regions": g.n_regions,
        "n_edges": g.n_edges,
        "decomp_time_s": decomp_t,
        "graph_build_time_s": rg.stats["graph_build_time_s"],
        "attach_time_s": g.stats["attach_time_s"],
        "model_build_time_s": rel.build_time_s,
        "compile_time_s": rel.compile_time_s,
        "solve_time_s": rel.solve_time_s,
        "restriction_time_s": 0.0,
        "LB": rel.LB,
        "UB": math.inf,
        "gap": math.inf,
        "path": None,
        "regions": None,
        "feasible": False,
        "status": rel.status,
        "reason": rel.reason,
        "constraints_on": rel.constraints_on,
        "relax_solver_options": dict(rel.solver_options),
        "restriction_method": (restriction_kw or {}).get("method", DEFAULT_METHOD),
        "rounding": rounding,
        "n_candidates": 0,
        "n_trials": 0,
        "certified_optimal": False,
        "rounding_seed": None,
    }
    if not rel.feasible:
        return out
    t1 = time.perf_counter()
    if rounding == "greedy":
        seq = greedy_path(g, rel.y)
        res = None if seq is None else solve_restriction(g, seq, **(restriction_kw or {}))
        n_cand = 0 if seq is None else 1
    elif rounding == "flow":
        res, n_cand = best_restriction(g, rel.y, max_paths=max_paths, **(restriction_kw or {}))
    else:
        if rng is None:
            out["rounding_seed"] = DEFAULT_SEED if seed is None else int(seed)
            rng = np.random.default_rng(out["rounding_seed"])
        extra = candidate_paths(g, rel.y, max_paths=max_paths) if rounding == "mixed" else None
        rr = randomized_rounding(g, rel.y, rel.LB, rng, n_paths=max_paths, max_trials=max_trials,
                                 tol=early_stop_tol, extra_candidates=extra, **(restriction_kw or {}))
        res, n_cand = rr.best, rr.n_candidates
        out["n_trials"] = rr.n_trials
    out["restriction_time_s"] = time.perf_counter() - t1
    out["n_candidates"] = n_cand
    if res is None or res.waypoints is None:  # cannot happen when the relaxation is feasible
        out.update(status="rounding_failed", reason="no restriction succeeded on the candidate paths")
        return out
    out["regions"] = res.regions
    lb, ub = rel.LB, res.UB
    if lb > 0:
        gap = (ub - lb) / lb
    else:
        gap = 0.0 if ub <= 1e-12 else math.inf
    out.update(UB=ub, path=res.waypoints, gap=gap, feasible=True, certified_optimal=bool(gap < early_stop_tol))
    return out
