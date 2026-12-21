"""End-to-end GCS pipeline with offline/online timing split (W3-B5).

``solve_gcs(instance, kind="cdt")`` runs decomposition -> graph -> relaxation
-> greedy rounding -> restriction and returns one flat ``dict`` suitable for a
runner JSONL row. Offline part: ``decomp_time_s`` + ``graph_build_time_s``;
online part: ``model_build_time_s`` (cvxpy expression tree) +
``compile_time_s`` (cvxpy canonicalisation, ``problem.compilation_time``) + ``solve_time_s``
(solver only) + ``restriction_time_s``.
"""

from __future__ import annotations

import math
import time
from typing import Any

from ..decomp import decompose
from .graph import build_gcs_graph
from .relaxation import solve_relaxation
from .restriction import best_restriction, greedy_path, solve_restriction


def solve_gcs(
    instance: Any,
    kind: str = "cdt",
    *,
    decomp_kw: dict[str, Any] | None = None,
    relax_kw: dict[str, Any] | None = None,
    restriction_kw: dict[str, Any] | None = None,
    rounding: str = "flow",
    max_paths: int = 10,
) -> dict[str, Any]:
    """Solve ``instance`` with GCS over the ``kind`` decomposition.

    Returned keys: ``LB``, ``UB``, ``path`` (``(m, 2)`` waypoints or ``None``),
    ``regions`` (region sequence), ``gap`` (δ_relax = (UB − LB)/LB), ``feasible``,
    ``status``, ``reason``, ``n_regions``, ``n_edges`` (directed GCS edges incl.
    s/t), ``n_candidates``, ``decomp_time_s``, ``graph_build_time_s``,
    ``model_build_time_s`` (building the cvxpy expressions), ``compile_time_s``,
    ``solve_time_s``, ``restriction_time_s``, ``kind``, ``constraints_on``.

    ``rounding="greedy"``: one restriction on the greedy max-y path (the W3
    card). ``rounding="flow"`` (default): best restriction over the greedy path
    plus up to ``max_paths`` flow-decomposition paths (see
    :func:`~gcsplan.gcs.restriction.best_restriction`).
    """
    t0 = time.perf_counter()
    dec = decompose(instance, kind=kind, **(decomp_kw or {}))
    decomp_t = time.perf_counter() - t0
    g = build_gcs_graph(dec, instance.start, instance.goal)
    rel = solve_relaxation(g, **(relax_kw or {}))
    out: dict[str, Any] = {
        "kind": kind,
        "n_regions": g.n_regions,
        "n_edges": g.n_edges,
        "decomp_time_s": decomp_t,
        "graph_build_time_s": g.stats["graph_build_time_s"],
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
        "rounding": rounding,
        "n_candidates": 0,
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
        raise ValueError(f"unknown rounding {rounding!r}; use 'greedy' or 'flow'")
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
    out.update(UB=ub, path=res.waypoints, gap=gap, feasible=True)
    return out
