"""Optimum oracle ``L*`` (W3-A5, Plan §4.2-4.3, M5).

:func:`optimal_length` builds the visibility graph and runs our A* on it.
By de Berg Lemma 15.1 a shortest path is a polyline through the nodes of
the visibility graph, so the A* length is the exact optimum ``L*`` (up to
float rounding), and ``inf`` certifies that no path exists (T4).

``method="sweep"`` (default) uses the O(n^2 log n) rotational sweep; it is
the default since the W3-A3 equivalence test (sweep edge set == naive edge
set on 200 random maps, mazes and traps) passes. ``method="naive"`` keeps
the O(n^3) reference available for cross-checks and the E2 curve.

Not registered in ``methods.py`` here: the runner track wires it.
"""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

from .astar import astar
from .naive import build_visgraph_naive
from .sweep import build_visgraph_sweep

__all__ = ["optimal_length", "ORACLE_METHODS"]

ORACLE_METHODS = ("sweep", "naive")


def optimal_length(
    instance: Any,
    method: str = "sweep",
    eps: float | None = None,
    prune: str | None = None,
) -> tuple[float, np.ndarray | None, dict]:
    """``(L*, path, stats)`` for ``instance``.

    ``path`` is a ``(m, 2)`` waypoint array from start to goal, or ``None``
    (with ``L* = inf``) if the goal is unreachable. ``stats`` has
    ``n_nodes``, ``n_edges``, ``expanded``, ``pushes``, ``build_time_s``,
    ``query_time_s`` plus ``method``, ``eps``, ``node_path`` (labels) and
    the builder's own counters. ``prune`` is passed to the sweep only
    (``"supporting"``, W3-A4); it is ignored by ``method="naive"``.
    """
    if method == "sweep":
        vg = build_visgraph_sweep(instance, eps=eps, prune=prune)
    elif method == "naive":
        vg = build_visgraph_naive(instance, eps=eps)
    else:
        raise ValueError(f"method must be one of {ORACLE_METHODS}, got {method!r}")
    t0 = time.perf_counter()
    res = astar(vg.adj, vg.coords, vg.s, vg.g)
    query_time = time.perf_counter() - t0
    stats = dict(vg.stats)
    stats.update(
        {
            "method": method,
            "n_nodes": vg.n_nodes,
            "n_edges": vg.n_edges,
            "expanded": res.expanded,
            "pushes": res.pushes,
            "build_time_s": vg.stats.get("build_time_s", math.nan),
            "query_time_s": query_time,
            "node_path": None if res.path is None else [vg.labels[i] for i in res.path],
        }
    )
    if res.path is None:
        return math.inf, None, stats
    return res.length, vg.coords[res.path].copy(), stats
