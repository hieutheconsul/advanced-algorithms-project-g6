"""Randomised rounding with an early-stop certificate (W4-B3, Plan §4.4).

Marcucci et al., Science Robotics 2023, Sec. 4: sample paths from the
relaxation's flows ``y`` and keep the best convex restriction.

:func:`random_path` — one seeded depth-first walk from ``s``: at vertex ``u``
pick an outgoing edge to an unvisited vertex with probability proportional to
``y_e`` (edges with ``y_e <= y_min`` are never taken); at a dead end mark ``u``
as explored and backtrack. No vertex is revisited, so the walk terminates
after at most ``|V|`` steps and returns a simple path whenever ``t`` is
reachable in the support of ``y`` (which flow conservation guarantees for a
relaxation solution).

:func:`randomized_rounding` — up to ``max_trials`` (M = 100) walks, keeping
the first ``n_paths`` (N = 10) **distinct** region sequences; a restriction is
solved for each new sequence as soon as it is found, the best one is the UB,
and sampling stops early once ``(UB - LB) / LB < tol`` (1e-6): then the path
is certified optimal for the GCS (``LB <= OPT <= UB``) and
``certified_optimal=True``. Optional ``extra_candidates`` (e.g. the
deterministic greedy/flow paths of W3) are restricted first and do **not**
count towards N (so the result is never worse than restricting them alone);
see :func:`gcsplan.gcs.solve.solve_gcs` for how the pipeline combines them.

Randomness: one ``numpy.random.Generator`` passed in by the caller (required,
never the global ``np.random``), so the same seed gives the same paths.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Sequence

import numpy as np

from .graph import GCSGraph
from .restriction import RestrictionResult, solve_restriction

N_PATHS = 10
MAX_TRIALS = 100
GAP_TOL = 1e-6
Y_MIN = 1e-9


@dataclass
class RoundingResult:
    best: RestrictionResult | None
    LB: float
    UB: float
    gap: float
    certified_optimal: bool
    n_candidates: int  # distinct sequences restricted (extra + random)
    n_trials: int  # random walks performed
    candidates: list[list[int]] = field(default_factory=list)
    ub_history: list[float] = field(default_factory=list)  # UB of each candidate in order
    restriction_time_s: float = 0.0


def _out_lists(g: GCSGraph) -> list[list[int]]:
    out: list[list[int]] = [[] for _ in range(g.n_vertices)]
    for e, a in enumerate(g.tail.tolist()):
        out[a].append(e)
    return out


def random_path(g: GCSGraph, y: np.ndarray, rng: np.random.Generator, *, y_min: float = Y_MIN,
                _out: list[list[int]] | None = None) -> list[int] | None:
    """One randomised DFS walk (see module docstring); returns ``[v_1..v_k]`` or ``None``."""
    if not isinstance(rng, np.random.Generator):
        raise TypeError("rng must be a numpy.random.Generator (use np.random.default_rng(seed))")
    y = np.asarray(y, dtype=np.float64)
    out = _out if _out is not None else _out_lists(g)
    head = g.head
    visited = np.zeros(g.n_vertices, dtype=bool)
    visited[g.s] = True
    path = [g.s]
    while path:
        u = path[-1]
        if u == g.t:
            return path[1:-1]
        cand = [e for e in out[u] if y[e] > y_min and not visited[head[e]]]
        if not cand:
            path.pop()  # dead end: u stays visited (explored), backtrack
            continue
        w = y[cand]
        e = cand[int(rng.choice(len(cand), p=w / w.sum()))] if len(cand) > 1 else cand[0]
        v = int(head[e])
        visited[v] = True
        path.append(v)
    return None


def _gap(lb: float, ub: float) -> float:
    if not math.isfinite(ub):
        return math.inf
    if lb > 0:
        return (ub - lb) / lb
    return 0.0 if ub <= 1e-12 else math.inf


def randomized_rounding(
    g: GCSGraph,
    y: np.ndarray,
    LB: float,
    rng: np.random.Generator,
    *,
    n_paths: int = N_PATHS,
    max_trials: int = MAX_TRIALS,
    tol: float = GAP_TOL,
    extra_candidates: Sequence[Sequence[int]] | None = None,
    early_stop: bool = True,
    y_min: float = Y_MIN,
    **restriction_kw: Any,
) -> RoundingResult:
    """Best restriction over randomly sampled paths; see the module docstring."""
    if not isinstance(rng, np.random.Generator):
        raise TypeError("rng must be a numpy.random.Generator (use np.random.default_rng(seed))")
    t0 = time.perf_counter()
    out = _out_lists(g)
    seen: set[tuple[int, ...]] = set()
    cands: list[list[int]] = []
    hist: list[float] = []
    best: RestrictionResult | None = None
    certified = False

    def _try(seq: Sequence[int]) -> bool:
        """Restrict ``seq`` if new; return True when the early-stop test fires."""
        nonlocal best
        key = tuple(int(v) for v in seq)
        if key in seen:
            return False
        seen.add(key)
        cands.append(list(key))
        r = solve_restriction(g, key, **restriction_kw)
        hist.append(r.UB)
        if r.waypoints is not None and (best is None or r.UB < best.UB):
            best = r
        return early_stop and best is not None and _gap(LB, best.UB) < tol

    trials = 0
    stop = False
    for seq in extra_candidates or ():
        if stop:
            break
        stop = _try(seq)
    n_extra = len(cands)
    while not stop and len(cands) - n_extra < n_paths and trials < max_trials:
        trials += 1
        seq = random_path(g, y, rng, y_min=y_min, _out=out)
        if seq is not None:
            stop = _try(seq)
    ub = best.UB if best is not None else math.inf
    gap = _gap(LB, ub)
    certified = best is not None and gap < tol
    return RoundingResult(best, LB, ub, gap, certified, len(cands), trials, cands, hist,
                          time.perf_counter() - t0)
