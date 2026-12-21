"""PRM* (Karaman & Frazzoli 2011): radius and k-nearest variants (W2-C5, W3-C1..C3, Plan §4.5).

Algorithm
---------
1. **Sampling.** ``n`` points drawn uniformly from the free space by
   rejection: uniform points in the bounds box, kept iff they are not in the
   closure of any obstacle (vectorised ``shapely.intersects_xy`` on the
   obstacle union). Points on an obstacle boundary have measure zero, so
   rejecting the closure does not bias the distribution. The generator
   ``rng`` is always passed in (never the global numpy state), and batches
   have a fixed size, so the same seed gives the same samples, and the first
   ``n`` samples of a longer stream are exactly the ``n`` samples of a shorter
   one (the *prefix property* used by the time-budget mode).
2. **Roadmap vertices.** The samples plus the start ``s`` and goal ``g``
   (node ids ``n`` and ``n + 1``). ``N = n + 2`` is the vertex count used in
   the formulas below (it keeps ``log N > 0`` for any ``n >= 0``).
3. **Neighbours** (one ``scipy.spatial.cKDTree``), ``d = 2``:

   * ``mode="radius"``: all pairs within ``r(N) = gamma (log N / N)^(1/d)``,
     ``gamma = gamma_factor * gamma_star``,
     ``gamma_star = 2 (1 + 1/d)^(1/d) (mu(X_free) / zeta_d)^(1/d)``,
     ``zeta_2 = pi``. ``mu(X_free)`` is the shapely area of the free space
     (not the bounding box: Plan W3 Pitfalls). Default ``gamma_factor = 1.1``.
     (``query_pairs`` is the symmetric, de-duplicated ``query_ball_point``.)
   * ``mode="knn"``: the ``k(N) = ceil(k_prm log N)`` nearest neighbours of
     every vertex (``cKDTree.query(k + 1)``, the point itself dropped),
     symmetrised: ``{i, j}`` is a candidate if ``j`` is among ``i``'s ``k``
     nearest *or* vice versa, so the candidate degree lies in ``[k, 2k]``
     (up to ties). K&F require ``k_prm > e (1 + 1/d) = 1.5 e`` for
     ``d = 2``; the default ``k_prm = 2e`` satisfies this.
4. **Edge check.** Every candidate pair is tested with the geometry kernel's
   :func:`~gcsplan.geometry.visibility.segment_is_free` rule (interior test
   plus slit rule). A ``shapely.STRtree`` of the obstacle bounding boxes
   first finds, in one bulk query per chunk of pairs, the obstacles whose
   bbox meets the segment's bbox grown by ``8 * eps``; the kernel then runs
   on that subset only. Obstacles outside the grown bbox can neither be
   crossed nor be touched by the slit probes (at distance ``4 * eps``), so the
   answer is the same as the full kernel call: the kernel stays
   authoritative. One kernel call = one *collision check*.
5. **Connectivity** (W3-C2). The endpoints of every free edge are merged in
   a :class:`~gcsplan.prm.unionfind.UnionFind`. If ``s`` and ``g`` end up in
   different components, A* is skipped and the result is "no path"
   immediately (``expanded = 0``). ``n_components`` is reported.
6. **Query.** Our own A* (:func:`gcsplan.visgraph.astar`) with the Euclidean
   heuristic on the edge-weighted roadmap (weights are Euclidean lengths).

Time budget (W3-C3)
-------------------
With ``budget_s`` the roadmap is rebuilt from scratch for
``n = n0, 2 n0, 4 n0, ...`` samples (``n0 = n_samples`` or 100), each round
reusing the same sample stream (prefix property) and the radius / ``k`` for
its own ``N``. A round that is still building when the budget runs out is
abandoned (the deadline is checked between chunks of edge checks); the last
*completed* roadmap is queried once. Hence the result for a reached ``n``
equals ``prm_star(instance, n, rng_with_same_seed, ...)`` exactly (same
roadmap, path, ``collision_checks``); only timings and the ``*_total``
counters differ. The first round always completes. The total time is
``budget_s`` plus at most one chunk of edge checks, one sampling/kd-tree step
and the final A* query. Rebuilding (rather than adding samples) is needed
because ``r(N)`` shrinks and ``k(N)`` grows with ``N``; the doubling keeps the
discarded work below the cost of the final round.

PRM* is probabilistically complete and asymptotically optimal but cannot
certify infeasibility: ``length = inf`` only means "no path in this roadmap".
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Iterator

import numpy as np
import shapely
from scipy.spatial import cKDTree

from gcsplan.geometry.eps import eps_for
from gcsplan.geometry.predicates import polygon_vertices
from gcsplan.geometry.visibility import _poly_bbox, _segment_free_xy
from gcsplan.visgraph.astar import astar

from .unionfind import UnionFind

__all__ = [
    "PRMResult",
    "K_PRM_DEFAULT",
    "gamma_star",
    "radius",
    "knn_k",
    "k_prm_star",
    "free_area",
    "sample_free",
    "prm_star",
]

#: Volume of the unit ball in R^d, for the dimensions we use.
_ZETA = {1: 2.0, 2: math.pi, 3: 4.0 * math.pi / 3.0}

#: Rejection-sampling batch size (fixed, so rng consumption is deterministic).
_BATCH = 1024

#: Candidate pairs per STRtree bulk query / deadline check.
_CHUNK = 4096

#: Default k-nearest constant: 2e > e (1 + 1/2) = 1.5e (Plan §4.5).
K_PRM_DEFAULT = 2.0 * math.e

#: Initial sample count of the time-budget mode when ``n_samples`` is not given.
_BUDGET_N0 = 100


@dataclass
class PRMResult:
    """Outcome of :func:`prm_star`.

    ``length`` is the path cost (``inf`` if ``s`` and ``g`` are not connected
    in the roadmap), ``path`` the ``(m, 2)`` waypoint array from start to goal
    (``None`` if no path), ``node_path`` the roadmap node ids. ``coords``
    (``(N, 2)``) and ``edges`` (``(E, 2)`` int pairs ``i < j``) describe the
    collision-free roadmap, for plots and tests. ``stats`` holds the counters
    listed in :func:`prm_star`.
    """

    length: float
    path: np.ndarray | None
    node_path: list[int] | None
    coords: np.ndarray
    edges: np.ndarray
    stats: dict[str, Any] = field(default_factory=dict)

    @property
    def found(self) -> bool:
        return self.path is not None


# --------------------------------------------------------------------------- #
# Formulas
# --------------------------------------------------------------------------- #


def gamma_star(free_area: float, d: int = 2) -> float:
    """Critical PRM* constant ``2 (1 + 1/d)^(1/d) (mu / zeta_d)^(1/d)`` (Plan §4.5)."""
    if d not in _ZETA:
        raise ValueError(f"unsupported dimension d={d}")
    if not free_area > 0:
        raise ValueError(f"free_area must be positive, got {free_area}")
    return 2.0 * (1.0 + 1.0 / d) ** (1.0 / d) * (free_area / _ZETA[d]) ** (1.0 / d)


def radius(n: int, gamma: float, d: int = 2) -> float:
    """Connection radius ``gamma * (log n / n)^(1/d)``; requires ``n >= 2``."""
    if n < 2:
        raise ValueError(f"radius needs n >= 2, got {n}")
    return gamma * (math.log(n) / n) ** (1.0 / d)


def k_prm_star(d: int = 2) -> float:
    """Critical k-nearest constant ``e (1 + 1/d)``; ``k_prm`` must exceed it."""
    return math.e * (1.0 + 1.0 / d)


def knn_k(n: int, k_prm: float = K_PRM_DEFAULT) -> int:
    """Neighbour count ``ceil(k_prm * log n)``; requires ``n >= 2`` and ``k_prm > 0``."""
    if n < 2:
        raise ValueError(f"knn_k needs n >= 2, got {n}")
    if not k_prm > 0:
        raise ValueError(f"k_prm must be positive, got {k_prm}")
    return max(1, math.ceil(k_prm * math.log(n)))


def free_area(instance: Any) -> float:
    """``mu(X_free)``: shapely area of the bounds box minus the obstacles."""
    return float(instance.free_space().area)


# --------------------------------------------------------------------------- #
# Sampling
# --------------------------------------------------------------------------- #


def _obstacle_union(instance: Any):
    if not instance.obstacles:
        return None
    u = shapely.union_all([o.to_shapely() for o in instance.obstacles])
    shapely.prepare(u)
    return u


class _FreeSampler:
    """Buffered rejection sampler: ``take(n)`` returns the first ``n`` samples of one stream."""

    def __init__(self, instance: Any, rng: np.random.Generator, max_batches: int = 100_000) -> None:
        if not isinstance(rng, np.random.Generator):
            raise TypeError("rng must be a numpy.random.Generator")
        self._rng = rng
        self._box = tuple(float(b) for b in instance.bounds)
        self._obst = _obstacle_union(instance)
        self._chunks: list[np.ndarray] = []
        self._have = 0
        self._batches = 0
        self._max_batches = max_batches
        self._buf = np.empty((0, 2))

    def take(self, n: int) -> np.ndarray:
        xmin, ymin, xmax, ymax = self._box
        while self._have < n:
            if self._batches >= self._max_batches:
                raise RuntimeError("rejection sampling failed: free space too small")
            self._batches += 1
            xs = self._rng.uniform(xmin, xmax, _BATCH)
            ys = self._rng.uniform(ymin, ymax, _BATCH)
            if self._obst is None:
                keep = np.ones(_BATCH, dtype=bool)
            else:
                keep = ~shapely.intersects_xy(self._obst, xs, ys)
            self._chunks.append(np.column_stack([xs[keep], ys[keep]]))
            self._have += int(keep.sum())
        if self._chunks:
            self._buf = np.concatenate([self._buf, *self._chunks])
            self._chunks = []
        return self._buf[:n]


def sample_free(instance: Any, n: int, rng: np.random.Generator, max_batches: int = 100_000) -> np.ndarray:
    """``(n, 2)`` points uniform in the free space (rejection sampling, see module doc)."""
    return _FreeSampler(instance, rng, max_batches).take(n).copy()


# --------------------------------------------------------------------------- #
# Roadmap construction
# --------------------------------------------------------------------------- #


class _Obstacles:
    """Obstacle data for the edge checks (built once per call)."""

    def __init__(self, instance: Any, eps: float) -> None:
        self.polys = [polygon_vertices(o) for o in instance.obstacles]
        self.bboxes = [_poly_bbox(v) for v in self.polys]
        self.bounds = tuple(float(b) for b in instance.bounds)
        self.eps = eps
        self.tree = shapely.STRtree(shapely.box(*np.asarray(self.bboxes).T)) if self.polys else None


@dataclass
class _Roadmap:
    n_samples: int
    coords: np.ndarray
    adj: dict[int, list[tuple[int, float]]]
    kept: list[tuple[int, int]]
    uf: UnionFind
    n_candidates: int
    collision_checks: int
    radius: float | None
    k: int | None
    sample_time_s: float = 0.0


def _candidate_pairs(coords: np.ndarray, mode: str, gamma: float, k_prm: float):
    """Sorted ``(P, 2)`` candidate pairs ``i < j`` plus ``(radius, k)`` (one is ``None``)."""
    n_nodes = len(coords)
    tree = cKDTree(coords)
    r: float | None = None
    k: int | None = None
    if mode == "radius":
        r = radius(n_nodes, gamma, 2)
        pairs = tree.query_pairs(r, output_type="ndarray").astype(np.int64, copy=False).reshape(-1, 2)
    else:
        k = knn_k(n_nodes, k_prm)
        kq = min(k + 1, n_nodes)
        _, idx = tree.query(coords, k=kq)
        idx = np.asarray(idx, dtype=np.int64).reshape(n_nodes, kq)
        rows = np.repeat(np.arange(n_nodes, dtype=np.int64), kq)
        cols = idx.ravel()
        m = rows != cols  # drop the point itself
        a, b = np.minimum(rows[m], cols[m]), np.maximum(rows[m], cols[m])
        pairs = np.unique(np.column_stack([a, b]), axis=0).reshape(-1, 2)
    if len(pairs):
        pairs = pairs[np.lexsort((pairs[:, 1], pairs[:, 0]))]  # deterministic order
    return pairs, r, k


def _build(
    samples: np.ndarray,
    s: np.ndarray,
    g: np.ndarray,
    obs: _Obstacles,
    mode: str,
    gamma: float,
    k_prm: float,
    deadline: float | None,
    counter: dict[str, int],
) -> _Roadmap | None:
    """Roadmap on ``samples + {s, g}``; ``None`` if ``deadline`` passed before it was complete.

    ``counter['collision_checks']`` is incremented by every kernel call, also
    for an abandoned build (it feeds ``collision_checks_total``).
    """
    coords = np.vstack([samples.reshape(-1, 2), s, g])
    n_nodes = len(coords)
    pairs, r, k = _candidate_pairs(coords, mode, gamma, k_prm)

    adj: dict[int, list[tuple[int, float]]] = {}
    kept: list[tuple[int, int]] = []
    uf = UnionFind(n_nodes)
    cl = coords.tolist()
    polys, bboxes, bounds, eps = obs.polys, obs.bboxes, obs.bounds, obs.eps
    grow = 8.0 * eps
    checks = 0
    for c0 in range(0, len(pairs), _CHUNK):
        if deadline is not None and time.perf_counter() > deadline:
            counter["collision_checks"] += checks
            return None
        chunk = pairs[c0 : c0 + _CHUNK]
        near: list[list[int]] = [[] for _ in range(len(chunk))]
        if obs.tree is not None:
            a, b = coords[chunk[:, 0]], coords[chunk[:, 1]]
            boxes = shapely.box(
                np.minimum(a[:, 0], b[:, 0]) - grow,
                np.minimum(a[:, 1], b[:, 1]) - grow,
                np.maximum(a[:, 0], b[:, 0]) + grow,
                np.maximum(a[:, 1], b[:, 1]) + grow,
            )
            qi, oi = obs.tree.query(boxes)
            for e, o in zip(qi.tolist(), oi.tolist()):
                near[e].append(o)
        for e, (i, j) in enumerate(chunk.tolist()):
            sub = sorted(near[e])
            checks += 1
            if _segment_free_xy(
                (cl[i][0], cl[i][1]),
                (cl[j][0], cl[j][1]),
                bounds,
                [polys[q] for q in sub],
                [bboxes[q] for q in sub],
                eps,
            ):
                w = math.hypot(cl[j][0] - cl[i][0], cl[j][1] - cl[i][1])
                adj.setdefault(i, []).append((j, w))
                adj.setdefault(j, []).append((i, w))
                kept.append((i, j))
                uf.union(i, j)
    counter["collision_checks"] += checks
    return _Roadmap(len(samples), coords, adj, kept, uf, int(len(pairs)), checks, r, k)


# --------------------------------------------------------------------------- #
# Public entry point
# --------------------------------------------------------------------------- #


def _doubling(n0: int, n_max: int | None) -> Iterator[int]:
    n = n0
    while n_max is None or n <= n_max:
        yield n
        n *= 2


def prm_star(
    instance: Any,
    n_samples: int | None = None,
    rng: np.random.Generator | None = None,
    gamma_factor: float = 1.1,
    mode: str = "radius",
    eps: float | None = None,
    k_prm: float = K_PRM_DEFAULT,
    budget_s: float | None = None,
    n_max: int | None = None,
) -> PRMResult:
    """Build a PRM* roadmap on ``instance`` and query ``start -> goal``.

    ``rng`` must be a ``numpy.random.Generator`` (required; the global numpy
    state is never used). ``mode`` is ``"radius"`` (``gamma = gamma_factor *
    gamma_star(mu(X_free))``) or ``"knn"`` (``k = ceil(k_prm log N)``).

    Fixed-size mode (default, ``budget_s=None``): ``n_samples`` samples
    (required). Time-budget mode: ``budget_s`` seconds, roadmaps for
    ``n0 = n_samples`` (default 100) doubled each round, optionally capped at
    ``n_max``; see the module doc.

    ``stats`` keys: ``mode``, ``n_samples`` (of the returned roadmap, i.e. the
    ``n`` reached in budget mode), ``n_nodes``, ``n_edges``, ``n_candidates``,
    ``radius`` (radius mode, else ``None``), ``k`` and ``k_prm`` (knn mode,
    else ``None``), ``gamma``, ``gamma_star``, ``gamma_factor``,
    ``free_area``, ``collision_checks`` (kernel calls for the returned
    roadmap), ``n_components``, ``st_connected``, ``expanded`` and ``pushes``
    (A*; 0 when skipped by the union-find test), ``sample_time_s``,
    ``build_time_s`` (from the start to the end of the returned roadmap, all
    rounds included in budget mode), ``query_time_s`` (union-find test + A*),
    ``total_time_s``, ``eps``, ``budget_s``, ``rounds`` (roadmaps completed),
    ``budget_exhausted`` (the budget ended the growth, rather than ``n_max``),
    ``collision_checks_total`` (all rounds, abandoned work included).
    """
    if mode not in ("radius", "knn"):
        raise ValueError(f"unknown mode {mode!r}; expected 'radius' or 'knn'")
    if not isinstance(rng, np.random.Generator):
        raise TypeError("rng must be a numpy.random.Generator")
    if mode == "knn" and not k_prm > 0:
        raise ValueError(f"k_prm must be positive, got {k_prm}")
    if budget_s is None:
        if n_samples is None:
            raise TypeError("n_samples is required unless budget_s is given")
        if n_samples < 0:
            raise ValueError("n_samples must be >= 0")
        n_iter: Iterator[int] = iter([int(n_samples)])
    else:
        if not budget_s > 0:
            raise ValueError(f"budget_s must be positive, got {budget_s}")
        n0 = _BUDGET_N0 if n_samples is None else int(n_samples)
        if n0 < 1:
            raise ValueError("n_samples (initial size) must be >= 1 in budget mode")
        if n_max is not None and n_max < n0:
            raise ValueError(f"n_max={n_max} is below the initial size {n0}")
        n_iter = _doubling(n0, n_max)
    if eps is None:
        eps = eps_for(instance)

    t0 = time.perf_counter()
    deadline = None if budget_s is None else t0 + float(budget_s)
    mu = free_area(instance)
    g_star = gamma_star(mu, 2)
    gamma = gamma_factor * g_star
    s = np.asarray(instance.start, dtype=float)
    g = np.asarray(instance.goal, dtype=float)
    obs = _Obstacles(instance, eps)
    sampler = _FreeSampler(instance, rng)
    counter = {"collision_checks": 0}

    best: _Roadmap | None = None
    rounds = 0
    exhausted = False
    build_end = t0
    for n in n_iter:
        ts = time.perf_counter()
        samples = sampler.take(n)
        t_sample = time.perf_counter() - ts
        # The first round is never abandoned, so a result exists for any budget.
        rm = _build(samples, s, g, obs, mode, gamma, k_prm, deadline if best is not None else None, counter)
        if rm is None:
            exhausted = True
            break
        rm.sample_time_s = t_sample
        best = rm
        rounds += 1
        build_end = time.perf_counter()
        if deadline is not None and build_end >= deadline:
            exhausted = True
            break
    assert best is not None
    build_time = build_end - t0

    t1 = time.perf_counter()
    n_nodes = len(best.coords)
    s_id, g_id = n_nodes - 2, n_nodes - 1
    connected = best.uf.connected(s_id, g_id)
    res = astar(best.adj, best.coords, s_id, g_id) if connected else None
    query_time = time.perf_counter() - t1

    stats = {
        "mode": mode,
        "n_samples": int(best.n_samples),
        "n_nodes": int(n_nodes),
        "n_edges": len(best.kept),
        "n_candidates": best.n_candidates,
        "radius": best.radius,
        "k": best.k,
        "k_prm": float(k_prm) if mode == "knn" else None,
        "gamma": gamma,
        "gamma_star": g_star,
        "gamma_factor": float(gamma_factor),
        "free_area": mu,
        "collision_checks": best.collision_checks,
        "n_components": best.uf.n_components,
        "st_connected": bool(connected),
        "expanded": res.expanded if res is not None else 0,
        "pushes": res.pushes if res is not None else 0,
        "sample_time_s": best.sample_time_s,
        "build_time_s": build_time,
        "query_time_s": query_time,
        "total_time_s": time.perf_counter() - t0,
        "eps": eps,
        "budget_s": None if budget_s is None else float(budget_s),
        "rounds": rounds,
        "budget_exhausted": bool(exhausted),
        "collision_checks_total": counter["collision_checks"],
    }
    edges = np.asarray(best.kept, dtype=np.int64).reshape(-1, 2)
    if res is None or res.path is None:
        return PRMResult(math.inf, None, None, best.coords, edges, stats)
    return PRMResult(res.length, best.coords[res.path].copy(), list(res.path), best.coords, edges, stats)
