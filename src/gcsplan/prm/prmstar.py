"""PRM* (Karaman & Frazzoli 2011), radius variant (W2-C5, Plan §4.5).

Algorithm
---------
1. **Sampling.** ``n_samples`` points drawn uniformly from the free space by
   rejection: uniform points in the bounds box, kept iff they are not in the
   closure of any obstacle (vectorised ``shapely.intersects_xy`` on the
   obstacle union). Points on an obstacle boundary have measure zero, so
   rejecting the closure does not bias the distribution. The generator
   ``rng`` is always passed in (never the global numpy state), and batches
   have a fixed size, so the same seed gives the same samples.
2. **Roadmap vertices.** The samples plus the start ``s`` and goal ``g``
   (node ids ``n_samples`` and ``n_samples + 1``).
3. **Connection radius.** ``r(n) = gamma * (log n / n)^(1/d)`` with
   ``gamma = gamma_factor * gamma_star`` and
   ``gamma_star = 2 (1 + 1/d)^(1/d) (mu(X_free) / zeta_d)^(1/d)``,
   ``d = 2``, ``zeta_2 = pi`` (volume of the unit ball). ``mu(X_free)`` is the
   shapely area of the free space (not the bounding box: Plan W3 Pitfalls).
   ``n`` is the number of roadmap vertices (``n_samples + 2``), which keeps
   ``r > 0`` even for ``n_samples = 1``.
4. **Neighbours.** All vertex pairs within ``r`` from one
   ``scipy.spatial.cKDTree`` (``query_pairs``, which is the symmetric,
   de-duplicated form of ``query_ball_point``).
5. **Edge check.** Every candidate pair is tested with the geometry kernel's
   :func:`~gcsplan.geometry.visibility.segment_is_free` rule (interior test
   plus slit rule). A ``shapely.STRtree`` of the obstacle bounding boxes
   first finds, in one bulk query, the obstacles whose bbox meets the
   segment's bbox grown by ``8 * eps``; the kernel then runs on that subset
   only. Obstacles outside the grown bbox can neither be crossed nor be
   touched by the slit probes (at distance ``4 * eps``), so the answer is the
   same as the full kernel call: the kernel stays authoritative.
6. **Query.** Our own A* (:func:`gcsplan.visgraph.astar`) with the Euclidean
   heuristic on the edge-weighted roadmap (weights are Euclidean lengths).

PRM* is probabilistically complete and asymptotically optimal but cannot
certify infeasibility: ``length = inf`` only means "no path in this roadmap".

The ``"knn"`` mode (k = ceil(k_PRM log n)) arrives with W3-C1; union-find
early connectivity checks with W3-C2.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np
import shapely
from scipy.spatial import cKDTree

from gcsplan.geometry.eps import eps_for
from gcsplan.geometry.predicates import polygon_vertices
from gcsplan.geometry.visibility import _poly_bbox, _segment_free_xy
from gcsplan.visgraph.astar import astar

__all__ = ["PRMResult", "gamma_star", "radius", "free_area", "sample_free", "prm_star"]

#: Volume of the unit ball in R^d, for the dimensions we use.
_ZETA = {1: 2.0, 2: math.pi, 3: 4.0 * math.pi / 3.0}

#: Rejection-sampling batch size (fixed, so rng consumption is deterministic).
_BATCH = 1024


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


def free_area(instance: Any) -> float:
    """``mu(X_free)``: shapely area of the bounds box minus the obstacles."""
    return float(instance.free_space().area)


def _obstacle_union(instance: Any):
    if not instance.obstacles:
        return None
    u = shapely.union_all([o.to_shapely() for o in instance.obstacles])
    shapely.prepare(u)
    return u


def sample_free(instance: Any, n: int, rng: np.random.Generator, max_batches: int = 100_000) -> np.ndarray:
    """``(n, 2)`` points uniform in the free space (rejection sampling, see module doc)."""
    if not isinstance(rng, np.random.Generator):
        raise TypeError("rng must be a numpy.random.Generator")
    xmin, ymin, xmax, ymax = (float(b) for b in instance.bounds)
    obst = _obstacle_union(instance)
    out: list[np.ndarray] = []
    have = 0
    for _ in range(max_batches):
        if have >= n:
            break
        xs = rng.uniform(xmin, xmax, _BATCH)
        ys = rng.uniform(ymin, ymax, _BATCH)
        keep = np.ones(_BATCH, dtype=bool) if obst is None else ~shapely.intersects_xy(obst, xs, ys)
        pts = np.column_stack([xs[keep], ys[keep]])
        out.append(pts)
        have += len(pts)
    else:
        if have < n:
            raise RuntimeError("rejection sampling failed: free space too small")
    if not out:
        return np.empty((0, 2))
    return np.concatenate(out)[:n]


def prm_star(
    instance: Any,
    n_samples: int,
    rng: np.random.Generator,
    gamma_factor: float = 1.1,
    mode: str = "radius",
    eps: float | None = None,
) -> PRMResult:
    """Build a PRM* roadmap on ``instance`` and query ``start -> goal``.

    ``rng`` must be a ``numpy.random.Generator`` (required; the global numpy
    state is never used). ``gamma = gamma_factor * gamma_star(mu(X_free))``.

    ``stats`` keys: ``mode``, ``n_samples``, ``n_nodes``, ``n_edges``,
    ``n_candidates`` (pairs within ``r``), ``radius``, ``gamma``,
    ``gamma_star``, ``gamma_factor``, ``free_area``, ``collision_checks``
    (kernel calls, one per candidate pair), ``expanded`` and ``pushes``
    (A*), ``sample_time_s``, ``build_time_s`` (sampling + neighbours + edge
    checks), ``query_time_s`` (A*), ``eps``.
    """
    if mode == "knn":
        raise NotImplementedError("k-nearest PRM* is W3-C1")
    if mode != "radius":
        raise ValueError(f"unknown mode {mode!r}; expected 'radius' or 'knn'")
    if not isinstance(rng, np.random.Generator):
        raise TypeError("rng must be a numpy.random.Generator")
    if n_samples < 0:
        raise ValueError("n_samples must be >= 0")
    if eps is None:
        eps = eps_for(instance)

    t0 = time.perf_counter()
    mu = free_area(instance)
    g_star = gamma_star(mu, 2)
    gamma = gamma_factor * g_star

    samples = sample_free(instance, n_samples, rng)
    t_sample = time.perf_counter() - t0
    s = np.asarray(instance.start, dtype=float)
    g = np.asarray(instance.goal, dtype=float)
    coords = np.vstack([samples.reshape(-1, 2), s, g])
    n_nodes = len(coords)
    s_id, g_id = n_nodes - 2, n_nodes - 1
    r = radius(n_nodes, gamma, 2)

    pairs = cKDTree(coords).query_pairs(r, output_type="ndarray")
    if len(pairs):
        pairs = pairs[np.lexsort((pairs[:, 1], pairs[:, 0]))]  # deterministic order

    # Edge checks: STRtree pre-filter on obstacle bboxes, kernel authoritative.
    polys = [polygon_vertices(o) for o in instance.obstacles]
    bboxes = [_poly_bbox(v) for v in polys]
    bounds = tuple(float(b) for b in instance.bounds)
    near: list[list[int]] = [[] for _ in range(len(pairs))]
    if len(pairs) and polys:
        tree = shapely.STRtree(shapely.box(*np.asarray(bboxes).T))
        a, b = coords[pairs[:, 0]], coords[pairs[:, 1]]
        grow = 8.0 * eps
        boxes = shapely.box(
            np.minimum(a[:, 0], b[:, 0]) - grow,
            np.minimum(a[:, 1], b[:, 1]) - grow,
            np.maximum(a[:, 0], b[:, 0]) + grow,
            np.maximum(a[:, 1], b[:, 1]) + grow,
        )
        qi, oi = tree.query(boxes)
        for e, o in zip(qi.tolist(), oi.tolist()):
            near[e].append(o)

    adj: dict[int, list[tuple[int, float]]] = {}
    kept: list[tuple[int, int]] = []
    cl = coords.tolist()
    for e, (i, j) in enumerate(pairs.tolist()):
        sub = sorted(near[e])
        if _segment_free_xy(
            (cl[i][0], cl[i][1]),
            (cl[j][0], cl[j][1]),
            bounds,
            [polys[k] for k in sub],
            [bboxes[k] for k in sub],
            eps,
        ):
            w = math.hypot(cl[j][0] - cl[i][0], cl[j][1] - cl[i][1])
            adj.setdefault(i, []).append((j, w))
            adj.setdefault(j, []).append((i, w))
            kept.append((i, j))
    build_time = time.perf_counter() - t0

    t1 = time.perf_counter()
    res = astar(adj, coords, s_id, g_id)
    query_time = time.perf_counter() - t1

    stats = {
        "mode": mode,
        "n_samples": int(n_samples),
        "n_nodes": int(n_nodes),
        "n_edges": len(kept),
        "n_candidates": int(len(pairs)),
        "radius": r,
        "gamma": gamma,
        "gamma_star": g_star,
        "gamma_factor": float(gamma_factor),
        "free_area": mu,
        "collision_checks": int(len(pairs)),
        "expanded": res.expanded,
        "pushes": res.pushes,
        "sample_time_s": t_sample,
        "build_time_s": build_time,
        "query_time_s": query_time,
        "eps": eps,
    }
    edges = np.asarray(kept, dtype=np.int64).reshape(-1, 2)
    if res.path is None:
        return PRMResult(math.inf, None, None, coords, edges, stats)
    return PRMResult(res.length, coords[res.path].copy(), list(res.path), coords, edges, stats)
