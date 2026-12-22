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
   one (the *prefix property*: the time-budget mode reaches the same samples
   as a fixed-size run with the same seed and ``n``).
2. **Roadmap vertices.** The samples plus the start ``s`` and goal ``g``
   (node ids ``n`` and ``n + 1``). ``N = n + 2`` is the vertex count used in
   the formulas below (it keeps ``log N > 0`` for any ``n >= 0``).
3. **Neighbours** (one ``scipy.spatial.cKDTree``), ``d = 2``, fixed-size
   mode (the budget mode inserts vertices one by one, see below):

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

Time budget (W3-C3; incremental since G4 decision 4)
----------------------------------------------------
With ``budget_s`` ONE roadmap is grown incrementally; no work is discarded.
Internally ``s`` and ``g`` are vertices ``0`` and ``1`` and the samples follow
in stream order (vertex ``v = 2 + i`` is sample ``i``). Samples are added in
batches (first ``n0 = n_samples`` or 100, then
``max(64, ceil(0.25 n))``); after a batch is drawn, one kd-tree on all
vertices gives every new vertex ``v`` its candidates *among the earlier
vertices* ``i < v``:

* ``mode="radius"``: every ``i < v`` within ``r_v = r(max(v + 1, 3))``,
  i.e. the radius for the vertex count at the moment ``v`` is inserted.
  Edges found earlier with a larger radius are **kept** (no pruning when
  ``r`` shrinks). This only adds edges: as ``r(N)`` is decreasing for
  ``N >= 3``, a roadmap with ``N`` vertices contains every edge of the
  fixed-size radius roadmap on the same ``N`` points (candidate set is a
  superset), so the K&F connection condition still holds and paths can only
  get shorter. The price is about twice the candidates of the fixed-size
  graph (``sum_v |B(x_v, r_v)|`` instead of ``N |B(r_N)| / 2``).
* ``mode="knn"``: the ``k(v + 1) = ceil(k_prm log(v + 1))`` nearest earlier
  vertices (all of them if ``v <= k``). This is the OMPL ``PRMstar`` rule; it
  is *not* the symmetrised fixed-size kNN graph (old vertices do not
  re-select new, nearer neighbours), so the two roadmaps differ.

The candidate edges of a batch are checked in chunks of whole vertices
(``>= _BUDGET_CHUNK = 1024`` pairs); the deadline is checked before every chunk and before
every new batch. When it passes, the roadmap keeps every vertex whose
candidates were all checked and every edge found; the rest of the batch
(drawn but not yet connected) is dropped. The adjacency and the union-find
are updated during growth, so only A* and the relabelling to the public ids
(samples ``0..n-1``, ``s = n``, ``g = n + 1``, edges sorted as in the fixed
mode) run after the deadline. The first batch always completes. The total
time is ``budget_s`` plus at most one chunk of edge checks, one
sampling/kd-tree step and the final A* query.

*Determinism invariant.* Vertex ``v``'s candidate set depends only on the
first ``v + 1`` vertices (the kd-tree answer is filtered to ``i < v``) and
the sample stream has the prefix property, so the roadmap is a function of
the seed and the ``n`` reached only, independent of the batch boundaries,
``n0`` and the timing (up to exact distance ties, probability zero). Hence
a budget run that reached ``n`` gives exactly the same roadmap, path and
``collision_checks`` as ``prm_star(instance, n0, rng_same_seed,
budget_s=<huge>, n_max=n)``. It differs from the fixed-size
``prm_star(instance, n, ...)`` (radius: a superset of its edges; knn: a
different graph); the samples (``coords``) are the same. With no discarded
work, ``collision_checks_total == collision_checks``.

PRM* is probabilistically complete and asymptotically optimal but cannot
certify infeasibility: ``length = inf`` only means "no path in this roadmap".
"""

from __future__ import annotations

import itertools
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

#: Candidate pairs per STRtree bulk query (fixed-size mode).
_CHUNK = 4096

#: Budget mode: minimum pairs per chunk between two deadline checks (smaller,
#: so the overshoot after the deadline stays at a few ms; no effect on the result).
_BUDGET_CHUNK = 1024

#: Default k-nearest constant: 2e > e (1 + 1/2) = 1.5e (Plan §4.5).
K_PRM_DEFAULT = 2.0 * math.e

#: Initial sample count of the time-budget mode when ``n_samples`` is not given.
_BUDGET_N0 = 100

#: Budget mode: each later batch adds ``max(_BATCH_MIN, ceil(_BATCH_GROWTH * n))`` samples.
_BATCH_MIN = 64
_BATCH_GROWTH = 0.25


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
    kept: list[tuple[int, int]] | np.ndarray  # (i, j) pairs; budget mode: (E, 2) array
    uf: UnionFind
    n_candidates: int
    collision_checks: int
    radius: float | None
    k: int | None
    sample_time_s: float = 0.0
    #: Node ids of ``s`` and ``g`` in ``coords`` / ``adj`` (fixed mode: ``n``, ``n + 1``).
    #: The budget mode builds with ``s = 0``, ``g = 1`` and relabels the output (:func:`_output_ids`).
    s_id: int = -1
    g_id: int = -1
    batches: int = 1
    exhausted: bool = False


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


def _free_pairs(coords: np.ndarray, cl: list, chunk: np.ndarray, obs: _Obstacles) -> list[tuple[int, int, float]]:
    """Kernel check of every pair in ``chunk`` (one kernel call each); the free ones with their length.

    ``cl`` is ``coords.tolist()`` (plain floats for the kernel). The STRtree
    bulk query narrows each check to the obstacles near the segment (module
    doc, step 4); the order of ``chunk`` is kept.
    """
    polys, bboxes, bounds, eps = obs.polys, obs.bboxes, obs.bounds, obs.eps
    grow = 8.0 * eps
    near: list[list[int]] = [[] for _ in range(len(chunk))]
    if obs.tree is not None and len(chunk):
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
    out: list[tuple[int, int, float]] = []
    for e, (i, j) in enumerate(chunk.tolist()):
        sub = sorted(near[e])
        if _segment_free_xy(
            (cl[i][0], cl[i][1]),
            (cl[j][0], cl[j][1]),
            bounds,
            [polys[q] for q in sub],
            [bboxes[q] for q in sub],
            eps,
        ):
            out.append((i, j, math.hypot(cl[j][0] - cl[i][0], cl[j][1] - cl[i][1])))
    return out


def _build(
    samples: np.ndarray,
    s: np.ndarray,
    g: np.ndarray,
    obs: _Obstacles,
    mode: str,
    gamma: float,
    k_prm: float,
) -> _Roadmap:
    """Fixed-size roadmap on ``samples + {s, g}`` (node ids: samples, then ``s``, ``g``)."""
    coords = np.vstack([samples.reshape(-1, 2), s, g])
    n_nodes = len(coords)
    pairs, r, k = _candidate_pairs(coords, mode, gamma, k_prm)

    adj: dict[int, list[tuple[int, float]]] = {}
    kept: list[tuple[int, int]] = []
    uf = UnionFind(n_nodes)
    cl = coords.tolist()
    for c0 in range(0, len(pairs), _CHUNK):
        for i, j, w in _free_pairs(coords, cl, pairs[c0 : c0 + _CHUNK], obs):
            adj.setdefault(i, []).append((j, w))
            adj.setdefault(j, []).append((i, w))
            kept.append((i, j))
            uf.union(i, j)
    n = len(samples)
    return _Roadmap(n, coords, adj, kept, uf, int(len(pairs)), int(len(pairs)), r, k, 0.0, n, n + 1)


def _vertex_radius(v: int, gamma: float) -> float:
    """Radius used when internal vertex ``v`` is inserted: ``r(max(v + 1, 3))``.

    ``r(N)`` is decreasing for ``N >= 3`` (``> e``), so with the clamp
    ``r_v >= r(N)`` for every final size ``N >= max(v + 1, 3)``.
    """
    return radius(max(v + 1, 3), gamma, 2)


def _new_vertex_pairs(
    coords: np.ndarray, lo: int, hi: int, mode: str, gamma: float, k_prm: float
) -> list[np.ndarray]:
    """Candidate earlier neighbours of each new internal vertex ``v`` in ``[lo, hi)``.

    Returns one sorted int array per ``v`` holding the ids ``i < v`` to test.
    radius: every ``i < v`` with ``|x_i - x_v| <= r_v`` (:func:`_vertex_radius`).
    knn: the ``k(v + 1)`` nearest ``i < v`` (all of them if ``v <= k``). The
    kd-tree holds ``coords[:hi]``; points after ``v`` are filtered out, so the
    answer for ``v`` does not depend on the batch boundaries (up to exact
    distance ties, which have probability zero).
    """
    pts = coords[lo:hi]
    tree = cKDTree(coords[:hi])
    out: list[np.ndarray] = []
    if mode == "radius":
        rs = np.array([_vertex_radius(v, gamma) for v in range(lo, hi)])
        nb = tree.query_ball_point(pts, r=rs)
        for v, lst in zip(range(lo, hi), nb):
            a = np.asarray(lst, dtype=np.int64)
            out.append(np.sort(a[a < v]))
        return out
    ks = [knn_k(v + 1, k_prm) if v >= 1 else 0 for v in range(lo, hi)]
    res: dict[int, np.ndarray] = {}
    todo: list[int] = []
    for v, k in zip(range(lo, hi), ks):
        if v <= k:
            res[v] = np.arange(v, dtype=np.int64)
        else:
            todo.append(v)
    m = 2 * max(ks) + 1 if ks else 1
    while todo:
        mq = min(m, hi)
        _, idx = tree.query(coords[todo], k=mq)
        idx = np.asarray(idx, dtype=np.int64).reshape(len(todo), mq)
        nxt: list[int] = []
        for row, v in zip(idx, todo):
            k = ks[v - lo]
            earlier = row[row < v][:k]  # sorted by distance
            if len(earlier) == k or mq >= hi:
                res[v] = np.sort(earlier)
            else:
                nxt.append(v)
        todo, m = nxt, 2 * m
    return [res[v] for v in range(lo, hi)]


def _grow(
    sampler: _FreeSampler,
    s: np.ndarray,
    g: np.ndarray,
    obs: _Obstacles,
    mode: str,
    gamma: float,
    k_prm: float,
    n0: int,
    n_max: int | None,
    deadline: float,
) -> _Roadmap:
    """Budget mode: grow ONE roadmap batch by batch until ``deadline`` or ``n_max`` (module doc).

    Internal ids: ``s = 0``, ``g = 1``, then the samples in stream order. The
    adjacency and the union-find are updated as edges are found, so only A*
    and the relabelling run after the deadline.
    """
    coords = np.vstack([s, g]).reshape(2, 2)
    adj: dict[int, list[tuple[int, float]]] = {}
    kept_parts: list[np.ndarray] = []  # free pairs per chunk (array: cheap to finish after the deadline)
    uf = UnionFind(0)
    n_cand = 0
    batches = 0
    t_sample = 0.0
    exhausted = False
    while True:
        n = len(coords) - 2  # samples in the roadmap
        if n_max is not None and n >= n_max:
            break
        first = batches == 0
        if not first and time.perf_counter() > deadline:
            exhausted = True
            break
        size = n0 if first else max(_BATCH_MIN, math.ceil(_BATCH_GROWTH * n))
        if n_max is not None:
            size = min(size, n_max - n)
        ts = time.perf_counter()
        new = sampler.take(n + size)[n:]
        t_sample += time.perf_counter() - ts
        lo = 0 if first else len(coords)
        all_c = np.vstack([coords, new])
        hi = len(all_c)
        per_v = _new_vertex_pairs(all_c, lo, hi, mode, gamma, k_prm)
        cl = all_c.tolist()
        done = lo  # vertices [0, done) are fully connected
        while done < hi:
            # A chunk holds whole vertices (>= _BUDGET_CHUNK pairs, or the rest of the batch).
            parts: list[np.ndarray] = []
            cnt = 0
            w = done
            while w < hi and cnt < _BUDGET_CHUNK:
                nb = per_v[w - lo]
                if len(nb):
                    parts.append(np.column_stack([nb, np.full(len(nb), w, dtype=np.int64)]))
                    cnt += len(nb)
                w += 1
            if not first and time.perf_counter() > deadline:
                exhausted = True
                break
            uf.grow(w)
            if parts:
                chunk = np.concatenate(parts)
                n_cand += len(chunk)
                free = _free_pairs(all_c, cl, chunk, obs)
                for i, j, wgt in free:
                    adj.setdefault(i, []).append((j, wgt))
                    adj.setdefault(j, []).append((i, wgt))
                    uf.union(i, j)
                if free:
                    kept_parts.append(np.array([(i, j) for i, j, _ in free], dtype=np.int64))
            done = w
        coords = all_c[:done]
        if done > lo:
            batches += 1
        if exhausted:
            break
    uf.grow(len(coords))
    kept = np.concatenate(kept_parts) if kept_parts else np.empty((0, 2), dtype=np.int64)
    n_nodes = len(coords)
    r = _vertex_radius(n_nodes - 1, gamma) if mode == "radius" else None
    k = knn_k(n_nodes, k_prm) if mode == "knn" else None
    return _Roadmap(n_nodes - 2, coords, adj, kept, uf, n_cand, n_cand, r, k, t_sample, 0, 1, batches, exhausted)


def _output_ids(rm: _Roadmap, node_path: list[int] | None):
    """``(coords, edges, node_path)`` in the public numbering: samples ``0..n-1``, then ``s``, ``g``.

    Identity for the fixed mode. For the budget mode (internal ``s = 0``,
    ``g = 1``) internal id ``i >= 2`` becomes ``i - 2``; edges are stored
    ``i < j`` and sorted lexicographically (the fixed mode's order).
    """
    if isinstance(rm.kept, np.ndarray):
        edges = rm.kept.reshape(-1, 2)
    else:
        edges = np.fromiter(itertools.chain.from_iterable(rm.kept), dtype=np.int64, count=2 * len(rm.kept))
        edges = edges.reshape(-1, 2)
    if rm.s_id == len(rm.coords) - 2:
        return rm.coords, edges, node_path
    n = rm.n_samples
    coords = np.vstack([rm.coords[2:], rm.coords[:2]])
    if len(edges):
        e = np.where(edges >= 2, edges - 2, edges + n)
        m = n + 2
        key = np.minimum(e[:, 0], e[:, 1]) * m + np.maximum(e[:, 0], e[:, 1])
        key.sort()  # lexicographic (i, j) order via one int64 key
        edges = np.column_stack([key // m, key % m])
    if node_path is not None:
        node_path = [i - 2 if i >= 2 else i + n for i in node_path]
    return coords, edges, node_path


# --------------------------------------------------------------------------- #
# Public entry point
# --------------------------------------------------------------------------- #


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
    (required). Time-budget mode: ``budget_s`` seconds, one roadmap grown
    incrementally from ``n0 = n_samples`` (default 100) samples, optionally
    capped at ``n_max`` samples; see the module doc.

    ``stats`` keys: ``mode``, ``n_samples`` (of the returned roadmap, i.e. the
    ``n`` reached in budget mode), ``n_nodes``, ``n_edges``, ``n_candidates``,
    ``radius`` (radius mode, else ``None``), ``k`` and ``k_prm`` (knn mode,
    else ``None``), ``gamma``, ``gamma_star``, ``gamma_factor``,
    ``free_area``, ``collision_checks`` (kernel calls for the returned
    roadmap = ``n_candidates``; budget mode: ``radius`` / ``k`` are the
    values for the last inserted vertex, i.e. ``r(N)`` / ``k(N)``), ``n_components``, ``st_connected``, ``expanded`` and ``pushes``
    (A*; 0 when skipped by the union-find test), ``sample_time_s``,
    ``build_time_s`` (from the start to the end of the roadmap build, all
    batches included in budget mode), ``query_time_s`` (union-find test +
    A*), ``total_time_s``, ``eps``, ``budget_s``, ``rounds`` (fixed mode: 1;
    budget mode: batches that added at least one vertex),
    ``budget_exhausted`` (the budget ended the growth, rather than ``n_max``),
    ``collision_checks_total`` (all kernel calls; equal to
    ``collision_checks`` since no work is discarded, kept for the CSVs).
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
    else:
        if not budget_s > 0:
            raise ValueError(f"budget_s must be positive, got {budget_s}")
        n0 = _BUDGET_N0 if n_samples is None else int(n_samples)
        if n0 < 1:
            raise ValueError("n_samples (initial size) must be >= 1 in budget mode")
        if n_max is not None and n_max < n0:
            raise ValueError(f"n_max={n_max} is below the initial size {n0}")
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

    if deadline is None:
        ts = time.perf_counter()
        samples = sampler.take(int(n_samples))
        t_sample = time.perf_counter() - ts
        best = _build(samples, s, g, obs, mode, gamma, k_prm)
        best.sample_time_s = t_sample
    else:
        best = _grow(sampler, s, g, obs, mode, gamma, k_prm, n0, n_max, deadline)
    build_time = time.perf_counter() - t0

    t1 = time.perf_counter()
    n_nodes = len(best.coords)
    s_id, g_id = best.s_id, best.g_id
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
        "rounds": best.batches,
        "budget_exhausted": bool(best.exhausted),
        "collision_checks_total": best.collision_checks,
    }
    found = res is not None and res.path is not None
    coords, edges, node_path = _output_ids(best, list(res.path) if found else None)
    if not found:
        return PRMResult(math.inf, None, None, coords, edges, stats)
    return PRMResult(res.length, coords[node_path].copy(), node_path, coords, edges, stats)
