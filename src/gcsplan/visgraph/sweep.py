"""Lee's rotational-sweep visibility graph, O(n^2 log n) (W3-A1, W3-A2, W3-A4).

Output contract: :func:`build_visgraph_sweep` returns a
:class:`~gcsplan.visgraph.naive.VisGraph` with the **same** nodes, labels and
edge set as :func:`~gcsplan.visgraph.naive.build_visgraph_naive` (checked
on 200+ maps by ``tests/visgraph/test_sweep_vs_naive.py``). The naive graph
is the oracle: an edge exists iff
:func:`~gcsplan.geometry.visibility.segment_is_free` accepts the segment,
including the **slit rule** (no sliding along an edge shared by two
touching obstacles or flush with the bounds box).

Algorithm (de Berg et al., ch. 15, ``VisibleVertices``), per node ``p``
-----------------------------------------------------------------------
1. Sort the other nodes by ``atan2`` angle around ``p``, ties by distance.
   Consecutive nodes that are collinear with ``p`` (``orient(.., eps) == 0``,
   same direction) form one *event group* (they lie on one ray).
2. Start the ray at ``alpha0``, the middle of the largest angular gap (no
   node lies on it). The *status* holds the obstacle edges that properly
   cross the current ray, ordered by the distance from ``p`` along the ray.
   It is a ``sortedcontainers.SortedList`` of edge objects whose ``<``
   evaluates the hit distance at the **current** ray angle (W3 pitfall: a
   static key would break the order). The current angle is always strictly
   between two event groups (the middle of the gap), where no two status
   edges tie (edges never cross; identical shared edges tie and are ordered
   by id), so the list order is valid there.
3. For each event group (in angular order):

   a. **Decide visibility** of each member ``w`` (only for ``w`` with a
      larger node index than ``p``; the pair is decided once). The status
      still holds the order valid just before this ray. Let ``e`` be the
      first status edge not incident to ``w`` (de Berg: "the leftmost edge").

      * If ``e`` (or one of the next two such edges) *properly* crosses
        ``pw`` with the kernel's exact eps criterion (both endpoints of each
        segment strictly on opposite sides of the other), ``w`` is not
        visible. This is exact: the kernel rejects any segment with a proper
        crossing.
      * **w_{i-1} rule** (collinear vertices on one ray, de Berg's rule):
        an edge that blocked an earlier (nearer) member of the same group is
        tried next; if it properly crosses ``pw``, ``w`` is blocked as well.
      * Otherwise ``w`` is a *visible candidate*. In the generic case
        (singleton group, no other node within ``eps`` of ``pw``, and the
        nearest edge hits the ray farther than ``|pw| + 2 eps``) nothing but
        the obstacles of ``p`` and ``w`` themselves can touch ``pw``, so the
        kernel is run **only on those one or two polygons** plus the bounds:
        this is the local test at ``p`` / ``w`` (does ``pw`` enter the
        polygon there?) and the **same-polygon diagonal test** (the
        kernel splits ``pw`` at its contact points and tests the midpoints).
      * **Kernel fallback** (full ``segment_is_free`` on all obstacles) in
        the degenerate cases only: a collinear event group of size > 1 that
        is not settled by the rules above, another node within ``eps`` of
        ``pw``, a status edge reaching ``pw`` within ``2 eps`` without a
        proper crossing (T-junctions, grazing), or a restricted check that
        found ``pw`` sliding along an obstacle edge or the box boundary
        (the **slit rule** needs every obstacle to probe both sides).

   b. **Update the status**: delete the edges that end at the group (their
      other endpoint is clockwise), then move the ray to the next gap and
      insert the edges that start there (other endpoint counter-clockwise).
      Edges collinear with the ray (endpoint sides within ``eps``) are never
      in the status; their endpoints are collinear event nodes and trigger
      the fallback above.

A *degenerate source* ``p`` (``p`` within ``2 eps`` of an obstacle edge not
incident to it: a T-junction, a vertex shared by two touching obstacles, or
``s``/``g`` on an obstacle boundary) has an ill-defined angular order
(half of its rays start on an edge), so its whole row uses the kernel.

Complexity: the sort and the status operations cost ``O(n log n)`` per
``p``; the restricted check costs ``O(k_p + k_w)`` per visible candidate
(polygon sizes). For generic input (no three nodes collinear, no touching)
the total is ``O(n^2 log n)`` up to the polygon-size factor of the local
test. Degenerate input (mazes, touching obstacles) falls back to the
``O(h)``-per-pair kernel only for the affected pairs; ``stats`` counts how
many pairs took each path (``n_fast_blocked``, ``n_restricted``,
``n_kernel``, ``n_degenerate_sources``).

Pruning (W3-A4, off by default): ``prune="supporting"`` keeps only edges
whose obstacle endpoints are convex and at which the edge's line is
tangent (both polygon neighbours on the same closed side). Edges at ``s``
and ``g`` are never dropped for that endpoint. Shortest paths only bend at
convex vertices with tangent supporting lines, so ``L*`` is unchanged.
"""

from __future__ import annotations

import math
import time
from typing import Any, Hashable

import numpy as np
from sortedcontainers import SortedList

from ..geometry.eps import eps_for
from ..geometry.predicates import _orient_xy, polygon_vertices
from ..geometry.visibility import _crosses_interior_xy, _poly_bbox, _segment_free_xy, segment_in_bounds
from .naive import VisGraph

__all__ = ["build_visgraph_sweep", "PRUNE_MODES"]

PRUNE_MODES = (None, "supporting")
_TWO_PI = 2.0 * math.pi


class _Ray:
    """Shared, mutable sweep state: the source ``p`` and the current ray direction."""

    __slots__ = ("px", "py", "dx", "dy", "ver")

    def __init__(self, px: float, py: float) -> None:
        self.px, self.py = px, py
        self.dx, self.dy = 1.0, 0.0
        self.ver = 0

    def set_angle(self, a: float) -> None:
        self.dx, self.dy = math.cos(a), math.sin(a)
        self.ver += 1


class _StatusEdge:
    """Obstacle edge in the status; ``<`` compares hit distances on the *current* ray."""

    __slots__ = ("eid", "u", "v", "ax", "ay", "bx", "by", "ray", "_ver", "_d")

    def __init__(self, eid: int, u: int, v: int, a, b, ray: _Ray) -> None:
        self.eid, self.u, self.v = eid, u, v
        self.ax, self.ay = a
        self.bx, self.by = b
        self.ray = ray
        self._ver = -1
        self._d = 0.0

    def dist(self) -> float:
        r = self.ray
        if self._ver != r.ver:
            ex, ey = self.bx - self.ax, self.by - self.ay
            den = r.dx * ey - r.dy * ex
            if den == 0.0:  # parallel to the ray: cannot happen for a status edge
                self._d = math.inf
            else:
                self._d = ((self.ax - r.px) * ey - (self.ay - r.py) * ex) / den
            self._ver = r.ver
        return self._d

    def __lt__(self, other: "_StatusEdge") -> bool:
        a, b = self.dist(), other.dist()
        return a < b or (a == b and self.eid < other.eid)


def _proper_cross(px, py, wx, wy, ax, ay, bx, by, eps) -> bool:
    """Kernel's proper-crossing criterion (``_crosses_interior_xy`` step 1)."""
    o1 = _orient_xy(px, py, wx, wy, ax, ay, eps)
    o2 = _orient_xy(px, py, wx, wy, bx, by, eps)
    if o1 * o2 >= 0:
        return False
    o3 = _orient_xy(ax, ay, bx, by, px, py, eps)
    o4 = _orient_xy(ax, ay, bx, by, wx, wy, eps)
    return o3 * o4 < 0


def build_visgraph_sweep(instance: Any, eps: float | None = None, prune: str | None = None) -> VisGraph:
    """Visibility graph by Lee's rotational sweep (see module docstring).

    Same nodes/labels/edges as :func:`build_visgraph_naive` (with
    ``prune=None``). ``prune="supporting"`` drops non-tangent edges (W3-A4).
    """
    if prune not in PRUNE_MODES:
        raise ValueError(f"prune must be one of {PRUNE_MODES}, got {prune!r}")
    if eps is None:
        eps = eps_for(instance)
    t0 = time.perf_counter()

    pts, idx = instance.all_vertices()
    coords = np.vstack([pts, instance.start[None, :], instance.goal[None, :]])
    labels: list[Hashable] = [(int(o), int(v)) for o, v in idx] + ["s", "g"]
    n = len(labels)
    nv = n - 2
    polys = [polygon_vertices(o) for o in instance.obstacles]
    bboxes = [_poly_bbox(v) for v in polys]
    bounds = tuple(float(b) for b in instance.bounds)
    xy = [(float(x), float(y)) for x, y in coords]

    # node -> obstacle, obstacle edges (u, v) by node index, node -> incident edge ids
    owner = [int(o) for o, _ in idx] + [-1, -1]
    edges: list[tuple[int, int]] = []
    inc: list[list[int]] = [[] for _ in range(n)]
    nbrs: list[tuple[int, int] | None] = [None] * n
    base = 0
    for verts in polys:
        k = len(verts)
        for j in range(k):
            u, v = base + j, base + (j + 1) % k
            inc[u].append(len(edges))
            inc[v].append(len(edges))
            edges.append((u, v))
            nbrs[u] = (base + (j - 1) % k, v)
        base += k
    m = len(edges)
    E_a = coords[[u for u, _ in edges]] if m else np.empty((0, 2))
    E_b = coords[[v for _, v in edges]] if m else np.empty((0, 2))
    E_ab = E_b - E_a
    E_l2 = np.maximum((E_ab**2).sum(axis=1), 1e-300) if m else np.empty(0)
    E_len = np.sqrt(E_l2) if m else np.empty(0)
    edge_xy = [(xy[u], xy[v]) for u, v in edges]

    def kernel(i: int, j: int) -> bool:
        return _segment_free_xy(xy[i], xy[j], bounds, polys, bboxes, eps)

    def restricted(i: int, j: int) -> bool | None:
        """Kernel on the obstacles of ``i`` and ``j`` only; ``None`` = needs the full kernel."""
        p, q = xy[i], xy[j]
        if not segment_in_bounds(p, q, bounds, eps):
            return False
        overlaps: list[tuple[float, float]] = []
        for o in {owner[i], owner[j]}:
            if o >= 0 and _crosses_interior_xy(p[0], p[1], q[0], q[1], polys[o], eps, bboxes[o], overlaps):
                return False
        if overlaps:
            return None  # slides along an edge: slit rule needs all obstacles
        xmin, ymin, xmax, ymax = bounds
        (px, py), (qx, qy) = p, q
        if (
            (abs(px - xmin) <= eps and abs(qx - xmin) <= eps)
            or (abs(px - xmax) <= eps and abs(qx - xmax) <= eps)
            or (abs(py - ymin) <= eps and abs(qy - ymin) <= eps)
            or (abs(py - ymax) <= eps and abs(qy - ymax) <= eps)
        ):
            return None  # runs along the box boundary: slit rule
        return True

    adj: dict[int, list[tuple[int, float]]] = {i: [] for i in range(n)}
    cnt = {"n_fast_blocked": 0, "n_restricted": 0, "n_kernel": 0, "n_degenerate_sources": 0}

    def add_edge(i: int, j: int) -> None:
        w = math.hypot(xy[j][0] - xy[i][0], xy[j][1] - xy[i][1])
        adj[i].append((j, w))
        adj[j].append((i, w))

    all_idx = np.arange(n)
    for i in range(n - 1):  # the last node has no larger partner
        px, py = xy[i]
        others = all_idx[all_idx != i]
        rel = coords[others] - coords[i]
        dist = np.hypot(rel[:, 0], rel[:, 1])

        # --- degenerate source? (p on / near a non-incident edge) --------- #
        degenerate = bool(dist.min() <= 2.0 * eps) if len(dist) else False
        if not degenerate and m:
            t = np.clip(((coords[i] - E_a) * E_ab).sum(axis=1) / E_l2, 0.0, 1.0)
            dd = np.hypot(E_a[:, 0] + t * E_ab[:, 0] - px, E_a[:, 1] + t * E_ab[:, 1] - py)
            if inc[i]:
                dd[inc[i]] = np.inf
            degenerate = bool(dd.min() <= 2.0 * eps)
        if degenerate:
            cnt["n_degenerate_sources"] += 1
            for j in range(i + 1, n):
                cnt["n_kernel"] += 1
                if kernel(i, j):
                    add_edge(i, j)
            continue

        # --- angular order, start gap, event groups ----------------------- #
        ang = np.arctan2(rel[:, 1], rel[:, 0])
        order = np.lexsort((dist, ang))
        ang_s = ang[order]
        gaps = np.diff(np.append(ang_s, ang_s[0] + _TWO_PI))
        g0 = int(np.argmax(gaps))
        alpha0 = float(ang_s[g0] + 0.5 * gaps[g0])
        start = (g0 + 1) % len(order)
        seq = [int(others[k]) for k in np.roll(order, -start)]
        ang_u = np.roll(ang_s, -start)
        ang_u = np.where(ang_u < alpha0, ang_u + _TWO_PI, ang_u).tolist()
        dmin = float(dist.min())
        ang_tol = 4.0 * eps / dmin + 1e-12
        if ang_tol > 0.25 * float(gaps[g0]):
            ang_tol = math.inf  # pathological: every singleton goes to the kernel

        groups: list[list[int]] = []  # positions in seq
        for pos, w in enumerate(seq):
            if groups:
                q = seq[groups[-1][-1]]
                qx, qy = xy[q]
                wx, wy = xy[w]
                if (
                    _orient_xy(px, py, qx, qy, wx, wy, eps) == 0
                    and (qx - px) * (wx - px) + (qy - py) * (wy - py) > 0.0
                ):
                    groups[-1].append(pos)
                    continue
            groups.append([pos])

        # --- initial status: edges crossing the ray at alpha0 ------------- #
        ray = _Ray(px, py)
        ray.set_angle(alpha0)
        objs: dict[int, _StatusEdge] = {}
        side = np.zeros(m, dtype=np.int8)  # +1: (u -> v) is CCW around p, -1: CW, 0: radial / incident
        if m:
            ra = E_a - coords[i]
            rb = E_b - coords[i]
            cr = ra[:, 0] * rb[:, 1] - ra[:, 1] * rb[:, 0]
            thr = eps * E_len
            side = np.where(cr > thr, 1, np.where(cr < -thr, -1, 0)).astype(np.int8)
            if inc[i]:
                side[inc[i]] = 0
            d0x, d0y = ray.dx, ray.dy
            s_a = ra[:, 0] * d0y - ra[:, 1] * d0x  # cross(ra, d0)
            s_b = d0x * rb[:, 1] - d0y * rb[:, 0]  # cross(d0, rb)
            # CCW edge u->v contains alpha0 iff cross(ra, d0) > 0 and cross(d0, rb) > 0 (and vice versa)
            init = np.nonzero(((side == 1) & (s_a > 0) & (s_b > 0)) | ((side == -1) & (s_a < 0) & (s_b < 0)))[0]
        else:
            init = np.empty(0, dtype=np.int64)
        status = SortedList()
        for eid in init.tolist():
            u, v = edges[eid]
            ob = _StatusEdge(eid, u, v, edge_xy[eid][0], edge_xy[eid][1], ray)
            objs[eid] = ob
            status.add(ob)

        # --- sweep ---------------------------------------------------------- #
        ng = len(groups)
        for gk, grp in enumerate(groups):
            members = [seq[pos] for pos in grp]
            single = len(grp) == 1
            blockers: list[_StatusEdge] = []  # edges that blocked nearer members (w_{i-1} rule)
            for gpos, w in zip(grp, members):
                wx, wy = xy[w]
                need = w > i
                if not need and single:
                    continue
                # first up to 3 status edges not incident to w
                cand: list[_StatusEdge] = []
                for ob in status:
                    if ob.u == w or ob.v == w:
                        continue
                    cand.append(ob)
                    if len(cand) == 3:
                        break
                blocked = None
                for ob in cand:
                    if _proper_cross(px, py, wx, wy, ob.ax, ob.ay, ob.bx, ob.by, eps):
                        blocked = ob
                        break
                if blocked is None:
                    for ob in blockers:
                        if _proper_cross(px, py, wx, wy, ob.ax, ob.ay, ob.bx, ob.by, eps):
                            blocked = ob
                            break
                if blocked is not None:
                    if blocked not in blockers:
                        blockers.append(blocked)
                    if need:
                        cnt["n_fast_blocked"] += 1
                    continue
                if not need:
                    continue
                # visible candidate: generic -> restricted check, else kernel
                use_kernel = not single
                if not use_kernel and cand:
                    lw = math.hypot(wx - px, wy - py)
                    e = cand[0]
                    ex, ey = e.bx - e.ax, e.by - e.ay
                    den = (wx - px) * ey - (wy - py) * ex
                    if den == 0.0:
                        use_kernel = True
                    else:
                        th = ((e.ax - px) * ey - (e.ay - py) * ex) / den  # hit = p + th (w - p)
                        if th * lw <= lw + 2.0 * eps:
                            use_kernel = True
                if not use_kernel and ang_tol > 0.0:
                    # another node within eps of pw (not on the same exact ray)?
                    a_w = ang_u[gpos]
                    lw2 = (wx - px) ** 2 + (wy - py) ** 2
                    for step in (-1, 1):
                        k = gpos + step
                        while 0 <= k < len(seq) and abs(ang_u[k] - a_w) <= ang_tol:
                            ux, uy = xy[seq[k]]
                            if _orient_xy(px, py, wx, wy, ux, uy, eps) == 0:
                                tproj = ((ux - px) * (wx - px) + (uy - py) * (wy - py)) / lw2
                                if -eps <= tproj * math.sqrt(lw2) <= math.sqrt(lw2) + eps:
                                    use_kernel = True
                                    break
                            k += step
                        if use_kernel:
                            break
                if not use_kernel:
                    r = restricted(i, w)
                    if r is None:
                        use_kernel = True
                    else:
                        cnt["n_restricted"] += 1
                        if r:
                            add_edge(i, w)
                if use_kernel:
                    cnt["n_kernel"] += 1
                    if kernel(i, w):
                        add_edge(i, w)

            # status update: removals at the old ray, insertions at the next gap
            rem: set[int] = set()
            ins: set[int] = set()
            for w in members:
                for eid in inc[w]:
                    sd = side[eid]
                    if sd == 0:
                        continue
                    u, v = edges[eid]
                    # sd = +1: u -> v CCW, so the edge starts at u, ends at v
                    starts_here = (w == u) == (sd == 1)
                    (ins if starts_here else rem).add(eid)
            both = rem & ins
            for eid in rem - both:
                ob = objs.pop(eid, None)
                if ob is None:
                    continue
                try:
                    status.remove(ob)
                except ValueError:  # order drifted (should not happen): linear removal
                    for kk, x in enumerate(status):
                        if x is ob:
                            del status[kk]
                            break
            nxt = ang_u[groups[gk + 1][0]] if gk + 1 < ng else alpha0 + _TWO_PI
            ray.set_angle(0.5 * (ang_u[grp[-1]] + nxt))
            for eid in ins - both:
                if eid in objs:
                    continue
                u, v = edges[eid]
                ob = _StatusEdge(eid, u, v, edge_xy[eid][0], edge_xy[eid][1], ray)
                objs[eid] = ob
                status.add(ob)

    if prune == "supporting":
        n_before = sum(len(v) for v in adj.values()) // 2
        adj = _prune_supporting(adj, xy, nbrs, nv, eps)
        cnt["n_pruned"] = n_before - sum(len(v) for v in adj.values()) // 2

    stats = {
        "n_nodes": n,
        "n_edges": sum(len(v) for v in adj.values()) // 2,
        "build_time_s": time.perf_counter() - t0,
        "eps": eps,
        "method": "sweep",
        "prune": prune,
        **cnt,
    }
    return VisGraph(coords=coords, labels=labels, adj=adj, s=n - 2, g=n - 1, stats=stats)


def _prune_supporting(adj, xy, nbrs, nv, eps):
    """Keep edges whose obstacle endpoints are convex and tangent (W3-A4)."""

    def ok(v: int, other: int) -> bool:
        if v >= nv:  # s or g
            return True
        a, b = nbrs[v]
        (ax, ay), (vx, vy), (bx, by) = xy[a], xy[v], xy[b]
        if _orient_xy(ax, ay, vx, vy, bx, by, eps) < 0:  # reflex (polygons are CCW)
            return False
        ox, oy = xy[other]
        sa = _orient_xy(ox, oy, vx, vy, ax, ay, eps)
        sb = _orient_xy(ox, oy, vx, vy, bx, by, eps)
        return sa * sb >= 0

    new: dict[int, list[tuple[int, float]]] = {i: [] for i in adj}
    for i, nb in adj.items():
        for j, w in nb:
            if i < j and ok(i, j) and ok(j, i):
                new[i].append((j, w))
                new[j].append((i, w))
    return new
