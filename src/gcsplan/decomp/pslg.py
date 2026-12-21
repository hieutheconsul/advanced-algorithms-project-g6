"""Instance -> planar straight-line graph (PSLG) for ``triangle`` (W2-B1).

The PSLG holds

* ``vertices`` ``(N, 2)`` float64: the four corners of the bounds box and
  every obstacle vertex, with coincident points (closer than ``eps``) merged;
* ``segments`` ``(S, 2)`` int32: the box edges and every obstacle edge, split
  at any PSLG vertex lying on them (T-junctions where obstacles touch each
  other or the box) and de-duplicated, so overlapping collinear edges become
  one segment;
* ``holes`` ``(m, 2)`` float64: one point strictly inside each obstacle, from
  ``shapely.Polygon.representative_point()`` (never the centroid, which can
  fall outside a non-convex obstacle).

Two mapping arrays are kept next to the triangle keys (strip them with
:func:`triangle_input` before calling ``triangle``, which rejects unknown
keys):

* ``vertex_source`` ``(N, 2)`` int64: row ``(obstacle_id, vertex_id)`` for an
  obstacle vertex, ``(-1, corner)`` for a box corner (corner 0..3 = CCW from
  ``(xmin, ymin)``). A vertex shared by several obstacles keeps the first
  source (box corners first, then obstacle order).
* ``segment_source`` ``(S,)`` int64: the obstacle id the segment came from, or
  ``-1`` for the box boundary (first source wins for shared segments).
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from ..geometry import Instance, eps_for
from ..geometry.predicates import on_segment

BOUNDARY = -1  #: ``vertex_source`` / ``segment_source`` id of the box boundary

_TRIANGLE_KEYS = ("vertices", "segments", "holes")


def _merge_points(points: np.ndarray, eps: float) -> tuple[np.ndarray, np.ndarray]:
    """Merge points closer than ``eps``. Returns ``(unique_points, label)``.

    ``label[i]`` is the index in ``unique_points`` of input point ``i``; the
    first occurrence of each cluster is the representative (deterministic).
    """
    n = len(points)
    parent = np.arange(n)

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    if n > 1:
        for i, j in sorted(cKDTree(points).query_pairs(eps)):
            ri, rj = find(i), find(j)
            if ri != rj:
                parent[max(ri, rj)] = min(ri, rj)
    roots = np.array([find(i) for i in range(n)], dtype=np.int64)
    keep = np.flatnonzero(roots == np.arange(n))
    remap = np.full(n, -1, dtype=np.int64)
    remap[keep] = np.arange(len(keep))
    return points[keep], remap[roots]


def _split_segment(a: int, b: int, verts: np.ndarray, tree: cKDTree, eps: float) -> list[tuple[int, int]]:
    """Split segment ``(a, b)`` at every vertex lying on it (within ``eps``)."""
    pa, pb = verts[a], verts[b]
    d = pb - pa
    length = float(np.hypot(*d))
    mid = 0.5 * (pa + pb)
    cand = tree.query_ball_point(mid, 0.5 * length + eps)
    inner: list[tuple[float, int]] = []
    for c in cand:
        # merged vertices are > eps apart, so a hit other than a/b is strictly inside
        if c == a or c == b or not on_segment(verts[c], pa, pb, eps):
            continue
        inner.append((float(np.dot(verts[c] - pa, d)), c))
    chain = [a] + [c for _, c in sorted(inner)] + [b]
    return list(zip(chain[:-1], chain[1:]))


def instance_to_pslg(inst: Instance, eps: float | None = None) -> dict:
    """Build the PSLG dict for ``triangle`` (plus mapping arrays, see module doc)."""
    if eps is None:
        eps = eps_for(inst)
    xmin, ymin, xmax, ymax = inst.bounds
    corners = np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]], dtype=np.float64)
    obs_pts, obs_idx = inst.all_vertices()
    raw = np.concatenate([corners, obs_pts], axis=0)
    raw_src = np.concatenate(
        [np.column_stack([np.full(4, BOUNDARY), np.arange(4)]).astype(np.int64), obs_idx], axis=0
    )
    verts, label = _merge_points(raw, eps)
    # first source of every merged vertex (labels are assigned in input order)
    vsrc = np.empty((len(verts), 2), dtype=np.int64)
    seen = np.zeros(len(verts), dtype=bool)
    for i, lab in enumerate(label):
        if not seen[lab]:
            vsrc[lab] = raw_src[i]
            seen[lab] = True

    # raw edges (index into raw), with their source id
    raw_edges: list[tuple[int, int, int]] = [(k, (k + 1) % 4, BOUNDARY) for k in range(4)]
    off = 4
    for oid, poly in enumerate(inst.obstacles):
        k = len(poly)
        raw_edges += [(off + i, off + (i + 1) % k, oid) for i in range(k)]
        off += k

    tree = cKDTree(verts)
    seg_index: dict[tuple[int, int], int] = {}
    segs: list[tuple[int, int]] = []
    ssrc: list[int] = []
    for ra, rb, src in raw_edges:
        a, b = int(label[ra]), int(label[rb])
        if a == b:
            continue
        for u, v in _split_segment(a, b, verts, tree, eps):
            key = (u, v) if u < v else (v, u)
            if key not in seg_index:
                seg_index[key] = len(segs)
                segs.append(key)
                ssrc.append(src)

    holes = np.array(
        [[p.x, p.y] for p in (o.to_shapely().representative_point() for o in inst.obstacles)],
        dtype=np.float64,
    ).reshape(-1, 2)

    return {
        "vertices": verts,
        "segments": np.array(segs, dtype=np.int32).reshape(-1, 2),
        "holes": holes,
        "vertex_source": vsrc,
        "segment_source": np.array(ssrc, dtype=np.int64),
    }


def triangle_input(pslg: dict) -> dict:
    """Only the keys ``triangle.triangulate`` accepts; ``holes`` dropped when empty
    (``triangle`` crashes on an empty hole array)."""
    out = {k: pslg[k] for k in _TRIANGLE_KEYS if k in pslg}
    if "holes" in out and len(out["holes"]) == 0:
        del out["holes"]
    return out
