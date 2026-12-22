"""Region adjacency graph (W2-B4).

Two builders:

* :func:`adjacency_by_vertex_ids` for **exact partitions whose regions share
  whole edges** (CDT, Hertel-Mehlhorn): every region edge is keyed by its
  sorted global vertex-index pair; two regions with the same key are adjacent
  and the edge itself is the shared facet. O(total vertices).
* :func:`adjacency_by_geometry`, the generic fallback for partitions with
  T-junctions (trapezoids) and overlapping covers (boxes, W4-B5): candidate
  pairs from a shapely ``STRtree`` bbox query, then
  :meth:`ConvexRegion.intersection_with`.

Corner-touch rule (default): regions that meet in a single point are **not**
adjacent, because a GCS edge through a point forces the path through that
point. Pass ``include_point_contacts=True`` to keep them.
"""

from __future__ import annotations

from collections import defaultdict
from typing import Sequence

import numpy as np
import shapely

from .region import AdjEdge, ConvexRegion


def adjacency_by_vertex_ids(regions: Sequence[ConvexRegion], vertices: np.ndarray | None = None) -> list[AdjEdge]:
    """Adjacency of an edge-to-edge partition by hashing sorted vertex-id pairs.

    Every region must carry ``vertex_ids``. ``vertices`` (global coordinates,
    optional) is used for the facet segment; otherwise the region's own
    coordinates are used. Raises ``ValueError`` if an edge key is shared by
    more than two regions (not a valid planar partition).
    """
    owners: dict[tuple[int, int], list[int]] = defaultdict(list)
    for r, reg in enumerate(regions):
        if reg.vertex_ids is None:
            raise ValueError(f"region {r} has no vertex_ids; use adjacency_by_geometry")
        ids = reg.vertex_ids
        k = len(ids)
        for t in range(k):
            a, b = int(ids[t]), int(ids[(t + 1) % k])
            owners[(a, b) if a < b else (b, a)].append(r)
    edges: list[AdjEdge] = []
    for (a, b), rs in owners.items():
        if len(rs) == 1:
            continue
        if len(rs) > 2:
            raise ValueError(f"edge {(a, b)} is shared by {len(rs)} regions")
        i, j = sorted(rs)
        if vertices is not None:
            facet = np.array([vertices[a], vertices[b]], dtype=np.float64)
        else:
            reg = regions[i]
            pos = {int(v): n for n, v in enumerate(reg.vertex_ids)}
            facet = reg.vertices[[pos[a], pos[b]]].copy()
        facet.setflags(write=False)
        edges.append(AdjEdge(i, j, "facet", facet, None))
    edges.sort(key=lambda e: (e.i, e.j))
    return edges


def adjacency_by_geometry(
    regions: Sequence[ConvexRegion], eps: float, include_point_contacts: bool = False
) -> list[AdjEdge]:
    """Generic adjacency: regions are adjacent if their (closed) intersection is a
    facet of length ``> eps`` or an overlap of positive area (and, optionally,
    a single point). Works for T-junction partitions and overlapping covers."""
    if not regions:
        return []
    geoms = [r.to_shapely() for r in regions]
    tree = shapely.STRtree(geoms)
    left, right = tree.query(geoms, predicate="intersects")
    pairs = sorted({(int(i), int(j)) for i, j in zip(left, right) if i < j})
    edges: list[AdjEdge] = []
    for i, j in pairs:
        inter = regions[i].intersection_with(regions[j], eps)
        if inter.kind == "facet":
            edges.append(AdjEdge(i, j, "facet", inter.points, None))
        elif inter.kind == "overlap":
            edges.append(AdjEdge(i, j, "overlap", None, inter.points))
        elif inter.kind == "point" and include_point_contacts:
            edges.append(AdjEdge(i, j, "point", inter.points, None))
    return edges
