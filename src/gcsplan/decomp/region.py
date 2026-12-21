"""Convex regions (H- and V-form) and the :class:`Decomposition` container (W2-B3).

A :class:`ConvexRegion` is a closed, bounded, 2D convex polygon stored twice:

* **V-form** ``vertices`` ``(k, 2)``: counter-clockwise, closing vertex not
  repeated. ``vertex_ids`` (optional) are global vertex indices of the
  decomposition, used by exact adjacency hashing (W2-B4) and Hertel-Mehlhorn.
* **H-form** ``(A, b)``: ``{x : A @ x <= b}`` with one row per facet, each row
  of ``A`` an **outward unit normal** and ``b`` the facet offset. Facets of
  (near-)zero length are skipped and collinear consecutive edges give one row.
  ``facet_edges[r] = i`` means row ``r`` comes from edge ``v_i -> v_{i+1}``.

The GCS code (W3-B2/B3) reads ``A`` and ``b`` directly for the perspective
constraint ``A @ z <= b * y``; rows are unit-normalised so ``b`` is a length
and slacks compare against the instance ``eps``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Sequence

import numpy as np
import shapely
from shapely.geometry import Polygon as ShapelyPolygon

from ..geometry.eps import EPS_REL


def _readonly(a: np.ndarray) -> np.ndarray:
    a.setflags(write=False)
    return a


def _shoelace(v: np.ndarray) -> float:
    x, y = v[:, 0], v[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


@dataclass(frozen=True)
class RegionIntersection:
    """Result of :meth:`ConvexRegion.intersection_with`.

    ``kind`` is ``"none"``, ``"point"``, ``"facet"`` (a segment of positive
    length, the shared boundary of two touching regions) or ``"overlap"`` (a
    polygon of positive area, for overlapping covers such as boxes).
    ``points`` is ``(0, 2)``, ``(1, 2)``, ``(2, 2)`` or ``(k, 2)`` (CCW) accordingly.
    """

    kind: str
    points: np.ndarray

    @property
    def is_empty(self) -> bool:
        return self.kind == "none"


@dataclass(frozen=True, eq=False)
class ConvexRegion:
    """Convex polygon in V-form and H-form. Build with :meth:`from_vertices`."""

    vertices: np.ndarray
    A: np.ndarray
    b: np.ndarray
    vertex_ids: np.ndarray | None = None
    facet_edges: np.ndarray | None = None

    # -- construction ------------------------------------------------------ #
    @classmethod
    def from_vertices(
        cls,
        vertices: Any,
        vertex_ids: Sequence[int] | None = None,
        eps: float | None = None,
        check_convex: bool = True,
    ) -> "ConvexRegion":
        """Build from a vertex list (either orientation; reversed to CCW).

        ``eps`` (a length) is the instance tolerance; if omitted it is
        ``EPS_REL`` times the region's own bbox diagonal. Facets shorter than
        ``eps`` produce no H-row. Raises ``ValueError`` on fewer than 3
        vertices, zero area, or (``check_convex``) a reflex vertex.
        """
        v = np.array(vertices, dtype=np.float64).reshape(-1, 2)
        ids = None if vertex_ids is None else np.array(vertex_ids, dtype=np.int64).reshape(-1)
        if len(v) >= 2 and np.array_equal(v[0], v[-1]):
            v = v[:-1]
            if ids is not None and len(ids) == len(v) + 1:
                ids = ids[:-1]
        if len(v) < 3:
            raise ValueError(f"a region needs >= 3 vertices, got {len(v)}")
        if ids is not None and len(ids) != len(v):
            raise ValueError("vertex_ids must have one entry per vertex")
        if not np.all(np.isfinite(v)):
            raise ValueError("region vertices must be finite")
        diag = float(np.hypot(*(v.max(axis=0) - v.min(axis=0))))
        if eps is None:
            eps = EPS_REL * diag
        area = _shoelace(v)
        if abs(area) <= eps * diag:
            raise ValueError(f"degenerate region: signed area {area!r} is (near) zero")
        if area < 0.0:
            v = v[::-1].copy()
            if ids is not None:
                ids = ids[::-1].copy()
        v = v + 0.0

        rows: list[np.ndarray] = []
        offs: list[float] = []
        fe: list[int] = []
        k = len(v)
        for i in range(k):
            d = v[(i + 1) % k] - v[i]
            length = float(np.hypot(*d))
            if length <= eps:
                continue
            n = np.array([d[1], -d[0]]) / length  # outward for CCW
            off = float(n @ v[i])
            if rows and np.allclose(n, rows[-1], rtol=0.0, atol=EPS_REL) and abs(off - offs[-1]) <= eps:
                continue  # collinear with the previous facet
            rows.append(n)
            offs.append(off)
            fe.append(i)
        if len(rows) >= 2 and np.allclose(rows[0], rows[-1], rtol=0.0, atol=EPS_REL) and abs(offs[0] - offs[-1]) <= eps:
            rows.pop(0), offs.pop(0)
            fe.pop(0)
        A = np.array(rows, dtype=np.float64).reshape(-1, 2)
        b = np.array(offs, dtype=np.float64)
        region = cls(
            vertices=_readonly(np.ascontiguousarray(v)),
            A=_readonly(A),
            b=_readonly(b),
            vertex_ids=None if ids is None else _readonly(ids),
            facet_edges=_readonly(np.array(fe, dtype=np.int64)),
        )
        if check_convex and not region.is_convex(eps):
            raise ValueError("region is not convex")
        return region

    @classmethod
    def from_box(cls, xmin: float, ymin: float, xmax: float, ymax: float, eps: float | None = None) -> "ConvexRegion":
        """Axis-aligned box (for W4-B5)."""
        return cls.from_vertices([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]], eps=eps)

    # -- predicates / measures -------------------------------------------- #
    @property
    def n_vertices(self) -> int:
        return len(self.vertices)

    @property
    def n_facets(self) -> int:
        return len(self.b)

    def contains(self, x: Any, eps: float = 0.0) -> bool:
        """``True`` iff ``A @ x <= b + eps`` (closed region, tolerance ``eps``)."""
        p = np.asarray(x, dtype=np.float64).reshape(2)
        return bool(np.all(self.A @ p <= self.b + eps))

    def slack(self, x: Any) -> np.ndarray:
        """``b - A @ x`` (signed distance to each facet line; >= 0 inside)."""
        return self.b - self.A @ np.asarray(x, dtype=np.float64).reshape(2)

    def is_convex(self, eps: float = 0.0) -> bool:
        """Every vertex satisfies every facet: ``A @ v <= b + eps``."""
        return bool(np.all(self.vertices @ self.A.T <= self.b + eps))

    @property
    def area(self) -> float:
        return abs(_shoelace(self.vertices))

    @property
    def centroid(self) -> np.ndarray:
        v = self.vertices
        w = np.roll(v, -1, axis=0)
        cr = v[:, 0] * w[:, 1] - w[:, 0] * v[:, 1]
        a = 0.5 * float(cr.sum())
        return np.array([((v[:, 0] + w[:, 0]) * cr).sum(), ((v[:, 1] + w[:, 1]) * cr).sum()]) / (6.0 * a)

    @property
    def bbox(self) -> tuple[float, float, float, float]:
        lo, hi = self.vertices.min(axis=0), self.vertices.max(axis=0)
        return (float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]))

    def edges(self) -> np.ndarray:
        """``(k, 2, 2)``: ``edges()[i] = [v_i, v_{i+1}]``."""
        v = self.vertices
        return np.stack([v, np.roll(v, -1, axis=0)], axis=1)

    def to_shapely(self) -> ShapelyPolygon:
        return ShapelyPolygon(self.vertices)

    # -- pairwise ----------------------------------------------------------- #
    def shared_facet(self, other: "ConvexRegion", eps: float) -> np.ndarray | None:
        """Segment ``(2, 2)`` along which the two regions touch, if any.

        Looks for a facet of ``self`` and one of ``other`` on the same line
        with opposite normals and intersects their 1D extents. Returns the
        overlap if it is longer than ``eps``, else ``None``. Works for exact
        partitions with T-junctions (trapezoids, merged polygons) too.
        """
        for r, i in enumerate(self.facet_edges):
            n, off = self.A[r], self.b[r]
            for s in range(other.n_facets):
                if not (np.allclose(n, -other.A[s], rtol=0.0, atol=1e3 * EPS_REL) and abs(off + other.b[s]) <= eps):
                    continue
                t = np.array([-n[1], n[0]])  # facet direction
                p0 = self._facet_points(r, eps)
                q0 = other._facet_points(s, eps)
                a = p0 @ t
                c = q0 @ t
                lo = max(a.min(), c.min())
                hi = min(a.max(), c.max())
                if hi - lo > eps:
                    base = n * off
                    return np.array([base + lo * t, base + hi * t])
        return None

    def _facet_points(self, r: int, eps: float) -> np.ndarray:
        """All vertices within ``eps`` of the line of facet row ``r``."""
        on = np.abs(self.vertices @ self.A[r] - self.b[r]) <= eps
        pts = self.vertices[on]
        if len(pts) < 2:
            i = int(self.facet_edges[r])
            pts = self.vertices[[i, (i + 1) % self.n_vertices]]
        return pts

    def intersection_with(self, other: "ConvexRegion", eps: float) -> RegionIntersection:
        """Intersection of two closed convex regions, classified (see :class:`RegionIntersection`).

        A shared facet is detected exactly via :meth:`shared_facet`; overlaps
        and point contacts use shapely. Overlaps with area ``<= eps * scale``
        (``scale`` = the larger bbox diagonal) count as touching.
        """
        facet = self.shared_facet(other, eps)
        if facet is not None:
            return RegionIntersection("facet", _readonly(facet))
        g = self.to_shapely().intersection(other.to_shapely())
        if g.is_empty:
            return RegionIntersection("none", _readonly(np.empty((0, 2))))
        scale = max(math.hypot(*np.ptp(self.vertices, axis=0)), math.hypot(*np.ptp(other.vertices, axis=0)))
        if g.geom_type == "Polygon" and g.area > eps * scale:
            ring = np.asarray(g.exterior.coords)[:-1]
            if _shoelace(ring) < 0:
                ring = ring[::-1]
            return RegionIntersection("overlap", _readonly(np.ascontiguousarray(ring)))
        xs = shapely.get_coordinates(g)
        d = xs - xs[0]
        p = xs[int(np.argmax(np.hypot(d[:, 0], d[:, 1])))]
        d = xs - p
        q = xs[int(np.argmax(np.hypot(d[:, 0], d[:, 1])))]
        if math.hypot(*(q - p)) > eps:
            # segment or thin sliver not on a common facet line: its two extreme points
            return RegionIntersection("facet", _readonly(np.array([p, q], dtype=np.float64)))
        return RegionIntersection("point", _readonly(np.array([xs.mean(axis=0)])))

    def __repr__(self) -> str:
        return f"ConvexRegion(k={self.n_vertices}, facets={self.n_facets}, area={self.area:.6g})"


@dataclass(frozen=True)
class AdjEdge:
    """Undirected adjacency ``i < j``. ``facet`` is the shared segment ``(2, 2)``
    for touching regions, or ``None`` (``kind="overlap"``, the intersection is a
    polygon: see ``overlap``)."""

    i: int
    j: int
    kind: str = "facet"
    facet: np.ndarray | None = None
    overlap: np.ndarray | None = None


@dataclass
class Decomposition:
    """A convex decomposition (or cover) of the free space of an instance.

    ``regions`` are indexed ``0..n-1``; ``adjacency`` holds undirected edges
    ``i < j`` sorted by ``(i, j)``. ``kind`` is the builder name (``"cdt"``,
    later ``"hm"``, ``"trapezoid"``, ``"boxes"``). ``stats`` has at least
    ``n_regions``, ``n_edges`` and ``build_time_s``. ``data`` holds
    builder-specific extras (e.g. the CDT vertex array and PSLG mapping).
    ``exact`` is ``True`` for partitions (regions interior-disjoint and
    covering the free space), ``False`` for overlapping or partial covers.
    """

    regions: list[ConvexRegion]
    adjacency: list[AdjEdge]
    kind: str
    eps: float
    stats: dict = field(default_factory=dict)
    data: dict = field(default_factory=dict)
    exact: bool = True

    def __post_init__(self) -> None:
        self.stats.setdefault("n_regions", len(self.regions))
        self.stats.setdefault("n_edges", len(self.adjacency))
        self._nbrs: list[list[int]] | None = None

    def __len__(self) -> int:
        return len(self.regions)

    @property
    def n_regions(self) -> int:
        return len(self.regions)

    def edge_pairs(self) -> np.ndarray:
        """``(E, 2)`` int64 array of adjacency pairs ``(i, j)``, ``i < j``."""
        return np.array([(e.i, e.j) for e in self.adjacency], dtype=np.int64).reshape(-1, 2)

    def neighbors(self, i: int) -> list[int]:
        if self._nbrs is None:
            nb: list[list[int]] = [[] for _ in self.regions]
            for e in self.adjacency:
                nb[e.i].append(e.j)
                nb[e.j].append(e.i)
            self._nbrs = [sorted(x) for x in nb]
        return self._nbrs[i]

    def total_area(self) -> float:
        return float(sum(r.area for r in self.regions))

    def locator(self):
        """A cached :class:`~gcsplan.decomp.locate.Locator` over the regions."""
        loc = self.data.get("_locator")
        if loc is None:
            from .locate import Locator

            loc = Locator(self)
            self.data["_locator"] = loc
        return loc
