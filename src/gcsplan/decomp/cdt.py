"""Constrained Delaunay triangulation of the free space (W2-B2).

Default flags are ``'p'`` only: triangulate the PSLG (box + obstacle edges,
obstacles carved out through their hole points) with **no Steiner points**.
Optional flags for region-count control (E4):

* ``quality=True`` adds ``'q'`` (minimum angle 20 deg; inserts Steiner points);
* ``max_area=a`` adds ``'a<a>'`` (maximum triangle area; inserts Steiner points).
  The number is written in positional notation because triangle's option
  parser does not understand exponents (``'a1e-05'`` silently means ``a1``).

``triangle`` keeps the input vertices first and in order, so PSLG vertex
``i`` is output vertex ``i``; vertices it adds get source ``(-2, -1)``.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np
import triangle

from ..geometry import Instance, eps_for
from .adjacency import adjacency_by_vertex_ids
from .pslg import instance_to_pslg, triangle_input
from .region import ConvexRegion, Decomposition

STEINER = -2  #: ``vertex_source`` id of a vertex inserted by ``triangle``


def triangle_flags(max_area: float | None = None, quality: bool = False, min_angle: float | None = None) -> str:
    """The option string passed to ``triangle.triangulate``."""
    flags = "p"
    if quality or min_angle is not None:
        flags += "q" if min_angle is None else "q" + np.format_float_positional(float(min_angle), trim="-")
    if max_area is not None:
        if not (max_area > 0):
            raise ValueError(f"max_area must be > 0, got {max_area!r}")
        # positional notation: triangle's parser stops at 'e', so "1e-05" would be read as 1
        flags += "a" + np.format_float_positional(float(max_area), trim="-")
    return flags


@dataclass(frozen=True)
class CDTResult:
    """Raw CDT output.

    ``vertices`` ``(N, 2)``, ``triangles`` ``(T, 3)`` int (CCW), ``segments``
    ``(S, 2)`` (constrained edges as output by triangle, possibly split),
    ``vertex_source`` ``(N, 2)`` (see :mod:`.pslg`; ``(-2, -1)`` = Steiner),
    ``flags`` the triangle option string, ``pslg`` the input PSLG dict.
    """

    vertices: np.ndarray
    triangles: np.ndarray
    segments: np.ndarray
    vertex_source: np.ndarray
    flags: str
    pslg: dict

    @property
    def n_triangles(self) -> int:
        return len(self.triangles)

    def triangle_vertices(self) -> np.ndarray:
        """``(T, 3, 2)`` coordinates of every triangle."""
        return self.vertices[self.triangles]

    def edges(self) -> np.ndarray:
        """All distinct triangulation edges, ``(E, 2)`` sorted index pairs."""
        t = self.triangles
        e = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]], axis=0)
        return np.unique(np.sort(e, axis=1), axis=0)


def cdt(inst: Instance, max_area: float | None = None, quality: bool = False, min_angle: float | None = None) -> CDTResult:
    """Constrained Delaunay triangulation of ``inst``'s free space."""
    pslg = instance_to_pslg(inst)
    flags = triangle_flags(max_area, quality, min_angle)
    out = triangle.triangulate(triangle_input(pslg), flags)
    verts = np.asarray(out["vertices"], dtype=np.float64)
    tris = np.asarray(out.get("triangles", np.empty((0, 3))), dtype=np.int64).reshape(-1, 3)
    n_in = len(pslg["vertices"])
    if len(verts) < n_in or not np.array_equal(verts[:n_in], pslg["vertices"]):
        raise RuntimeError("triangle did not preserve the input vertices")
    vsrc = np.concatenate(
        [pslg["vertex_source"], np.tile(np.array([[STEINER, -1]], dtype=np.int64), (len(verts) - n_in, 1))], axis=0
    )
    # orient CCW
    p = verts[tris]
    cross = (p[:, 1, 0] - p[:, 0, 0]) * (p[:, 2, 1] - p[:, 0, 1]) - (p[:, 1, 1] - p[:, 0, 1]) * (p[:, 2, 0] - p[:, 0, 0])
    cw = cross < 0
    tris[cw] = tris[cw][:, ::-1]
    segs = np.asarray(out.get("segments", np.empty((0, 2))), dtype=np.int64).reshape(-1, 2)
    for a in (verts, tris, segs, vsrc):
        a.setflags(write=False)
    return CDTResult(verts, tris, segs, vsrc, flags, pslg)


def cdt_decomposition(
    inst: Instance, max_area: float | None = None, quality: bool = False, min_angle: float | None = None
) -> Decomposition:
    """CDT as a :class:`Decomposition`: one :class:`ConvexRegion` per triangle,
    adjacency by shared vertex-index pairs."""
    t0 = time.perf_counter()
    eps = eps_for(inst)
    res = cdt(inst, max_area=max_area, quality=quality, min_angle=min_angle)
    regions = [
        ConvexRegion.from_vertices(res.vertices[t], vertex_ids=t, eps=eps, check_convex=False) for t in res.triangles
    ]
    adjacency = adjacency_by_vertex_ids(regions, res.vertices)
    build = time.perf_counter() - t0
    stats = {
        "n_regions": len(regions),
        "n_edges": len(adjacency),
        "n_vertices": len(res.vertices),
        "n_steiner": int(np.count_nonzero(res.vertex_source[:, 0] == STEINER)),
        "flags": res.flags,
        "build_time_s": build,
    }
    return Decomposition(regions, adjacency, "cdt", eps, stats, {"cdt": res}, exact=True)
