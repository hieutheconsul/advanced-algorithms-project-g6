"""Axis-aligned box cover of the free space (W4-B5).

Algorithm
---------
1. **Grid.** The bounds box is split into ``nx x ny`` equal cells: ``n_cells``
   per side (rectangular cells on non-square bounds), or, with ``h`` given,
   ``nx = ceil(W / h)``, ``ny = ceil(H / h)`` (cells of size ``<= h``). Cell
   corners are ``xmin + W * i / nx`` so grids with ``n`` and ``2n`` cells are
   nested; only nested grids guarantee that refining never lowers coverage.
2. **Free cells.** A cell is free iff its interior does not meet the interior
   of any obstacle (shapely ``relate_pattern(cell, obstacle, "T********")``,
   candidates from an ``STRtree``). This is the exact float predicate, with no
   tolerance: a cell that grazes an obstacle by round-off is treated as blocked,
   so the cover may be smaller but never enters an obstacle.
3. **Greedy merge** over the boolean grid, cells visited row-major from the
   bottom-left (deterministic):

   * ``mode="maximal"`` (default, FPP-style, **overlaps allowed**): every free
     cell not yet covered seeds a box, which is grown one row/column at a
     time (right, up, left, down, repeated) while the added strip is entirely
     free, so each box is maximal by inclusion. Boxes may overlap.
   * ``mode="partition"``: every unassigned free cell seeds a box, grown right
     then up over free *unassigned* cells only. Boxes are interior-disjoint.

   Either way the union of the boxes is exactly the set of free cells.

Adjacency (corner-touch rule)
-----------------------------
:func:`.adjacency.adjacency_by_geometry`: boxes are adjacent if they overlap
with positive area (``AdjEdge.kind == "overlap"``) or share a boundary segment
longer than ``eps`` (``"facet"``). Boxes meeting only at a corner are **not**
adjacent by default (a GCS edge through a single point pins the path there);
``include_point_contacts=True`` keeps them as ``"point"`` edges.

Under-cover (by design, not fixed)
----------------------------------
The cover is inner: free space not filled by whole cells is lost. A passage
narrower than a cell (``narrow_gap`` trap) disappears, so the start and goal
can end up disconnected (false infeasibility) or the path becomes longer than
``L*``. A start or goal outside every box is **not** attached to the nearest
box: ``stats["start_covered"]`` / ``stats["goal_covered"]`` report it and
:func:`gcsplan.gcs.solve_gcs` then returns ``status="disconnected"``.
``exact=False``.
"""

from __future__ import annotations

import math
import time

import numpy as np
import shapely

from ..geometry import Instance, eps_for
from .adjacency import adjacency_by_geometry
from .region import ConvexRegion, Decomposition

MODES = ("maximal", "partition")


def free_cell_mask(inst: Instance, nx: int, ny: int) -> np.ndarray:
    """``(ny, nx)`` bool array, ``True`` where the cell interior misses every obstacle interior."""
    xmin, ymin, xmax, ymax = inst.bounds
    xs = xmin + (xmax - xmin) * np.arange(nx + 1) / nx
    ys = ymin + (ymax - ymin) * np.arange(ny + 1) / ny
    xs[-1], ys[-1] = xmax, ymax
    X0, Y0 = np.meshgrid(xs[:-1], ys[:-1])
    X1, Y1 = np.meshgrid(xs[1:], ys[1:])
    cells = shapely.box(X0.ravel(), Y0.ravel(), X1.ravel(), Y1.ravel())
    free = np.ones(nx * ny, dtype=bool)
    if inst.obstacles:
        obs = np.array([o.to_shapely() for o in inst.obstacles], dtype=object)
        tree = shapely.STRtree(obs)
        ci, oi = tree.query(cells, predicate="intersects")
        if len(ci):
            hit = shapely.relate_pattern(cells[ci], obs[oi], "T********")
            free[ci[hit]] = False
    return free.reshape(ny, nx)


def _merge(free: np.ndarray, mode: str) -> list[tuple[int, int, int, int]]:
    """Greedy boxes ``(ix0, iy0, ix1, iy1)`` (inclusive cell indices) over ``free``."""
    ny, nx = free.shape
    P = np.zeros((ny + 1, nx + 1), dtype=np.int64)
    P[1:, 1:] = np.cumsum(np.cumsum(free.astype(np.int64), axis=0), axis=1)

    def all_free(x0: int, y0: int, x1: int, y1: int) -> bool:
        if x0 < 0 or y0 < 0 or x1 >= nx or y1 >= ny:
            return False
        s = P[y1 + 1, x1 + 1] - P[y0, x1 + 1] - P[y1 + 1, x0] + P[y0, x0]
        return int(s) == (x1 - x0 + 1) * (y1 - y0 + 1)

    covered = np.zeros_like(free)
    boxes: list[tuple[int, int, int, int]] = []
    for iy in range(ny):
        for ix in range(nx):
            if not free[iy, ix] or covered[iy, ix]:
                continue
            if mode == "partition":
                x1 = ix
                while x1 + 1 < nx and free[iy, x1 + 1] and not covered[iy, x1 + 1]:
                    x1 += 1
                y1 = iy
                while y1 + 1 < ny and bool(np.all(free[y1 + 1, ix : x1 + 1] & ~covered[y1 + 1, ix : x1 + 1])):
                    y1 += 1
                x0, y0 = ix, iy
            else:
                x0 = x1 = ix
                y0 = y1 = iy
                grown = True
                while grown:
                    grown = False
                    while all_free(x1 + 1, y0, x1 + 1, y1):
                        x1 += 1
                        grown = True
                    while all_free(x0, y1 + 1, x1, y1 + 1):
                        y1 += 1
                        grown = True
                    while all_free(x0 - 1, y0, x0 - 1, y1):
                        x0 -= 1
                        grown = True
                    while all_free(x0, y0 - 1, x1, y0 - 1):
                        y0 -= 1
                        grown = True
            covered[y0 : y1 + 1, x0 : x1 + 1] = True
            boxes.append((x0, y0, x1, y1))
    return boxes


def box_decomposition(
    inst: Instance,
    *,
    n_cells: int | None = None,
    h: float | None = None,
    mode: str = "maximal",
    include_point_contacts: bool = False,
) -> Decomposition:
    """Box cover of ``inst``'s free space (``kind="boxes"``, ``exact=False``).

    Give ``n_cells`` (cells per side, default 32) or ``h`` (max cell size), not
    both. ``mode`` is ``"maximal"`` (overlapping maximal boxes) or
    ``"partition"`` (disjoint boxes); see the module docstring.

    ``stats``: ``n_regions``, ``n_edges``, ``n_overlap_edges``, ``n_facet_edges``,
    ``nx``, ``ny``, ``cell_w``, ``cell_h``, ``n_free_cells``, ``n_cells_total``,
    ``covered_area``, ``free_area``, ``coverage`` (covered / free area),
    ``start_covered``, ``goal_covered``, ``mode``, ``build_time_s``.
    ``data["boxes"]`` holds the inclusive cell-index ranges and ``data["free"]``
    the free-cell mask.
    """
    if mode not in MODES:
        raise ValueError(f"unknown mode {mode!r}; use one of {MODES}")
    if n_cells is not None and h is not None:
        raise ValueError("give n_cells or h, not both")
    t0 = time.perf_counter()
    eps = eps_for(inst)
    xmin, ymin, xmax, ymax = inst.bounds
    W, H = xmax - xmin, ymax - ymin
    if h is not None:
        if h <= 0:
            raise ValueError("h must be positive")
        nx, ny = max(1, math.ceil(W / h - 1e-12)), max(1, math.ceil(H / h - 1e-12))
    else:
        nx = ny = int(32 if n_cells is None else n_cells)
        if nx < 1:
            raise ValueError("n_cells must be >= 1")
    free = free_cell_mask(inst, nx, ny)
    boxes = _merge(free, mode)
    xs = xmin + W * np.arange(nx + 1) / nx
    ys = ymin + H * np.arange(ny + 1) / ny
    xs[-1], ys[-1] = xmax, ymax
    regions = [ConvexRegion.from_box(xs[x0], ys[y0], xs[x1 + 1], ys[y1 + 1], eps=eps) for x0, y0, x1, y1 in boxes]
    adjacency = adjacency_by_geometry(regions, eps, include_point_contacts=include_point_contacts)

    free_area = float(inst.free_space().area)
    covered = float(np.count_nonzero(free)) * (W / nx) * (H / ny)
    dec = Decomposition(regions, adjacency, "boxes", eps, {}, {"boxes": boxes, "free": free}, exact=False)
    loc = dec.locator()
    dec.stats.update(
        n_overlap_edges=sum(e.kind == "overlap" for e in adjacency),
        n_facet_edges=sum(e.kind == "facet" for e in adjacency),
        nx=nx,
        ny=ny,
        cell_w=W / nx,
        cell_h=H / ny,
        n_free_cells=int(np.count_nonzero(free)),
        n_cells_total=nx * ny,
        covered_area=covered,
        free_area=free_area,
        coverage=covered / free_area if free_area > 0 else 0.0,
        start_covered=bool(loc.locate_all(inst.start)),
        goal_covered=bool(loc.locate_all(inst.goal)),
        mode=mode,
        build_time_s=time.perf_counter() - t0,
    )
    return dec
