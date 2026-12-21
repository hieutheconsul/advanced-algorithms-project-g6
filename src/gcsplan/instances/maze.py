"""Maze family (W2-C3): recursive-backtracker perfect maze, thin-rectangle walls.

The grid has ``rows x cols`` square cells of side ``cell``; ``bounds`` is
``(0, 0, cols*cell, rows*cell)``. A wall on an interior grid edge is a thin
rectangle of width ``thickness`` around that edge, extended by
``thickness/2`` at both ends so that walls meeting at a grid node overlap.
The outer border is the bounds box itself (no border obstacles). Overlapping
wall rectangles are merged with a shapely union into disjoint simple polygons;
any piece with a hole is split (it cannot happen for a perfect maze without
border walls, but the split keeps the schema guarantee). Start and goal are the
centres of the bottom-left and top-right cells.
"""

from __future__ import annotations

import numpy as np
import shapely
from shapely.geometry import box as shapely_box
from shapely.geometry import Polygon as ShapelyPolygon

from gcsplan.geometry.types import Instance, Polygon

FAMILY = "maze"

Cell = tuple[int, int]  # (row, col)


def carve(rows: int, cols: int, rng: np.random.Generator) -> set[frozenset]:
    """Recursive backtracker (iterative, explicit stack). Returns the passages
    as a set of ``frozenset({cell_a, cell_b})``; a perfect maze has
    ``rows*cols - 1`` of them and they form a spanning tree of the grid."""
    if rows < 1 or cols < 1:
        raise ValueError("rows and cols must be >= 1")
    start = (int(rng.integers(rows)), int(rng.integers(cols)))
    visited = {start}
    stack = [start]
    passages: set[frozenset] = set()
    while stack:
        r, c = stack[-1]
        nbrs = [(r + dr, c + dc) for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1))]
        nbrs = [(a, b) for a, b in nbrs if 0 <= a < rows and 0 <= b < cols and (a, b) not in visited]
        if not nbrs:
            stack.pop()
            continue
        nxt = nbrs[int(rng.integers(len(nbrs)))]
        passages.add(frozenset({(r, c), nxt}))
        visited.add(nxt)
        stack.append(nxt)
    return passages


def wall_segments(rows: int, cols: int, passages: set[frozenset], cell: float = 1.0) -> list[tuple]:
    """Interior grid edges that are walls, as ``((x0, y0), (x1, y1))``."""
    segs = []
    for r in range(rows):
        for c in range(cols):
            if c + 1 < cols and frozenset({(r, c), (r, c + 1)}) not in passages:
                x = (c + 1) * cell
                segs.append(((x, r * cell), (x, (r + 1) * cell)))
            if r + 1 < rows and frozenset({(r, c), (r + 1, c)}) not in passages:
                y = (r + 1) * cell
                segs.append(((c * cell, y), ((c + 1) * cell, y)))
    return segs


def split_holes(poly: ShapelyPolygon) -> list[ShapelyPolygon]:
    """Split a polygon with holes into hole-free pieces (vertical cuts through holes)."""
    if not poly.interiors:
        return [poly]
    x = shapely.Polygon(poly.interiors[0]).representative_point().x
    xmin, ymin, xmax, ymax = poly.bounds
    out = []
    for half in (shapely_box(xmin - 1, ymin - 1, x, ymax + 1), shapely_box(x, ymin - 1, xmax + 1, ymax + 1)):
        piece = poly.intersection(half)
        for g in getattr(piece, "geoms", [piece]):
            if isinstance(g, ShapelyPolygon) and g.area > 0:
                out.extend(split_holes(g))
    return out


def _canonical_ring(coords: np.ndarray) -> np.ndarray:
    """Open ring, rotated so the lexicographically smallest vertex comes first."""
    v = np.asarray(coords, dtype=np.float64)
    if np.array_equal(v[0], v[-1]):
        v = v[:-1]
    i = min(range(len(v)), key=lambda j: (v[j, 0], v[j, 1]))
    return np.roll(v, -i, axis=0)


def walls_to_obstacles(segs, thickness: float, bounds, decimals: int = 9) -> list[Polygon]:
    """Thin rectangles around ``segs``, unioned into disjoint simple polygons
    (clipped to ``bounds``), in a canonical order."""
    if not segs:
        return []
    h = thickness / 2.0
    rects = []
    for (x0, y0), (x1, y1) in segs:
        rects.append(shapely_box(min(x0, x1) - h, min(y0, y1) - h, max(x0, x1) + h, max(y0, y1) + h))
    union = shapely.union_all(rects).intersection(shapely_box(*bounds))
    pieces = []
    for g in getattr(union, "geoms", [union]):
        if isinstance(g, ShapelyPolygon) and g.area > 0:
            pieces.extend(split_holes(g))
    polys = []
    for g in pieces:
        g = shapely.set_precision(g.simplify(0.0), 10.0 ** -decimals)
        shell = shapely.Polygon(g.exterior)
        shell = shapely.orient_polygons(shell) if hasattr(shapely, "orient_polygons") else shapely.geometry.polygon.orient(shell)
        polys.append(Polygon(_canonical_ring(np.round(np.asarray(shell.exterior.coords), decimals) + 0.0)))
    polys.sort(key=lambda p: (p.bbox[0], p.bbox[1], p.bbox[2], p.bbox[3]))
    return polys


def generate(
    size: int,
    seed: int,
    cols: int | None = None,
    cell: float = 1.0,
    thickness: float = 0.1,
) -> Instance:
    """Perfect maze with ``size`` rows and ``cols`` (default ``size``) columns."""
    rows = int(size)
    cols = rows if cols is None else int(cols)
    if not 0.0 < thickness < cell:
        raise ValueError("need 0 < thickness < cell")
    rng = np.random.default_rng(seed)
    passages = carve(rows, cols, rng)
    bounds = (0.0, 0.0, cols * float(cell), rows * float(cell))
    obstacles = walls_to_obstacles(wall_segments(rows, cols, passages, cell), thickness, bounds)
    return Instance(
        bounds=bounds,
        obstacles=tuple(obstacles),
        start=(0.5 * cell, 0.5 * cell),
        goal=((cols - 0.5) * cell, (rows - 0.5) * cell),
        family=FAMILY,
        seed=int(seed),
        params={"rows": rows, "cols": cols, "cell": float(cell), "thickness": float(thickness)},
        name=f"maze_{rows}x{cols}_s{int(seed)}",
        meta={"feasible": True},
    )
