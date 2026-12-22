"""Hand-made trap maps (W2-C3), used by E1 (trap family) and E6 (infeasibility).

The JSON files in ``instances/traps/`` are written by ``scripts/make_traps.py``
from the builders below, so they are reproducible; :func:`load_trap` reads the
files. All traps live in the box [0, 100]^2, family ``"trap"``, seed ``null``.

* ``spiral``: one square-spiral wall (a buffered polyline, a single simple
  polygon); the start is in the innermost turn, the goal outside. Feasible,
  long detour.
* ``narrow_gap``: a vertical wall across the whole box with one gap of width
  1.0 (1 % of the map size). Feasible only through the gap; box covers with a
  coarse grid miss it (Plan W4 / E6 "false infeasibility").
* ``enclosed_goal``: the goal is inside a closed square ring. The schema forbids
  holes, so the ring is split into four rectangles whose closures share
  boundary segments (``docs/schema.md`` §1: "a region with a hole must be split
  into several hole-free obstacles"). ``meta.feasible = false``. The shapely
  free space (box minus closed obstacles) has two parts, start and goal in
  different ones. NOTE: this map is infeasible only if a path may not run
  *along a seam* shared by two touching obstacles, i.e. if the kernel tests
  crossings against the interior of the union of the obstacles. See
  ``meta.note``.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from shapely.geometry import LineString

from gcsplan.geometry.types import Instance, Polygon

from .io import load_instance

TRAPS_DIR = Path(__file__).resolve().parent / "traps"
TRAP_NAMES = ("enclosed_goal", "narrow_gap", "spiral")
BOUNDS = (0.0, 0.0, 100.0, 100.0)


def _rect(x0, y0, x1, y1) -> Polygon:
    return Polygon.from_list([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])


def _canonical_ring(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, dtype=np.float64)
    if np.array_equal(v[0], v[-1]):
        v = v[:-1]
    i = min(range(len(v)), key=lambda j: (v[j, 0], v[j, 1]))
    return np.roll(v, -i, axis=0)


def build_spiral(wall: float = 2.0, step: float = 10.0, turns: int = 12) -> Instance:
    """Square spiral polyline from the centre (50, 50), arm lengths step, step,
    2 step, 2 step, ..., buffered to a wall of width ``wall``."""
    pts = [(50.0, 50.0)]
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    for i in range(turns):
        length = step * (i // 2 + 1)
        dx, dy = dirs[i % 4]
        x, y = pts[-1]
        pts.append((x + dx * length, y + dy * length))
    g = LineString(pts).buffer(wall / 2.0, cap_style="flat", join_style="mitre")
    ring = np.round(np.asarray(g.exterior.coords), 6) + 0.0
    poly = Polygon(_canonical_ring(ring))
    return Instance(
        bounds=BOUNDS,
        obstacles=(poly,),
        start=(55.0, 55.0),
        goal=(90.0, 10.0),
        family="trap",
        seed=None,
        params={"wall": wall, "step": step, "turns": turns},
        name="trap_spiral",
        meta={"trap": "spiral", "feasible": True},
    )


def build_narrow_gap(gap: float = 1.0, wall: float = 4.0) -> Instance:
    """Vertical wall at x = 50 from y = 0 to y = 100 with a gap of width ``gap`` centred at y = 50."""
    x0, x1 = 50.0 - wall / 2.0, 50.0 + wall / 2.0
    lo, hi = 50.0 - gap / 2.0, 50.0 + gap / 2.0
    return Instance(
        bounds=BOUNDS,
        obstacles=(_rect(x0, 0.0, x1, lo), _rect(x0, hi, x1, 100.0)),
        start=(10.0, 80.0),
        goal=(90.0, 20.0),
        family="trap",
        seed=None,
        params={"gap": gap, "wall": wall},
        name="trap_narrow_gap",
        meta={"trap": "narrow_gap", "feasible": True, "gap_width": gap},
    )


def build_enclosed_goal(inner: float = 20.0, wall: float = 5.0) -> Instance:
    """Goal (50, 50) inside a square ring (inner half-width ``inner``) made of
    four touching rectangles: bottom and top bars span the full width, left and
    right bars fill the sides between them."""
    a, b = 50.0 - inner - wall, 50.0 + inner + wall  # outer
    c, d = 50.0 - inner, 50.0 + inner  # inner
    obstacles = (
        _rect(a, a, b, c),  # bottom
        _rect(a, d, b, b),  # top
        _rect(a, c, c, d),  # left
        _rect(d, c, b, d),  # right
    )
    return Instance(
        bounds=BOUNDS,
        obstacles=obstacles,
        start=(10.0, 10.0),
        goal=(50.0, 50.0),
        family="trap",
        seed=None,
        params={"inner": inner, "wall": wall},
        name="trap_enclosed_goal",
        meta={
            "trap": "enclosed_goal",
            "feasible": False,
            "note": "ring split into 4 touching rectangles (no holes allowed); infeasible when "
            "seams between touching obstacles are blocked (union-interior collision test)",
        },
    )


BUILDERS = {"enclosed_goal": build_enclosed_goal, "narrow_gap": build_narrow_gap, "spiral": build_spiral}


def trap_path(name: str) -> Path:
    if name not in BUILDERS:
        raise KeyError(f"unknown trap {name!r}; known: {sorted(BUILDERS)}")
    return TRAPS_DIR / f"{name}.json"


def load_trap(name: str) -> Instance:
    """Load ``instances/traps/<name>.json`` (run ``scripts/make_traps.py`` to regenerate)."""
    return load_instance(trap_path(name))
