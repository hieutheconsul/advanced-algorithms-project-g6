"""Small hand-made instances for the decomposition tests (owner B).

The instance generators (W2-C1..C3) are not used here so the decomp tests do
not depend on them; once they land, ``test_decomp_cdt.py`` can add the four
generated families on top of these.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import ConvexHull

from gcsplan.geometry import Instance

# start/goal coordinates chosen off every CDT edge (no rational coincidences)
S = (1.0 + 1 / 7, 1.0 + 1 / 3)


def square() -> Instance:
    return Instance(
        bounds=(0, 0, 10, 10), obstacles=[[[4, 4], [6, 4], [6, 6], [4, 6]]], start=S, goal=(9 - 1 / 7, 9 - 1 / 3), name="square"
    )


L_OBS = [[3, 2], [7, 2], [7, 4], [5, 4], [5, 8], [3, 8]]  # non-convex, CCW
U_OBS = [[2, 2], [8, 2], [8, 8], [6, 8], [6, 4], [4, 4], [4, 8], [2, 8]]  # centroid lies outside


def l_shape() -> Instance:
    return Instance(bounds=(0, 0, 10, 10), obstacles=[L_OBS], start=S, goal=(9 - 1 / 7, 9 - 1 / 3), name="l_shape")


def u_shape() -> Instance:
    return Instance(bounds=(0, 0, 10, 10), obstacles=[U_OBS], start=S, goal=(5 + 1 / 7, 7 - 1 / 3), name="u_shape")


def several() -> Instance:
    """Convex + non-convex obstacles, one touching the box edge, two sharing a partial edge,
    two touching at a single corner."""
    obstacles = [
        [[1, 4], [2.5, 4], [2.5, 5], [1, 5]],  # convex
        [[0, 7], [1.5, 7], [1.5, 8], [0, 8]],  # touches the left box edge
        [[4, 1], [8, 1], [8, 2], [5, 2], [5, 4], [4, 4]],  # non-convex (L)
        [[6, 2], [7, 2], [7, 3], [6, 3]],  # shares part of the L's top edge (6..7 at y=2)
        [[6, 6], [7, 6], [7, 7], [6, 7]],  # corner-touches the next one at (7, 7)
        [[7, 7], [8.5, 7], [8, 8.5]],  # triangle
    ]
    return Instance(bounds=(0, 0, 10, 10), obstacles=obstacles, start=S, goal=(9 + 1 / 7, 9 + 1 / 3), name="several")


def maze() -> Instance:
    """Thin-wall maze-like map: walls touch the box and each other (T-junctions)."""
    w = 0.05
    walls = [
        (1.0, 2.0 - w, 4.0, 2.0 + w),  # horizontal, touches the right box edge
        (2.0 - w, 2.0 + w, 2.0 + w, 4.0),  # vertical, T on top of the horizontal, touches the top edge
        (1.0 - w, 0.0, 1.0 + w, 2.0 - w),  # vertical, partially under the horizontal, touches the bottom edge
        (3.0 - w, 0.0, 3.0 + w, 1.0),  # stub from the bottom edge
        (0.0, 3.0 - w, 1.2, 3.0 + w),  # stub from the left edge
    ]
    obstacles = [[[a, b], [c, b], [c, d], [a, d]] for a, b, c, d in walls]
    return Instance(bounds=(0, 0, 4, 4), obstacles=obstacles, start=(0.5 + 1 / 70, 0.5 + 1 / 30), goal=(3.5 - 1 / 70, 3.5 - 1 / 30), name="maze")


def empty() -> Instance:
    return Instance(bounds=(-1, -2, 3, 5), obstacles=[], start=(0.1, 0.2), goal=(2.3, 4.1), name="empty")


def tiny_scale() -> Instance:
    """The square map scaled by 1e-4 (EPS must be relative)."""
    k = 1e-4
    return Instance(
        bounds=(0, 0, 10 * k, 10 * k),
        obstacles=[[[4 * k, 4 * k], [6 * k, 4 * k], [6 * k, 6 * k], [4 * k, 6 * k]]],
        start=(S[0] * k, S[1] * k),
        goal=((9 - 1 / 7) * k, (9 - 1 / 3) * k),
        name="tiny_square",
    )


def random_grid(seed: int, cells: int = 4, size: float = 100.0) -> Instance:
    """Random convex obstacles, one per grid cell (with probability 0.8), seeded."""
    rng = np.random.default_rng(seed)
    h = size / cells
    obstacles = []
    for i in range(cells):
        for j in range(cells):
            if rng.random() > 0.8:
                continue
            lo = np.array([i * h, j * h]) + 0.1 * h
            pts = lo + rng.random((8, 2)) * 0.8 * h
            hull = ConvexHull(pts)
            obstacles.append(pts[hull.vertices].tolist())
    return Instance(
        bounds=(0, 0, size, size),
        obstacles=obstacles,
        start=(size * 0.02 + 1 / 7, size * 0.03 + 1 / 3),
        goal=(size * 0.98 - 1 / 7, size * 0.97 - 1 / 3),
        family="test_grid",
        seed=seed,
        name=f"grid_s{seed}",
    )


HAND_MADE = [square, l_shape, u_shape, several, maze, empty, tiny_scale]
