"""Tests for the instance generators and trap maps (W2-C1, W2-C2, W2-C3, W2-C7 generator part)."""

from collections import defaultdict

import numpy as np
import pytest
import shapely
from shapely.geometry import Point

from gcsplan.geometry.types import Instance
from gcsplan.instances import FAMILIES, TRAP_NAMES, generate, load_trap
from gcsplan.instances import maze as maze_mod
from gcsplan.instances import random_convex, random_nonconvex
from gcsplan.instances.io import instance_bytes, load_instance, save_instance
from gcsplan.instances.trap_maps import BUILDERS, trap_path
from gcsplan.instances.validate import check_instance, component_of, free_components, min_obstacle_gap

RANDOM = ["random_convex", "random_nonconvex"]
SEEDS = list(range(0, 100, 7))  # tuning seeds only (Plan §2.4)


# --------------------------------------------------------------------------- #
# registry and determinism (all families)
# --------------------------------------------------------------------------- #
def test_registry():
    assert {"random_convex", "random_nonconvex", "maze",
            "rect_simple", "rect_cluttered", "rect_narrow"} <= set(FAMILIES)
    with pytest.raises(KeyError):
        generate("nope", 10, 0)


@pytest.mark.parametrize("family,size", [("random_convex", 60), ("random_nonconvex", 80), ("maze", 8)])
def test_same_seed_byte_identical(family, size, tmp_path):
    a = generate(family, size, 42)
    b = generate(family, size, 42)
    assert a == b
    assert instance_bytes(a) == instance_bytes(b)
    pa = save_instance(a, tmp_path / "a.json")
    pb = save_instance(b, tmp_path / "b.json")
    assert pa.read_bytes() == pb.read_bytes()
    assert load_instance(pa) == a
    c = generate(family, size, 43)
    assert instance_bytes(c) != instance_bytes(a)


@pytest.mark.parametrize("family", ["random_convex", "random_nonconvex", "maze"])
def test_no_global_rng_use(family):
    np.random.seed(0)
    before = np.random.get_state()[1].copy()
    generate(family, 30 if family != "maze" else 5, 1)
    assert np.array_equal(np.random.get_state()[1], before)


def test_metadata_recorded():
    inst = generate("random_convex", 50, 3)
    assert inst.family == "random_convex" and inst.seed == 3
    assert inst.params["n"] == 50 and inst.params["k"] == [3, 8]
    assert inst.meta["feasible"] is True
    m = generate("maze", 6, 3, thickness=0.2)
    assert m.params == {"rows": 6, "cols": 6, "cell": 1.0, "thickness": 0.2}


# --------------------------------------------------------------------------- #
# random families
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("family", RANDOM)
@pytest.mark.parametrize("seed", SEEDS)
def test_random_instances_valid(family, seed):
    n = [20, 60, 150][seed % 3]
    inst = generate(family, n, seed)
    assert inst.n_vertices == n  # exact vertex budget
    assert check_instance(inst, require_gap=True, expect_feasible=True) == []
    assert min_obstacle_gap(inst) > 0.0
    k_lo, k_hi = inst.params["k"]
    for o in inst.obstacles:
        assert o.signed_area > 0  # CCW
        assert k_lo <= o.k <= k_hi
        g = o.to_shapely()
        assert g.is_valid and g.exterior.is_simple
    # start and goal: clearance and far apart
    clr = inst.params["clearance"]
    for p in (inst.start, inst.goal):
        d = min(o.to_shapely().distance(Point(p)) for o in inst.obstacles)
        assert d >= 0.9 * clr
    assert np.hypot(*(inst.goal - inst.start)) >= 0.5 * inst.scale() - 1e-6
    # obstacles keep the margin to the box
    xmin, ymin, xmax, ymax = inst.bounds
    mar = inst.params["margin"]
    pts, _ = inst.all_vertices()
    assert pts[:, 0].min() >= xmin + mar - 1e-6 and pts[:, 0].max() <= xmax - mar + 1e-6
    assert pts[:, 1].min() >= ymin + mar - 1e-6 and pts[:, 1].max() <= ymax - mar + 1e-6


def test_convex_obstacles_are_convex():
    inst = random_convex.generate(200, 11)
    for o in inst.obstacles:
        g = o.to_shapely()
        assert g.convex_hull.area == pytest.approx(g.area, rel=1e-9)
        assert len(g.convex_hull.exterior.coords) - 1 == o.k


def test_nonconvex_family_has_nonconvex_obstacles():
    inst = random_nonconvex.generate(200, 12)
    nonconvex = [o for o in inst.obstacles if o.to_shapely().convex_hull.area > o.area * (1 + 1e-9)]
    assert len(nonconvex) >= len(inst.obstacles) // 2


def test_large_random_instance():
    inst = random_convex.generate(1000, 5)
    assert inst.n_vertices == 1000
    assert check_instance(inst, require_gap=True, expect_feasible=True) == []


def test_small_vertex_budget():
    with pytest.raises(ValueError):
        random_convex.generate(2, 0)
    inst = random_convex.generate(3, 0)
    assert inst.n_obstacles == 1 and inst.n_vertices == 3


def test_custom_bounds_scale():
    inst = random_nonconvex.generate(40, 4, bounds=(-5.0, 10.0, 5.0, 20.0))
    assert inst.bounds == (-5.0, 10.0, 5.0, 20.0)
    assert check_instance(inst, require_gap=True, expect_feasible=True) == []


# --------------------------------------------------------------------------- #
# maze
# --------------------------------------------------------------------------- #
def _is_spanning_tree(rows, cols, passages):
    assert len(passages) == rows * cols - 1
    adj = defaultdict(list)
    for e in passages:
        a, b = tuple(e)
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1  # grid neighbours
        adj[a].append(b)
        adj[b].append(a)
    seen, stack = {(0, 0)}, [(0, 0)]
    while stack:
        u = stack.pop()
        for v in adj[u]:
            if v not in seen:
                seen.add(v)
                stack.append(v)
    return len(seen) == rows * cols


@pytest.mark.parametrize("rows,cols,seed", [(1, 1, 0), (1, 7, 1), (5, 5, 2), (10, 15, 3), (60, 60, 4)])
def test_maze_is_perfect(rows, cols, seed):
    passages = maze_mod.carve(rows, cols, np.random.default_rng(seed))
    assert _is_spanning_tree(rows, cols, passages)


def test_carve_large_no_recursion_limit():
    passages = maze_mod.carve(150, 150, np.random.default_rng(0))
    assert len(passages) == 150 * 150 - 1


@pytest.mark.parametrize("size,seed", [(4, 0), (8, 5), (15, 9), (25, 13)])
def test_maze_instance_valid(size, seed):
    inst = generate("maze", size, seed)
    assert inst.bounds == (0.0, 0.0, float(size), float(size))
    assert check_instance(inst, expect_feasible=True) == []
    # walls are disjoint simple polygons without holes
    for o in inst.obstacles:
        g = o.to_shapely()
        assert g.is_valid and len(g.interiors) == 0
    # free space is a single connected region (perfect maze, no border walls)
    assert len(free_components(inst)) == 1
    # wall area matches the union of the wall rectangles
    rng = np.random.default_rng(seed)
    passages = maze_mod.carve(size, size, rng)
    segs = maze_mod.wall_segments(size, size, passages)
    assert len(segs) == 2 * size * (size - 1) - (size * size - 1)
    h = inst.params["thickness"] / 2
    rects = [shapely.box(min(a[0], b[0]) - h, min(a[1], b[1]) - h, max(a[0], b[0]) + h, max(a[1], b[1]) + h) for a, b in segs]
    ref = shapely.union_all(rects).intersection(inst.bounds_polygon()).area
    assert sum(o.area for o in inst.obstacles) == pytest.approx(ref, rel=1e-9)


def test_maze_rectangular_and_start_goal_corners():
    inst = maze_mod.generate(4, 1, cols=7, cell=2.0, thickness=0.3)
    assert inst.bounds == (0.0, 0.0, 14.0, 8.0)
    assert inst.start.tolist() == [1.0, 1.0] and inst.goal.tolist() == [13.0, 7.0]
    assert check_instance(inst, expect_feasible=True) == []


def test_split_holes():
    ring = shapely.box(0, 0, 10, 10).difference(shapely.box(3, 3, 7, 7))
    pieces = maze_mod.split_holes(ring)
    assert len(pieces) >= 2 and all(len(p.interiors) == 0 for p in pieces)
    assert sum(p.area for p in pieces) == pytest.approx(ring.area)


# --------------------------------------------------------------------------- #
# traps
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("name", TRAP_NAMES)
def test_trap_files_load_and_are_valid(name):
    inst = load_trap(name)
    assert isinstance(inst, Instance)
    assert inst.family == "trap" and inst.seed is None and inst.meta["trap"] == name
    assert "feasible" in inst.meta
    assert check_instance(inst) == []  # also checks meta["feasible"] against shapely components


@pytest.mark.parametrize("name", TRAP_NAMES)
def test_trap_files_up_to_date(name):
    """The committed JSON equals the builder output (run scripts/make_traps.py if this fails)."""
    assert trap_path(name).read_bytes() == instance_bytes(BUILDERS[name]())


def test_enclosed_goal_is_infeasible():
    inst = load_trap("enclosed_goal")
    assert inst.meta["feasible"] is False
    cs, cg = component_of(inst, inst.start), component_of(inst, inst.goal)
    assert cs is not None and cg is not None and cs != cg
    # built from hole-free pieces (schema), whose union encloses the goal
    union = shapely.union_all([o.to_shapely() for o in inst.obstacles])
    assert all(len(o.to_shapely().interiors) == 0 for o in inst.obstacles)
    assert len(union.interiors) == 1 and shapely.Polygon(union.interiors[0]).contains(Point(inst.goal))


def test_narrow_gap_width():
    inst = load_trap("narrow_gap")
    a, b = (o.to_shapely() for o in inst.obstacles)
    side = inst.bounds[2] - inst.bounds[0]
    assert a.distance(b) == pytest.approx(0.01 * side)
    assert inst.meta["feasible"] is True


def test_spiral_start_enclosed_by_turns():
    inst = load_trap("spiral")
    assert inst.n_obstacles == 1
    g = inst.obstacles[0].to_shapely()
    # the straight segment start -> goal is blocked by the spiral
    assert shapely.LineString([inst.start, inst.goal]).crosses(g)
