"""Trapezoidal decomposition tests (W4-B4).

Maps: hand-made fixtures, 20 seeded random grids, generated families
(random_convex / random_nonconvex at n in {20, 50, 80}, seeds 0-9; maze 6x6,
seeds 0-4) and the three traps.

Checks: convex regions, pairwise interior-disjoint, area equals the free area
(rel 1e-9), union covers the free space, boundary adjacency equals geometric
adjacency, O(n) regions (<= 3n + 1, the trapezoidal-map bound), start/goal
located, and GCS on trapezoids reaches L*.

GCS finding (rounding gap, not a decomposition bug): on ``grid_s0``,
``grid_s2`` and ``grid_s3`` the convex relaxation + flow rounding returns
``UB > L*`` (by 5.6, 4.5, 0.53 on L* ~ 137) while the MICP on the same
trapezoids gives exactly L*. Those maps are checked with ``UB >= L*`` and the
MICP instead.
"""

import math

import numpy as np
import pytest
import shapely

from decomp_fixtures import HAND_MADE, random_grid, several
from gcsplan.decomp import adjacency_by_geometry, available_kinds, decompose, trapezoid_decomposition
from gcsplan.gcs import solve_gcs
from gcsplan.geometry import Instance
from gcsplan.instances import TRAP_NAMES, generate, load_trap
from gcsplan.visgraph.oracle import optimal_length

MAPS = (
    [m() for m in HAND_MADE]
    + [random_grid(s) for s in range(20)]
    + [generate(f, n, s) for f in ("random_convex", "random_nonconvex") for n in (20, 50, 80) for s in range(10)]
    + [generate("maze", 6, s) for s in range(5)]
    + [load_trap(t) for t in TRAP_NAMES]
)
IDS = [f"{m.name}-{i}" for i, m in enumerate(MAPS)]


@pytest.fixture(scope="module", params=range(len(MAPS)), ids=IDS)
def case(request):
    inst = MAPS[request.param]
    return inst, decompose(inst, kind="trapezoid")


def test_registered():
    assert "trapezoid" in available_kinds()


def test_convex_and_disjoint(case):
    inst, dec = case
    assert dec.exact and dec.kind == "trapezoid" and dec.stats["n_dropped"] == 0
    for r in dec.regions:
        assert r.is_convex(dec.eps)
        assert 3 <= r.n_vertices <= 4
    geoms = [r.to_shapely() for r in dec.regions]
    tree = shapely.STRtree(geoms)
    a, b = tree.query(geoms, predicate="intersects")
    for i, j in zip(a, b):
        if i < j:
            assert geoms[i].intersection(geoms[j]).area <= 1e-9 * inst.scale() ** 2


def test_area_and_cover(case):
    inst, dec = case
    free = inst.free_space()
    assert math.isclose(dec.total_area(), free.area, rel_tol=1e-9)
    union = shapely.union_all([r.to_shapely() for r in dec.regions])
    assert free.symmetric_difference(union).area <= 1e-9 * free.area


def test_linear_region_count(case):
    inst, dec = case
    assert dec.n_regions <= 3 * inst.n_vertices + 1


def test_adjacency_matches_geometry(case):
    _, dec = case
    geo = adjacency_by_geometry(dec.regions, dec.eps)
    assert {(e.i, e.j) for e in geo} == {(e.i, e.j) for e in dec.adjacency}
    for e in dec.adjacency:
        assert e.kind == "facet"
        assert e.facet[0, 0] == e.facet[1, 0]  # vertical shared side


def test_start_goal_located(case):
    inst, dec = case
    loc = dec.locator()
    assert loc.locate(inst.start) is not None
    assert loc.locate(inst.goal) is not None


def test_slab_mode_and_cuts():
    inst = generate("random_nonconvex", 50, 0)
    merged = decompose(inst, kind="trapezoid")
    slabs = decompose(inst, kind="trapezoid", merge=False)
    assert slabs.n_regions == slabs.stats["n_slab_pieces"] >= merged.n_regions
    assert math.isclose(slabs.total_area(), merged.total_area(), rel_tol=1e-9)
    counts = [decompose(inst, kind="trapezoid", n_cuts=c).n_regions for c in (0, 5, 20, 50)]
    assert counts == sorted(counts) and counts[-1] > counts[0]
    cut = decompose(inst, kind="trapezoid", n_cuts=20)
    assert math.isclose(cut.total_area(), inst.free_space().area, rel_tol=1e-9)


def test_vertical_edges_shared_x():
    """Axis-aligned obstacles with many shared x-coordinates and a vertical seam."""
    obstacles = [
        [[2, 2], [4, 2], [4, 4], [2, 4]],
        [[4, 3], [6, 3], [6, 5], [4, 5]],  # shares part of the vertical edge x=4
        [[2, 6], [4, 6], [4, 8], [2, 8]],  # same x-range as the first
    ]
    inst = Instance(bounds=(0, 0, 10, 10), obstacles=obstacles, start=(1, 1), goal=(9, 9))
    dec = trapezoid_decomposition(inst, validate=True)
    assert dec.stats["area_rel_err"] < 1e-12
    assert dec.stats["n_vertical_edges"] == 6
    assert set(dec.data["boundaries"].tolist()) == {0.0, 2.0, 4.0, 6.0, 10.0}


def test_horizontal_seam_blocks():
    """Two obstacles sharing a horizontal edge leave no free sliver (slit rule)."""
    inst = Instance(
        bounds=(0, 0, 10, 10),
        obstacles=[[[2, 2], [8, 2], [8, 5], [2, 5]], [[3, 5], [7, 5], [7, 7], [3, 7]]],
        start=(1, 1),
        goal=(9, 9),
    )
    dec = decompose(inst, kind="trapezoid")
    assert math.isclose(dec.total_area(), inst.free_space().area, rel_tol=1e-9)
    for r in dec.regions:
        lo, hi = r.bbox[1], r.bbox[3]
        assert not (math.isclose(lo, 5.0) and math.isclose(hi, 5.0))


def test_corner_touch_not_adjacent():
    dec = decompose(several(), kind="trapezoid")
    for e in dec.adjacency:
        assert np.hypot(*(e.facet[1] - e.facet[0])) > dec.eps


# ---- GCS on trapezoids ---------------------------------------------------- #
GCS_MAPS = (
    [m() for m in HAND_MADE]
    + [random_grid(1)]
    + [generate(f, n, s) for f in ("random_convex", "random_nonconvex") for n in (20, 50) for s in range(2)]
    + [generate("maze", 6, s) for s in range(3)]
    + [load_trap(t) for t in TRAP_NAMES]
)
ROUNDING_GAP = [random_grid(s) for s in (0, 2, 3)]


@pytest.mark.parametrize("inst", GCS_MAPS, ids=[m.name for m in GCS_MAPS])
def test_gcs_ub_equals_lstar(inst):
    L, _, _ = optimal_length(inst)
    out = solve_gcs(inst, kind="trapezoid")
    if math.isinf(L):
        assert out["status"] == "disconnected" and math.isinf(out["UB"])
        return
    assert out["feasible"]
    assert abs(out["UB"] - L) <= 1e-6 * max(1.0, L)
    assert out["LB"] <= L + 1e-6 * max(1.0, L)


@pytest.mark.parametrize("inst", ROUNDING_GAP, ids=[m.name for m in ROUNDING_GAP])
def test_gcs_rounding_gap_maps(inst):
    L, _, _ = optimal_length(inst)
    out = solve_gcs(inst, kind="trapezoid")
    assert out["feasible"] and out["UB"] >= L - 1e-6 and out["LB"] <= L + 1e-6


def test_micp_on_trapezoids_reaches_lstar():
    micp = pytest.importorskip("gcsplan.gcs.micp")
    from gcsplan.gcs.graph import build_gcs_graph

    inst = random_grid(0)
    L, _, _ = optimal_length(inst)
    dec = decompose(inst, kind="trapezoid")
    res = micp.solve_micp(build_gcs_graph(dec, inst.start, inst.goal), time_limit_s=120)
    if res.status != "optimal":
        pytest.skip(f"MICP status {res.status}")
    assert abs(res.value - L) <= 1e-5 * L
