"""Hertel-Mehlhorn decomposition tests (W3-B1).

Maps: the hand-made fixtures, 20 seeded random grids, the generated families
(random_convex / random_nonconvex at n in {20, 50, 80}, seeds 0-19; maze 6x6,
seeds 0-4) and the three trap maps.

Checks: convex regions, pairwise interior-disjoint, area equals the free area
(rel 1e-9), the union covers the free space, vertex-id adjacency equals
geometric adjacency, n_regions <= n_cdt_triangles (mean ratio ~0.52, see
test_average_ratio),
start/goal located.
"""

import numpy as np
import pytest
import shapely

from decomp_fixtures import HAND_MADE, maze, random_grid, several, square
from gcsplan.decomp import adjacency_by_geometry, available_kinds, decompose, hertel_mehlhorn
from gcsplan.decomp.hertel_mehlhorn import _remove_antennas, _splice
from gcsplan.geometry import eps_for
from gcsplan.geometry.predicates import orient
from gcsplan.instances import TRAP_NAMES, generate, load_trap

MAPS = (
    [m() for m in HAND_MADE]
    + [random_grid(s) for s in range(20)]
    + [generate(f, n, s) for f in ("random_convex", "random_nonconvex") for n in (20, 50, 80) for s in range(20)]
    + [generate("maze", 6, s) for s in range(5)]
    + [load_trap(t) for t in TRAP_NAMES]
)
IDS = [f"{m.name}-{i}" for i, m in enumerate(MAPS)]


@pytest.fixture(scope="module", params=range(len(MAPS)), ids=IDS)
def case(request):
    inst = MAPS[request.param]
    return inst, decompose(inst, kind="hm")


def test_registered():
    assert "hm" in available_kinds()


def test_regions_convex_and_h_form(case):
    inst, dec = case
    eps = eps_for(inst)
    assert dec.kind == "hm" and dec.exact
    assert dec.stats["n_regions"] == len(dec.regions) > 0
    assert dec.stats["n_edges"] == len(dec.adjacency)
    assert dec.stats["build_time_s"] >= 0
    for r in dec.regions:
        assert r.vertex_ids is not None and len(r.vertex_ids) == r.n_vertices
        assert r.is_convex(eps)
        k = r.n_vertices
        for i in range(k):
            assert orient(r.vertices[i - 1], r.vertices[i], r.vertices[(i + 1) % k], eps) >= 0
        np.testing.assert_allclose(np.linalg.norm(r.A, axis=1), 1.0, rtol=0, atol=1e-12)
        assert r.contains(r.centroid, 0.0)


def test_pairwise_interior_disjoint(case):
    inst, dec = case
    geoms = [r.to_shapely() for r in dec.regions]
    tree = shapely.STRtree(geoms)
    left, right = tree.query(geoms, predicate="intersects")
    tol = 1e-9 * inst.scale() ** 2
    for i, j in zip(left, right):
        if i < j:
            assert geoms[i].intersection(geoms[j]).area <= tol


def test_area_equals_free_space(case):
    inst, dec = case
    assert dec.total_area() == pytest.approx(inst.free_space().area, rel=1e-9)


def test_union_covers_free_space(case):
    inst, dec = case
    union = shapely.union_all([r.to_shapely() for r in dec.regions])
    assert union.symmetric_difference(inst.free_space()).area <= 1e-9 * inst.free_space().area


def test_adjacency_equals_geometric(case):
    inst, dec = case
    eps = eps_for(inst)
    geo = adjacency_by_geometry(dec.regions, eps)
    assert not any(e.kind == "overlap" for e in geo)
    assert {(e.i, e.j) for e in geo if e.kind == "facet"} == {(e.i, e.j) for e in dec.adjacency}
    pairs = [(e.i, e.j) for e in dec.adjacency]
    assert pairs == sorted(set(pairs))  # sorted, no duplicates
    for e in dec.adjacency:
        assert e.i < e.j and e.kind == "facet"
        assert np.linalg.norm(e.facet[1] - e.facet[0]) > eps
        for k in (e.i, e.j):
            r = dec.regions[k]
            assert np.all(np.abs(r.A @ e.facet.T - r.b[:, None]).min(axis=0) <= eps)


def test_fewer_regions_than_cdt(case):
    inst, dec = case
    s = dec.stats
    assert s["n_regions"] <= s["n_cdt_triangles"]
    assert s["n_cdt_triangles"] == decompose(inst, kind="cdt").n_regions
    assert s["n_removed"] == s["n_cdt_triangles"] - s["n_regions"]


def test_start_goal_located(case):
    inst, dec = case
    loc = dec.locator()
    for p in (inst.start, inst.goal):
        hits = loc.locate_all(p)
        assert hits
        assert loc.locate(p) == hits[0]
        assert dec.regions[hits[0]].contains(p, eps_for(inst))


def test_average_ratio():
    """Measured HM/CDT ratio over MAPS (155 maps, length-descending order):
    mean 0.518, min 0.300, max 0.714. Per family (mean): hand-made 0.508,
    grid 0.476, random_convex n=20/50/80 0.611/0.559/0.517, random_nonconvex
    0.545/0.497/0.459, maze6 0.460, traps 0.397. Small maps with few,
    all-reflex obstacle vertices sit above 1/2; large maps fall below it.
    Ascending length (0.533) and plain id order (0.522) were worse."""
    ratios = []
    for inst in MAPS:
        d = decompose(inst, kind="hm")
        ratios.append(d.stats["n_regions"] / d.stats["n_cdt_triangles"])
    ratios = np.array(ratios)
    print(f"HM/CDT ratio: mean {ratios.mean():.3f} min {ratios.min():.3f} max {ratios.max():.3f}")
    assert ratios.mean() <= 0.55
    assert ratios.max() <= 0.75
    big = [r for r, m in zip(ratios, MAPS) if m.family in ("random_convex", "random_nonconvex") and len(m.obstacles) and sum(len(o.vertices) for o in m.obstacles) >= 80]
    assert np.mean(big) <= 0.52


def test_essential_diagonals_only():
    """Every remaining interior edge is essential: merging its two pieces is non-convex."""
    for inst in (square(), several(), maze(), generate("random_nonconvex", 50, 3)):
        dec = decompose(inst, kind="hm")
        verts = dec.data["cdt"].vertices
        eps = eps_for(inst)
        for e in dec.adjacency:
            p = [int(x) for x in dec.regions[e.i].vertex_ids]
            q = [int(x) for x in dec.regions[e.j].vertex_ids]
            shared = set(p) & set(q)
            # find one shared CDT edge of the pair and splice across it
            k = len(p)
            u, v = next((p[t], p[(t + 1) % k]) for t in range(k) if {p[t], p[(t + 1) % k]} <= shared)
            m = _remove_antennas(_splice(p, q, u, v))
            reflex = any(orient(verts[m[i - 1]], verts[m[i]], verts[m[(i + 1) % len(m)]], eps) < 0 for i in range(len(m)))
            assert reflex


def test_square_is_minimal():
    # a square hole in a square box needs exactly 4 convex pieces
    assert decompose(square(), kind="hm").n_regions == 4


def test_empty_map_single_region():
    from decomp_fixtures import empty

    assert decompose(empty(), kind="hm").n_regions == 1


@pytest.mark.parametrize("make", [square, several, maze])
def test_with_steiner_points(make):
    inst = make()
    a = inst.free_space().area / 50
    dec = hertel_mehlhorn(inst, max_area=a)
    assert dec.stats["n_steiner"] > 0
    assert dec.n_regions <= dec.stats["n_cdt_triangles"]
    assert dec.total_area() == pytest.approx(inst.free_space().area, rel=1e-9)
    for r in dec.regions:
        assert r.is_convex(eps_for(inst))
    geo = adjacency_by_geometry(dec.regions, eps_for(inst))
    assert {(e.i, e.j) for e in geo if e.kind == "facet"} == {(e.i, e.j) for e in dec.adjacency}


def test_remove_antennas():
    assert _remove_antennas([1, 2, 3, 2, 4]) == [1, 2, 4]
    assert _remove_antennas([1, 2, 3, 4]) == [1, 2, 3, 4]


def test_deterministic():
    a = decompose(several(), kind="hm")
    b = decompose(several(), kind="hm")
    assert [tuple(r.vertex_ids) for r in a.regions] == [tuple(r.vertex_ids) for r in b.regions]
    assert [(e.i, e.j) for e in a.adjacency] == [(e.i, e.j) for e in b.adjacency]
