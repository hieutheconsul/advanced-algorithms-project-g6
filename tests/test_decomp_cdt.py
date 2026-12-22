"""CDT decomposition test suite (W2-B2, W2-B5, plus W2-B4/B6 on real CDTs).

Runs on hand-made maps (square, L, U, several touching obstacles, thin-wall
maze, empty, tiny scale) and 20 seeded random grid maps. The generated
families (W2-C1..C3) will be added here once ``gcsplan.instances`` lands.
"""

import numpy as np
import pytest
import shapely
import triangle
from shapely.geometry import Point

from decomp_fixtures import HAND_MADE, maze, random_grid, several, square, tiny_scale
from gcsplan.decomp import cdt, decompose
from gcsplan.decomp.cdt import triangle_flags
from gcsplan.decomp.pslg import instance_to_pslg, triangle_input
from gcsplan.geometry import eps_for

MAPS = [m() for m in HAND_MADE] + [random_grid(s) for s in range(20)]
IDS = [m.name for m in MAPS]


@pytest.fixture(scope="module", params=MAPS, ids=IDS)
def case(request):
    inst = request.param
    return inst, decompose(inst, kind="cdt")


def test_regions_convex_and_h_form(case):
    inst, dec = case
    eps = eps_for(inst)
    assert dec.kind == "cdt" and dec.exact
    assert dec.stats["n_regions"] == len(dec.regions) > 0
    assert dec.stats["build_time_s"] >= 0
    for r in dec.regions:
        assert r.n_vertices == 3 and r.n_facets == 3
        assert r.is_convex(eps)
        assert np.all(r.vertices @ r.A.T <= r.b + eps)
        np.testing.assert_allclose(np.linalg.norm(r.A, axis=1), 1.0, rtol=0, atol=1e-12)
        assert r.contains(r.centroid, 0.0)


def test_pairwise_intersection_area_zero(case):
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


def test_no_centroid_inside_obstacle(case):
    inst, dec = case
    obs = [o.to_shapely() for o in inst.obstacles]
    for r in dec.regions:
        c = Point(r.centroid)
        assert not any(o.contains(c) for o in obs)


def test_no_steiner_points_by_default(case):
    inst, dec = case
    assert dec.stats["flags"] == "p"
    assert dec.stats["n_steiner"] == 0


def test_adjacency_matches_interior_edges(case):
    inst, dec = case
    res = dec.data["cdt"]
    # independent count from triangle itself: edges with boundary marker 0
    out = triangle.triangulate(triangle_input(instance_to_pslg(inst)), res.flags + "e")
    n_interior = int(np.count_nonzero(np.asarray(out["edge_markers"]).ravel() == 0))
    assert len(dec.adjacency) == n_interior
    # Euler-type identity: 3T = 2*interior + boundary edges
    n_edges = len(res.edges())
    assert 3 * res.n_triangles == 2 * n_interior + (n_edges - n_interior)
    for e in dec.adjacency:
        assert e.i < e.j and e.kind == "facet"
        f = e.facet
        # the facet is an edge of both triangles and lies on a facet line of each
        for k in (e.i, e.j):
            r = dec.regions[k]
            assert np.all(np.abs(r.A @ f.T - r.b[:, None]).min(axis=0) <= eps_for(inst))
        assert np.linalg.norm(f[1] - f[0]) > eps_for(inst)


def test_adjacency_vertex_hash_equals_geometric(case):
    from gcsplan.decomp import adjacency_by_geometry

    inst, dec = case
    geo = adjacency_by_geometry(dec.regions, eps_for(inst))
    assert {(e.i, e.j) for e in geo if e.kind == "facet"} == {(e.i, e.j) for e in dec.adjacency}
    assert not any(e.kind == "overlap" for e in geo)


def test_start_goal_located_once(case):
    inst, dec = case
    loc = dec.locator()
    for p in (inst.start, inst.goal):
        hits = loc.locate_all(p)
        assert len(hits) == 1
        assert loc.locate(p) == hits[0]
        assert dec.regions[hits[0]].contains(p, eps_for(inst))


def test_point_inside_obstacle_not_located():
    inst = square()
    assert decompose(inst).locator().locate([5.0, 5.0]) is None


def test_point_on_shared_edge_in_two_regions():
    inst = square()
    dec = decompose(inst)
    e = dec.adjacency[0]
    mid = e.facet.mean(axis=0)
    hits = dec.locator().locate_all(mid)
    assert hits == sorted([e.i, e.j])
    assert dec.locator().locate(mid) == min(e.i, e.j)


@pytest.mark.parametrize("make", [square, several, maze, tiny_scale])
def test_max_area_increases_regions(make):
    inst = make()
    base = cdt(inst)
    fine = cdt(inst, max_area=inst.free_space().area / 50)
    assert fine.n_triangles > base.n_triangles
    assert "a" in fine.flags
    tri = fine.triangle_vertices()
    areas = 0.5 * np.abs(
        (tri[:, 1, 0] - tri[:, 0, 0]) * (tri[:, 2, 1] - tri[:, 0, 1])
        - (tri[:, 1, 1] - tri[:, 0, 1]) * (tri[:, 2, 0] - tri[:, 0, 0])
    )
    assert areas.max() <= inst.free_space().area / 50 * (1 + 1e-9)
    dec = decompose(inst, kind="cdt", max_area=inst.free_space().area / 50)
    assert dec.total_area() == pytest.approx(inst.free_space().area, rel=1e-9)
    assert dec.stats["n_steiner"] > 0


def test_quality_flag():
    inst = maze()
    q = decompose(inst, quality=True)
    assert q.stats["flags"] == "pq"
    assert q.n_regions >= decompose(inst).n_regions
    assert q.total_area() == pytest.approx(inst.free_space().area, rel=1e-9)


def test_flags_string():
    assert triangle_flags() == "p"
    assert triangle_flags(quality=True) == "pq"
    assert triangle_flags(max_area=0.5) == "pa0.5"
    assert triangle_flags(max_area=1e-5, quality=True) == "pqa0.00001"
    assert "e" not in triangle_flags(max_area=1.92e-08)
    with pytest.raises(ValueError):
        triangle_flags(max_area=0)


def test_deterministic():
    a = decompose(several())
    b = decompose(several())
    assert np.array_equal(a.data["cdt"].triangles, b.data["cdt"].triangles)
    assert [(e.i, e.j) for e in a.adjacency] == [(e.i, e.j) for e in b.adjacency]


def test_triangle_vertices_shape():
    res = cdt(square())
    assert res.triangle_vertices().shape == (res.n_triangles, 3, 2)
