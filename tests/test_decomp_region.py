"""Tests for gcsplan.decomp.region, adjacency and locate building blocks (W2-B3, W2-B4, W2-B6)."""

import numpy as np
import pytest

from gcsplan.decomp import (
    ConvexRegion,
    Decomposition,
    Locator,
    adjacency_by_geometry,
    adjacency_by_vertex_ids,
    available_kinds,
    decompose,
    register,
)

EPS = 1e-9


def test_square_h_form():
    r = ConvexRegion.from_vertices([[0, 0], [2, 0], [2, 1], [0, 1]])
    assert r.n_facets == 4
    np.testing.assert_allclose(np.linalg.norm(r.A, axis=1), 1.0)
    np.testing.assert_allclose(r.A, [[0, -1], [1, 0], [0, 1], [-1, 0]], atol=1e-15)
    np.testing.assert_allclose(r.b, [0, 2, 1, 0], atol=1e-15)
    assert np.all(r.vertices @ r.A.T <= r.b + EPS)
    assert r.area == pytest.approx(2.0)
    np.testing.assert_allclose(r.centroid, [1.0, 0.5])
    assert r.contains([1, 0.5]) and r.contains([2, 1]) and not r.contains([2.1, 0.5])
    assert r.contains([2 + 1e-10, 0.5], eps=EPS)
    assert r.to_shapely().area == pytest.approx(2.0)


def test_cw_input_reversed_with_ids():
    r = ConvexRegion.from_vertices([[0, 0], [0, 1], [1, 0]], vertex_ids=[10, 11, 12])
    assert r.area > 0
    # orientation is CCW now and ids follow their vertices
    for v, i in zip(r.vertices, r.vertex_ids):
        assert {10: (0, 0), 11: (0, 1), 12: (1, 0)}[int(i)] == tuple(v)
    x, y = r.vertices[:, 0], r.vertices[:, 1]
    assert np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y) > 0


def test_collinear_vertex_gives_one_facet():
    r = ConvexRegion.from_vertices([[0, 0], [1, 0], [2, 0], [2, 2], [0, 2]])
    assert r.n_vertices == 5 and r.n_facets == 4
    r2 = ConvexRegion.from_vertices([[1, 0], [2, 0], [2, 2], [0, 2], [0, 0]])  # wrap-around collinear
    assert r2.n_facets == 4


def test_rejects_bad_regions():
    with pytest.raises(ValueError):
        ConvexRegion.from_vertices([[0, 0], [1, 0]])
    with pytest.raises(ValueError):
        ConvexRegion.from_vertices([[0, 0], [1, 0], [2, 0]])
    with pytest.raises(ValueError):  # reflex vertex
        ConvexRegion.from_vertices([[0, 0], [4, 0], [4, 4], [2, 1], [0, 4]])


def test_h_form_matches_shapely_on_random_hulls():
    from scipy.spatial import ConvexHull

    rng = np.random.default_rng(3)
    for _ in range(50):
        pts = rng.normal(size=(12, 2)) * rng.uniform(0.01, 100)
        hull = pts[ConvexHull(pts).vertices]
        r = ConvexRegion.from_vertices(hull)
        scale = np.ptp(hull, axis=0).max()
        assert np.all(r.vertices @ r.A.T <= r.b + 1e-9 * scale)
        q = rng.normal(size=(200, 2)) * np.ptp(hull, axis=0) + hull.mean(axis=0)
        sp = r.to_shapely()
        from shapely.geometry import Point

        for p in q:
            if sp.exterior.distance(Point(p)) > 1e-6 * scale:
                assert r.contains(p) == sp.contains(Point(p))


def test_shared_facet_with_t_junction():
    big = ConvexRegion.from_vertices([[0, 0], [2, 0], [2, 2], [0, 2]])
    small = ConvexRegion.from_vertices([[2, 0.5], [3, 0.5], [3, 1.5], [2, 1.5]])
    f = big.shared_facet(small, EPS)
    assert f is not None
    np.testing.assert_allclose(sorted(f[:, 1]), [0.5, 1.5])
    np.testing.assert_allclose(f[:, 0], [2, 2])
    inter = big.intersection_with(small, EPS)
    assert inter.kind == "facet"
    far = ConvexRegion.from_vertices([[5, 5], [6, 5], [6, 6]])
    assert big.shared_facet(far, EPS) is None
    assert big.intersection_with(far, EPS).kind == "none"


def test_intersection_point_and_overlap():
    a = ConvexRegion.from_box(0, 0, 1, 1)
    corner = ConvexRegion.from_box(1, 1, 2, 2)
    inter = a.intersection_with(corner, EPS)
    assert inter.kind == "point"
    np.testing.assert_allclose(inter.points, [[1, 1]])
    ov = ConvexRegion.from_box(0.5, 0.5, 1.5, 1.5)
    inter = a.intersection_with(ov, EPS)
    assert inter.kind == "overlap"
    assert ConvexRegion.from_vertices(inter.points).area == pytest.approx(0.25)


def test_adjacency_by_vertex_ids_two_triangles():
    v = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)
    r0 = ConvexRegion.from_vertices(v[[0, 1, 2]], vertex_ids=[0, 1, 2])
    r1 = ConvexRegion.from_vertices(v[[0, 2, 3]], vertex_ids=[0, 2, 3])
    edges = adjacency_by_vertex_ids([r0, r1], v)
    assert len(edges) == 1
    e = edges[0]
    assert (e.i, e.j, e.kind) == (0, 1, "facet")
    assert {tuple(p) for p in e.facet} == {(0.0, 0.0), (1.0, 1.0)}
    with pytest.raises(ValueError):
        adjacency_by_vertex_ids([ConvexRegion.from_box(0, 0, 1, 1)])


def test_adjacency_by_geometry_boxes_and_corner_rule():
    boxes = [
        ConvexRegion.from_box(0, 0, 1, 1),
        ConvexRegion.from_box(1, 0, 2, 1),  # facet with 0
        ConvexRegion.from_box(2, 1, 3, 2),  # corner with 1 only
        ConvexRegion.from_box(1.5, 0.5, 2.5, 0.9),  # overlaps 1, facet-less with 2
    ]
    edges = adjacency_by_geometry(boxes, EPS)
    got = {(e.i, e.j): e.kind for e in edges}
    assert got == {(0, 1): "facet", (1, 3): "overlap"}
    edges = adjacency_by_geometry(boxes, EPS, include_point_contacts=True)
    got = {(e.i, e.j): e.kind for e in edges}
    assert got[(1, 2)] == "point"


def test_locator_on_shared_edge_and_outside():
    v = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)
    regs = [
        ConvexRegion.from_vertices(v[[0, 1, 2]], vertex_ids=[0, 1, 2]),
        ConvexRegion.from_vertices(v[[0, 2, 3]], vertex_ids=[0, 2, 3]),
    ]
    dec = Decomposition(regs, adjacency_by_vertex_ids(regs, v), "test", EPS)
    loc = Locator(dec)
    assert loc.locate_all([0.7, 0.2]) == [0]
    assert loc.locate_all([0.2, 0.7]) == [1]
    assert loc.locate_all([0.5, 0.5]) == [0, 1]
    assert loc.locate([0.5, 0.5]) == 0
    assert loc.locate_all([0.0, 0.0]) == [0, 1]
    assert loc.locate([2, 2]) is None
    assert dec.locator() is dec.locator()
    assert dec.neighbors(0) == [1] and dec.neighbors(1) == [0]


def test_registry():
    assert "cdt" in available_kinds()
    with pytest.raises(ValueError):
        decompose(None, kind="nope")
    with pytest.raises(ValueError):
        register("cdt", lambda inst: None)

    @register("_dummy_test_kind")
    def _dummy(inst, scale=1.0):
        return Decomposition([ConvexRegion.from_box(0, 0, scale, scale)], [], "_dummy_test_kind", EPS)

    assert decompose(None, kind="_dummy_test_kind", scale=2.0).total_area() == pytest.approx(4.0)
