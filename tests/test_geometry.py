"""Tests for the geometry kernel: predicates (W2-A2), visibility (W2-A3), cleanup (W2-A4)."""

from __future__ import annotations

import math

import numpy as np
import pytest
from shapely.geometry import LineString, Point
from shapely.geometry import Polygon as SPoly

from gcsplan.geometry import (
    BOUNDARY,
    INSIDE,
    OUTSIDE,
    Instance,
    Polygon,
    SegmentRelation,
    check_instance,
    clean_instance,
    clean_polygon,
    clean_vertices,
    cross,
    eps_for,
    on_segment,
    orient,
    point_in_polygon,
    point_is_free,
    point_segment_distance,
    polygons_overlap,
    polygons_touch,
    segment_crosses_interior,
    segment_in_bounds,
    segment_intersection,
    segment_is_free,
    segments_intersect,
    validate_instance,
)

SCALE = 100.0 * math.sqrt(2.0)
EPS = eps_for(SCALE)  # ~1.4e-7, as for a [0,100]^2 map

SQUARE = [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]]
# Non-convex "C"/"U" shape opening upwards: notch x in (2, 4), y in (2, 6]
U_SHAPE = [[0.0, 0.0], [6.0, 0.0], [6.0, 6.0], [4.0, 6.0], [4.0, 2.0], [2.0, 2.0], [2.0, 6.0], [0.0, 6.0]]
TRI = [[0.0, 0.0], [4.0, 0.0], [0.0, 4.0]]


# =========================================================================== #
# predicates
# =========================================================================== #
class TestOrient:
    def test_basic_signs(self):
        assert orient((0, 0), (1, 0), (0, 1), EPS) == 1
        assert orient((0, 0), (1, 0), (0, -1), EPS) == -1
        assert orient((0, 0), (1, 0), (2, 0), EPS) == 0
        assert cross((0, 0), (1, 0), (0, 1)) == 1.0

    @pytest.mark.parametrize("sign", [1.0, -1.0])
    @pytest.mark.parametrize("t", [-0.5, 0.0, 0.3, 0.5, 1.0, 2.0])
    def test_near_collinear_1e12_is_collinear(self, sign, t):
        a, b = np.array([0.0, 0.0]), np.array([100.0, 100.0])
        normal = np.array([-1.0, 1.0]) / math.sqrt(2.0)
        c = a + t * (b - a) + sign * 1e-12 * SCALE * normal
        assert orient(a, b, c, EPS) == 0
        assert orient(b, a, c, EPS) == 0
        assert orient(c, a, b, EPS) == 0 or math.dist(c, a) <= EPS

    @pytest.mark.parametrize("sign", [1, -1])
    def test_above_eps_is_not_collinear(self, sign):
        a, b = (0.0, 0.0), (100.0, 100.0)
        normal = np.array([-1.0, 1.0]) / math.sqrt(2.0)
        c = np.array([50.0, 50.0]) + sign * 10 * EPS * normal
        assert orient(a, b, c, EPS) == sign
        assert orient(b, a, c, EPS) == -sign

    def test_random_perturbations(self):
        rng = np.random.default_rng(7)
        for _ in range(500):
            a, b = rng.uniform(0, 100, 2), rng.uniform(0, 100, 2)
            if np.linalg.norm(b - a) < 1.0:
                continue
            c = a + rng.uniform(-1, 2) * (b - a) + rng.uniform(-1, 1, 2) * 1e-12 * SCALE
            assert orient(a, b, c, EPS) == 0

    @pytest.mark.parametrize("k", [1e-6, 1.0, 1e6])
    def test_scale_invariance(self, k):
        eps = eps_for(SCALE * k)
        a, b = np.array([0.0, 0.0]) * k, np.array([100.0, 100.0]) * k
        near = np.array([50.0, 50.0 + 1e-12 * SCALE]) * k
        far = np.array([50.0, 50.0 + 1e-5 * SCALE]) * k
        assert orient(a, b, near, eps) == 0
        assert orient(a, b, far, eps) == 1

    def test_degenerate_base(self):
        assert orient((1, 1), (1, 1), (5, 7), EPS) == 0


class TestOnSegment:
    def test_cases(self):
        assert on_segment((0.5, 0.0), (0, 0), (1, 0), EPS)
        assert on_segment((0.0, 0.0), (0, 0), (1, 0), EPS)  # endpoint
        assert on_segment((0.5, 1e-12 * SCALE), (0, 0), (1, 0), EPS)
        assert not on_segment((1.5, 0.0), (0, 0), (1, 0), EPS)  # collinear but beyond
        assert not on_segment((0.5, 1e-3), (0, 0), (1, 0), EPS)
        assert point_segment_distance((2, 0), (0, 0), (1, 0)) == 1.0
        assert point_segment_distance((3, 4), (0, 0), (0, 0)) == 5.0


class TestPointInPolygon:
    def test_square(self):
        assert point_in_polygon((5, 5), SQUARE, EPS) == INSIDE
        assert point_in_polygon((1, 1), SQUARE, EPS) == OUTSIDE
        assert point_in_polygon((4, 5), SQUARE, EPS) == BOUNDARY
        assert point_in_polygon((4, 4), SQUARE, EPS) == BOUNDARY
        assert point_in_polygon((5, 4 + 1e-12 * SCALE), SQUARE, EPS) == BOUNDARY

    def test_ray_through_vertex(self):
        # Horizontal ray from (0,5) passes exactly through... use a diamond
        diamond = [[5, 3], [7, 5], [5, 7], [3, 5]]
        assert point_in_polygon((0, 5), diamond, EPS) == OUTSIDE  # ray through 2 vertices
        assert point_in_polygon((5, 5), diamond, EPS) == INSIDE  # ray through 1 vertex
        assert point_in_polygon((0, 7), diamond, EPS) == OUTSIDE  # ray through top vertex only

    def test_nonconvex(self):
        assert point_in_polygon((3, 4), U_SHAPE, EPS) == OUTSIDE  # in the notch
        assert point_in_polygon((1, 4), U_SHAPE, EPS) == INSIDE
        assert point_in_polygon((3, 1), U_SHAPE, EPS) == INSIDE
        assert point_in_polygon((3, 2), U_SHAPE, EPS) == BOUNDARY
        # ray from (1, 2) runs along the notch bottom edge
        assert point_in_polygon((1, 2), U_SHAPE, EPS) == INSIDE
        assert point_in_polygon((-1, 2), U_SHAPE, EPS) == OUTSIDE
        assert point_in_polygon((-1, 6), U_SHAPE, EPS) == OUTSIDE

    def test_polygon_object_and_cw(self):
        cw = SQUARE[::-1]
        assert point_in_polygon((5, 5), cw, EPS) == INSIDE
        assert point_in_polygon((5, 5), Polygon(SQUARE), EPS) == INSIDE

    def test_against_shapely_random(self):
        rng = np.random.default_rng(3)
        sp = SPoly(U_SHAPE)
        for _ in range(2000):
            p = rng.uniform(-1, 7, 2)
            loc = point_in_polygon(p, U_SHAPE, EPS)
            if sp.exterior.distance(Point(p)) <= 1e-6:
                continue
            assert (loc == INSIDE) == sp.contains(Point(p))


class TestSegmentIntersection:
    def test_kinds(self):
        R = SegmentRelation
        assert segment_intersection((0, 0), (2, 2), (0, 2), (2, 0), EPS) == R.PROPER
        assert segment_intersection((0, 0), (1, 0), (0, 1), (1, 1), EPS) == R.DISJOINT
        assert segment_intersection((0, 0), (2, 0), (1, 0), (1, 1), EPS) == R.TOUCH  # T-junction
        assert segment_intersection((0, 0), (1, 0), (1, 0), (2, 3), EPS) == R.TOUCH  # shared endpoint
        assert segment_intersection((0, 0), (2, 0), (1, 0), (3, 0), EPS) == R.OVERLAP
        assert segment_intersection((0, 0), (1, 0), (1, 0), (3, 0), EPS) == R.TOUCH  # collinear, end to end
        assert segment_intersection((0, 0), (1, 0), (2, 0), (3, 0), EPS) == R.DISJOINT  # collinear apart
        assert segment_intersection((2, 0), (3, 0), (0, 0), (1, 0), EPS) == R.DISJOINT
        assert segment_intersection((0, 0), (4, 0), (1, 0), (2, 0), EPS) == R.OVERLAP  # contained
        assert segment_intersection((1, 0), (2, 0), (0, 0), (4, 0), EPS) == R.OVERLAP  # shorter first
        assert segment_intersection((0, 0), (0, 0), (0, 0), (0, 0), EPS) == R.TOUCH  # two points
        assert segment_intersection((0, 0), (0, 0), (1, 1), (1, 1), EPS) == R.DISJOINT
        assert segment_intersection((0, 0), (1, 1e-12 * SCALE), (0.5, 0), (2, 0), EPS) == R.OVERLAP
        assert segments_intersect((0, 0), (2, 2), (0, 2), (2, 0), EPS)
        assert not segments_intersect((0, 0), (1, 0), (0, 1), (1, 1), EPS)


# =========================================================================== #
# visibility
# =========================================================================== #
class TestSegmentCrossesInterior:
    def test_proper_crossing(self):
        assert segment_crosses_interior((0, 5), (10, 5), SQUARE, EPS)
        assert segment_crosses_interior((5, 5), (10, 5), SQUARE, EPS)  # starts inside

    def test_disjoint(self):
        assert not segment_crosses_interior((0, 0), (10, 1), SQUARE, EPS)
        assert not segment_crosses_interior((0, 0), (1, 1), SQUARE, EPS)  # bbox reject

    def test_touching_vertex(self):
        # grazes the corner (6, 4): s=(1,1) -> (6,4) -> beyond on the same line
        assert not segment_crosses_interior((1, 1), (6, 4), SQUARE, EPS)
        assert not segment_crosses_interior((1, 1), (11, 7), SQUARE, EPS)
        # x + y = 8 grazes only the corner (4, 4)
        assert not segment_crosses_interior((2, 6), (6, 2), SQUARE, EPS)
        assert not segment_crosses_interior((0, 8), (8, 0), SQUARE, EPS)

    def test_touching_vertex_within_eps(self):
        d = 1e-12 * SCALE
        assert not segment_crosses_interior((1, 1 - d), (11, 7 - d), SQUARE, EPS)
        assert not segment_crosses_interior((1, 1 + d), (11, 7 + d), SQUARE, EPS)

    def test_through_vertex_into_interior(self):
        # line y = x enters at (4,4) and leaves at (6,6): through two vertices
        assert segment_crosses_interior((1, 1), (9, 9), SQUARE, EPS)
        # ends exactly at the far vertex: still inside along the diagonal
        assert segment_crosses_interior((4, 4), (6, 6), SQUARE, EPS)
        # enters through vertex (4,4) and ends inside
        assert segment_crosses_interior((2, 2), (5, 5), SQUARE, EPS)
        # enters through a vertex, leaves through an edge
        assert segment_crosses_interior((3, 3), (6, 5.5), SQUARE, EPS)

    def test_collinear_along_edge(self):
        assert not segment_crosses_interior((4, 0), (4, 10), SQUARE, EPS)  # along the left edge
        assert not segment_crosses_interior((4, 4), (4, 6), SQUARE, EPS)  # exactly the edge
        assert not segment_crosses_interior((4, 5), (4, 10), SQUARE, EPS)  # part of the edge
        assert not segment_crosses_interior((0, 4), (5, 4), SQUARE, EPS)
        d = 1e-12 * SCALE
        assert not segment_crosses_interior((4 + d, 0), (4 + d, 10), SQUARE, EPS)

    def test_along_edge_outside_and_inside(self):
        # a segment just outside, parallel to an edge
        assert not segment_crosses_interior((3.9, 0), (3.9, 10), SQUARE, EPS)
        # a segment just inside, parallel to an edge
        assert segment_crosses_interior((4.1, 0), (4.1, 10), SQUARE, EPS)

    def test_endpoint_on_boundary(self):
        assert not segment_crosses_interior((4, 5), (0, 5), SQUARE, EPS)  # leaves outwards
        assert segment_crosses_interior((4, 5), (5, 5), SQUARE, EPS)  # goes inwards
        assert not segment_crosses_interior((4, 5), (4, 5), SQUARE, EPS)  # point on boundary
        assert segment_crosses_interior((5, 5), (5, 5), SQUARE, EPS)  # point inside

    def test_square_edges_and_diagonals(self):
        v = SQUARE
        for i in range(4):
            assert not segment_crosses_interior(v[i], v[(i + 1) % 4], SQUARE, EPS)
        assert segment_crosses_interior(v[0], v[2], SQUARE, EPS)
        assert segment_crosses_interior(v[1], v[3], SQUARE, EPS)

    def test_nonconvex_diagonals(self):
        # U_SHAPE vertices: 0(0,0) 1(6,0) 2(6,6) 3(4,6) 4(4,2) 5(2,2) 6(2,6) 7(0,6)
        v = U_SHAPE
        # 3 -> 6: across the top of the notch: outside (through the notch)
        assert not segment_crosses_interior(v[3], v[6], U_SHAPE, EPS)
        # 2 -> 7: along the top, crosses the notch opening but also the arms' tops: on boundary/outside
        assert not segment_crosses_interior(v[2], v[7], U_SHAPE, EPS)
        # 4 -> 6: diagonal inside the notch (outside the polygon)
        assert not segment_crosses_interior(v[4], v[6], U_SHAPE, EPS)
        # 0 -> 5: interior diagonal (no edge crossed)
        assert segment_crosses_interior(v[0], v[5], U_SHAPE, EPS)
        # 5 -> 1: interior diagonal
        assert segment_crosses_interior(v[5], v[1], U_SHAPE, EPS)
        # 7 -> 5: interior diagonal of the left arm
        assert segment_crosses_interior(v[7], v[5], U_SHAPE, EPS)
        # 0 -> 2: crosses the notch: inside, outside, inside
        assert segment_crosses_interior(v[0], v[2], U_SHAPE, EPS)
        # 5 -> 4: notch bottom edge
        assert not segment_crosses_interior(v[5], v[4], U_SHAPE, EPS)

    def test_symmetry_and_shapely_random(self):
        rng = np.random.default_rng(11)
        sp = SPoly(U_SHAPE)
        verts = np.array(U_SHAPE)
        for _ in range(1500):
            # mix of random points and polygon vertices to hit degeneracies
            p = verts[rng.integers(8)] if rng.random() < 0.4 else rng.uniform(-1, 7, 2)
            q = verts[rng.integers(8)] if rng.random() < 0.4 else rng.uniform(-1, 7, 2)
            r1 = segment_crosses_interior(p, q, U_SHAPE, EPS)
            r2 = segment_crosses_interior(q, p, U_SHAPE, EPS)
            assert r1 == r2
            if np.allclose(p, q):
                continue
            ref = LineString([p, q]).relate_pattern(sp, "T********")
            assert r1 == ref, (p, q)

    def test_segment_is_free_and_bounds(self):
        inst = Instance(bounds=(0, 0, 10, 10), obstacles=[SQUARE], start=[1, 1], goal=[9, 9])
        assert not segment_is_free((1, 1), (9, 9), inst)
        assert segment_is_free((1, 1), (6, 4), inst)
        assert segment_is_free((0, 0), (10, 0), inst)  # along the box boundary
        assert not segment_is_free((1, 1), (11, 1), inst)  # leaves the box
        assert segment_in_bounds((0, 0), (10, 10), inst.bounds, EPS)
        assert not segment_in_bounds((0, -1), (10, 10), inst.bounds, EPS)
        assert segment_is_free((1, 1), (6, 4), inst, eps=1e-6)


# =========================================================================== #
# cleanup
# =========================================================================== #
def _random_convex(rng, cx, cy, r, k):
    # evenly spread angles keep vertices far from collinear
    ang = np.linspace(0, 2 * np.pi, k, endpoint=False) + rng.uniform(0, 2 * np.pi)
    rad = r * rng.uniform(0.6, 1.0, k)
    pts = np.column_stack([cx + rad * np.cos(ang), cy + rad * np.sin(ang)])
    return Polygon(SPoly(pts).convex_hull.exterior.coords[:-1])


class TestCleanup:
    def test_duplicates_and_collinear(self):
        noisy = [[0, 0], [0, 0], [1, 0], [2, 0], [2, 0], [2, 1], [2, 2], [1, 2], [0, 2], [0, 1], [0, 0]]
        out = clean_vertices(noisy, EPS)
        assert sorted(out) == [(0.0, 0.0), (0.0, 2.0), (2.0, 0.0), (2.0, 2.0)]

    def test_near_duplicate_and_spike(self):
        d = 1e-12 * SCALE
        noisy = [[0, 0], [d, 0], [2, 0], [2, 2], [3, 2], [2, 2 + d], [0, 2]]  # zero-width spike at (3,2)
        out = clean_vertices(noisy, EPS)
        assert len(out) == 4
        assert clean_polygon(noisy, EPS).area == pytest.approx(4.0)

    def test_degenerates(self):
        assert len(clean_vertices([[0, 0], [1, 0], [2, 0]], EPS)) < 3
        with pytest.raises(ValueError):
            clean_polygon(Polygon([[0, 0], [1, 0], [2, 0], [1, 1e-3]]).vertices[:3], EPS)

    def test_property_random_seeds(self):
        """200 seeds: insert duplicates and collinear points into convex polygons; cleanup restores them."""
        for seed in range(200):
            rng = np.random.default_rng(seed)
            k = int(rng.integers(3, 9))
            poly = _random_convex(rng, 50, 50, 20, k)
            v = poly.vertices
            noisy = []
            for i in range(len(v)):
                a, b = v[i], v[(i + 1) % len(v)]
                noisy.append(a)
                if rng.random() < 0.5:
                    noisy.append(a.copy())  # exact duplicate
                for t in np.sort(rng.uniform(0.05, 0.95, int(rng.integers(0, 3)))):
                    noisy.append(a + t * (b - a))  # collinear point on the edge
            shift = int(rng.integers(len(noisy)))
            noisy = noisy[shift:] + noisy[:shift]
            cleaned = clean_polygon(noisy, EPS)
            assert cleaned.k == poly.k
            assert {tuple(p) for p in cleaned.vertices} == {tuple(p) for p in v}
            assert cleaned.area == pytest.approx(poly.area, rel=1e-12)
            # point classification agrees with shapely, and start/goal validity follows it
            inst = Instance(bounds=(0, 0, 100, 100), obstacles=[cleaned], start=[1, 1], goal=[99, 99])
            sp = cleaned.to_shapely()
            for _ in range(20):
                p = rng.uniform(0, 100, 2)
                if sp.exterior.distance(Point(p)) < 1e-6:
                    continue
                assert point_is_free(p, inst) == (not sp.contains(Point(p)))
            for vert in cleaned.vertices:
                assert not point_is_free(vert, inst)  # on the boundary

    def test_clean_instance(self):
        inst = Instance(
            bounds=(0, 0, 10, 10),
            obstacles=[[[4, 4], [5, 4], [6, 4], [6, 6], [4, 6]]],
            start=[1, 1],
            goal=[9, 9],
            name="x",
            meta={"feasible": True},
        )
        c = clean_instance(inst)
        assert c.obstacles[0].k == 4 and c.name == "x" and c.meta == {"feasible": True}


class TestValidate:
    def _inst(self, obstacles, start=(1, 1), goal=(9, 9)):
        return Instance(bounds=(0, 0, 10, 10), obstacles=obstacles, start=start, goal=goal)

    def test_valid(self):
        inst = self._inst([SQUARE, [[7, 7], [8, 7], [8, 8]]])
        assert validate_instance(inst) == []
        check_instance(inst)

    def test_start_goal(self):
        assert any("inside obstacle 0" in m for m in validate_instance(self._inst([SQUARE], start=(5, 5))))
        assert any("boundary" in m for m in validate_instance(self._inst([SQUARE], goal=(4, 5))))
        assert any("outside the bounds" in m for m in validate_instance(self._inst([SQUARE], goal=(11, 5))))
        assert validate_instance(self._inst([SQUARE], start=(0, 0))) == []  # box corner is allowed
        with pytest.raises(ValueError, match="inside obstacle"):
            check_instance(self._inst([SQUARE], start=(5, 5)))

    def test_obstacle_outside_bounds(self):
        assert any("not inside the bounds" in m for m in validate_instance(self._inst([[[8, 8], [12, 8], [8, 9]]])))

    def test_overlap_cases(self):
        overlapping = [[5, 5], [7, 5], [7, 7], [5, 7]]
        assert polygons_overlap(SQUARE, overlapping, EPS)
        assert any("overlapping" in m for m in validate_instance(self._inst([SQUARE, overlapping])))
        nested = [[4.5, 4.5], [5.5, 4.5], [5.5, 5.5], [4.5, 5.5]]
        assert polygons_overlap(SQUARE, nested, EPS)
        assert polygons_overlap(nested, SQUARE, EPS)
        assert polygons_overlap(SQUARE, SQUARE, EPS)  # duplicate
        assert polygons_overlap(SQUARE, [[4, 4], [6, 4], [6, 6]], EPS)  # nested, sharing edges
        cross_shape = [[3, 4.5], [7, 4.5], [7, 5.5], [3, 5.5]]  # no vertex inside the other
        assert polygons_overlap(SQUARE, cross_shape, EPS)

    def test_touching(self):
        edge_touch = [[6, 4], [8, 4], [8, 6], [6, 6]]
        corner_touch = [[6, 6], [8, 6], [8, 8]]
        far = [[8, 8], [9, 8], [9, 9]]
        for other in (edge_touch, corner_touch):
            assert not polygons_overlap(SQUARE, other, EPS)
            assert polygons_touch(SQUARE, other, EPS)
            inst = self._inst([SQUARE, other], goal=(9.5, 1))
            assert validate_instance(inst) == []  # schema: touching closures allowed
            assert any("touch" in m for m in validate_instance(inst, allow_touching=False))
        assert not polygons_touch(SQUARE, far, EPS)
        assert not polygons_touch(SQUARE, [[6.5, 4], [8, 4], [8, 5]], EPS)  # bbox overlap, apart
