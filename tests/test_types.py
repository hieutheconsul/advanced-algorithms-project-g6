"""Tests for gcsplan.geometry.types and gcsplan.geometry.eps (W2-A1)."""

import json

import numpy as np
import pytest

from gcsplan.geometry import EPS_REL, SCHEMA_VERSION, Instance, Polygon, eps_for

SQUARE_CCW = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
SQUARE_CW = [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]]
L_SHAPE = [[0, 0], [3, 0], [3, 1], [1, 1], [1, 3], [0, 3]]  # non-convex, CCW, area 5


def make_instance(**kw):
    base = dict(
        bounds=(0.0, 0.0, 10.0, 10.0),
        obstacles=(
            Polygon.from_list([[2, 2], [4, 2], [4, 4], [2, 4]]),
            Polygon.from_list([[x + 6, y + 5] for x, y in L_SHAPE]),
        ),
        start=(0.5, 0.5),
        goal=(9.5, 9.5),
        family="test",
        seed=7,
        params={"n": 10, "k": [3, 4]},
        name="toy",
        meta={"feasible": True},
    )
    base.update(kw)
    return Instance(**base)


# ------------------------------------------------------------------ Polygon --
def test_ccw_input_kept():
    p = Polygon.from_list(SQUARE_CCW)
    assert p.vertices.tolist() == SQUARE_CCW
    assert p.signed_area == pytest.approx(1.0)


def test_cw_input_reversed_keeping_first_vertex():
    p = Polygon.from_list(SQUARE_CW)
    assert p.signed_area > 0
    assert p.vertices.tolist() == [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
    assert p == Polygon.from_list(SQUARE_CCW)


def test_area_positive_nonconvex():
    p = Polygon.from_list(L_SHAPE[::-1])
    assert p.area == pytest.approx(5.0)
    assert p.signed_area > 0
    assert p.to_shapely().area == pytest.approx(5.0)
    assert p.to_shapely().exterior.is_ccw


def test_closing_vertex_dropped():
    p = Polygon.from_list(SQUARE_CCW + [SQUARE_CCW[0]])
    assert p.k == 4


def test_edges_bbox_readonly():
    p = Polygon.from_list(SQUARE_CCW)
    e = p.edges()
    assert e.shape == (4, 2, 2)
    assert e[3].tolist() == [[0.0, 1.0], [0.0, 0.0]]
    assert p.bbox == (0.0, 0.0, 1.0, 1.0)
    with pytest.raises(ValueError):
        p.vertices[0, 0] = 5.0


@pytest.mark.parametrize(
    "pts",
    [
        [],
        [[0, 0], [1, 1]],
        [[0, 0], [1, 1], [0, 0]],  # closing duplicate -> 2 vertices
        [[0, 0], [1, 1], [2, 2]],  # collinear, zero area
        [[0, 0], [1, 0], [2, 1e-12]],  # near-zero area (relative)
        [[0, 0], [1, 1], [1, 0], [0, 1]],  # bow-tie, not simple
        [[0, 0], [1, 0], [float("nan"), 1]],
    ],
)
def test_invalid_polygon_raises(pts):
    with pytest.raises(ValueError):
        Polygon.from_list(pts)


def test_polygon_equality_and_hash():
    a = Polygon.from_list(SQUARE_CCW)
    b = Polygon.from_list([list(map(float, v)) for v in SQUARE_CCW])
    c = Polygon.from_list([[0, 0], [1, 0], [1, 1.5], [0, 1]])
    assert a == b and hash(a) == hash(b)
    assert a != c


# ----------------------------------------------------------------- Instance --
def test_instance_basic_queries():
    inst = make_instance()
    assert inst.n_vertices == 4 + 6
    pts, idx = inst.all_vertices()
    assert pts.shape == (10, 2) and idx.shape == (10, 2)
    assert idx[0].tolist() == [0, 0] and idx[4].tolist() == [1, 0] and idx[-1].tolist() == [1, 5]
    assert np.array_equal(pts[4], inst.obstacles[1].vertices[0])
    assert inst.scale() == pytest.approx(np.hypot(10, 10))


def test_json_round_trip_exact():
    inst = make_instance(
        obstacles=(Polygon.from_list([[0.1, 0.2], [1 / 3, 0.2], [0.3, np.pi / 7]]),),
        start=(1e-17, 2 / 3),
        goal=(9.999999999999998, 9.5),
    )
    text = json.dumps(inst.to_dict())
    back = Instance.from_dict(json.loads(text))
    assert back == inst
    assert back.to_dict() == inst.to_dict()
    assert Instance.from_json(inst.to_json()) == inst
    assert inst.to_json() == back.to_json()  # byte-identical canonical text


def test_to_dict_is_canonical_json_ready():
    d = make_instance().to_dict()
    assert d["schema"] == SCHEMA_VERSION == 1
    assert isinstance(d["obstacles"][0][0][0], float)
    assert isinstance(d["start"][0], float)
    # params tuples are normalised to lists at construction
    inst = make_instance(params={"k": (3, 4), "x": np.float64(0.5)})
    assert inst.params == {"k": [3, 4], "x": 0.5}


def test_from_dict_rejects_bad_schema_and_keys():
    d = make_instance().to_dict()
    with pytest.raises(ValueError):
        Instance.from_dict({**d, "schema": 2})
    with pytest.raises(ValueError):
        Instance.from_dict({**d, "obstacle": []})


def test_hash_stable_and_sensitive():
    inst = make_instance()
    h = inst.canonical_hash()
    assert len(h) == 40
    assert Instance.from_dict(json.loads(json.dumps(inst.to_dict()))).canonical_hash() == h
    # metadata does not change the hash
    assert make_instance(name="other", seed=99, meta={"feasible": False}).canonical_hash() == h
    # moving one vertex does
    moved = Polygon.from_list([[2, 2], [4, 2], [4, 4.0000001], [2, 4]])
    assert make_instance(obstacles=(moved, inst.obstacles[1])).canonical_hash() != h
    assert make_instance(goal=(9.5, 9.4)).canonical_hash() != h


def test_free_space_area_disjoint():
    inst = make_instance()
    expected = 100.0 - 4.0 - 5.0
    assert inst.free_space().area == pytest.approx(expected, abs=1e-12)
    empty = make_instance(obstacles=())
    assert empty.free_space().area == pytest.approx(100.0)


def test_instance_validation():
    with pytest.raises(ValueError):
        make_instance(bounds=(0, 0, 0, 10))
    with pytest.raises(ValueError):
        make_instance(start=(1, 2, 3))
    with pytest.raises(ValueError):
        make_instance(meta={"x": float("inf")})
    # raw vertex lists are promoted to Polygon (and CW reversed)
    inst = make_instance(obstacles=(SQUARE_CW,))
    assert inst.obstacles[0] == Polygon.from_list(SQUARE_CCW)


# ---------------------------------------------------------------------- EPS --
def test_eps_relative():
    assert EPS_REL == 1e-9
    inst = make_instance()
    assert eps_for(inst) == pytest.approx(1e-9 * np.hypot(10, 10))
    assert eps_for(100.0) == pytest.approx(1e-7)
    big = make_instance(bounds=(0, 0, 1000, 1000))
    assert eps_for(big) == pytest.approx(100 * eps_for(inst))
    with pytest.raises(ValueError):
        eps_for(0.0)
    with pytest.raises(TypeError):
        eps_for("x")
