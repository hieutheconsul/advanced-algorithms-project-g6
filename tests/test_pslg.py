"""Tests for gcsplan.decomp.pslg (W2-B1)."""

import numpy as np
import pytest
from shapely.geometry import Point

from decomp_fixtures import HAND_MADE, L_OBS, U_OBS, maze, several, u_shape
from gcsplan.decomp.pslg import BOUNDARY, instance_to_pslg, triangle_input
from gcsplan.geometry import Instance, eps_for


def _segment_set(pslg):
    v = pslg["vertices"]
    return {tuple(sorted((tuple(v[a]), tuple(v[b])))) for a, b in pslg["segments"]}


def test_nonconvex_round_trip():
    inst = u_shape()
    p = instance_to_pslg(inst)
    # 4 box corners + 8 obstacle vertices, 4 box edges + 8 obstacle edges
    assert p["vertices"].shape == (12, 2)
    assert p["segments"].shape == (12, 2)
    # every obstacle vertex maps back to (obstacle_id, vertex_id)
    for i, (oid, vid) in enumerate(p["vertex_source"]):
        if oid == BOUNDARY:
            continue
        assert np.array_equal(p["vertices"][i], inst.obstacles[oid].vertices[vid])
    # the obstacle boundary is recovered exactly from the segments
    segs = _segment_set(p)
    poly = inst.obstacles[0].vertices
    for k in range(len(poly)):
        e = tuple(sorted((tuple(poly[k]), tuple(poly[(k + 1) % len(poly)]))))
        assert e in segs
    assert np.array_equal(p["segment_source"], [BOUNDARY] * 4 + [0] * 8)


@pytest.mark.parametrize("make", HAND_MADE)
def test_hole_points_strictly_inside(make):
    inst = make()
    p = instance_to_pslg(inst)
    eps = eps_for(inst)
    assert p["holes"].shape == (inst.n_obstacles, 2)
    for obs, h in zip(inst.obstacles, p["holes"]):
        sp = obs.to_shapely()
        assert sp.contains(Point(h))
        assert sp.exterior.distance(Point(h)) > eps


def test_centroid_would_fail_for_u_shape():
    # justification for representative_point(): the U's centroid is outside it
    sp = u_shape().obstacles[0].to_shapely()
    assert not sp.contains(sp.centroid)


def test_box_edge_split_at_touching_obstacle():
    p = instance_to_pslg(several())
    segs = _segment_set(p)
    # the left box edge x=0 is split at (0,7) and (0,8); the piece (0,7)-(0,8) is shared
    assert ((0.0, 7.0), (0.0, 8.0)) in segs
    assert ((0.0, 0.0), (0.0, 7.0)) in segs
    assert ((0.0, 0.0), (0.0, 10.0)) not in segs


def test_partial_shared_edge_split_and_deduplicated():
    p = instance_to_pslg(several())
    segs = _segment_set(p)
    # L top edge (5,2)-(8,2) and the square's bottom (6,2)-(7,2)
    assert ((6.0, 2.0), (7.0, 2.0)) in segs
    assert ((5.0, 2.0), (6.0, 2.0)) in segs
    assert ((7.0, 2.0), (8.0, 2.0)) in segs
    assert ((5.0, 2.0), (8.0, 2.0)) not in segs
    # no segment appears twice, no zero-length segment
    s = np.sort(p["segments"], axis=1)
    assert len(np.unique(s, axis=0)) == len(s)
    assert np.all(s[:, 0] != s[:, 1])


def test_coincident_vertices_merged():
    p = instance_to_pslg(several())
    v = p["vertices"]
    assert len(np.unique(v, axis=0)) == len(v)
    # (7,7) is a corner of two obstacles but appears once, sourced from the first
    i = int(np.flatnonzero(np.all(v == [7.0, 7.0], axis=1))[0])
    assert tuple(p["vertex_source"][i]) == (4, 2)


def test_no_segment_passes_through_a_vertex():
    for make in (several, maze):
        p = instance_to_pslg(make())
        v = p["vertices"]
        eps = eps_for(make())
        for a, b in p["segments"]:
            d = v[b] - v[a]
            L = np.hypot(*d)
            w = v - v[a]
            t = (w @ d) / L**2
            dist = np.abs(d[0] * w[:, 1] - d[1] * w[:, 0]) / L
            inner = (dist <= eps) & (t * L > eps) & (t * L < L - eps)
            assert not inner.any()


def test_triangle_input_strips_extra_keys_and_empty_holes():
    inst = Instance(bounds=(0, 0, 1, 1), obstacles=[], start=(0.2, 0.2), goal=(0.8, 0.8))
    t = triangle_input(instance_to_pslg(inst))
    assert set(t) == {"vertices", "segments"}
    t2 = triangle_input(instance_to_pslg(u_shape()))
    assert set(t2) == {"vertices", "segments", "holes"}


def test_l_obstacle_vertices_present():
    inst = Instance(bounds=(0, 0, 10, 10), obstacles=[L_OBS, [[8, 8], [9, 8], [9, 9]]], start=(1, 1), goal=(9.5, 1))
    p = instance_to_pslg(inst)
    for oid, obs in enumerate(inst.obstacles):
        for vid, q in enumerate(obs.vertices):
            rows = np.flatnonzero(np.all(p["vertices"] == q, axis=1))
            assert len(rows) == 1
            assert tuple(p["vertex_source"][rows[0]]) == (oid, vid)
    assert U_OBS  # silence unused import linters
