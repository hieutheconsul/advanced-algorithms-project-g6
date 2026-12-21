"""Tests for gcsplan.gcs.fpp_lite (W5-B6): FPP-lite on box covers and exact partitions."""

from __future__ import annotations

import math

import numpy as np
import pytest

from decomp_fixtures import empty, l_shape, maze, several, square
from gcsplan.decomp import decompose
from gcsplan.gcs import build_gcs_graph, solve_restriction
from gcsplan.gcs.fpp_lite import build_line_graph, fpp_lite
from gcsplan.visgraph.oracle import optimal_length


def _graph(inst, kind, **kw):
    return build_gcs_graph(decompose(inst, kind=kind, **kw), inst.start, inst.goal)


def _segments_in_regions(g, res, tol=1e-7):
    wp = res.waypoints
    assert len(wp) == len(res.regions) + 1
    for i, r in enumerate(res.regions):
        reg = g.region(r)
        assert reg.contains(wp[i], eps=tol) and reg.contains(wp[i + 1], eps=tol)


@pytest.mark.parametrize("make", [square, l_shape, several, maze])
@pytest.mark.parametrize("kind,kw", [("hm", {}), ("cdt", {}), ("boxes", {"n_cells": 40})])
def test_path_valid_and_not_below_optimum(make, kind, kw):
    inst = make()
    g = _graph(inst, kind, **kw)
    res = fpp_lite(g)
    if not g.reachable():
        assert res.status == "disconnected"
        return
    assert res.status == "found"
    _segments_in_regions(g, res)
    lstar, _, _ = optimal_length(inst, use_cache=False)
    assert res.length >= lstar - 1e-6
    # the returned length is the polyline length
    assert res.length == pytest.approx(float(np.linalg.norm(np.diff(res.waypoints, axis=0), axis=1).sum()))
    # and equals the restriction along its own region sequence
    assert res.length == pytest.approx(solve_restriction(g, res.regions).UB, rel=1e-6)
    assert 1 <= res.n_iter <= 10
    assert res.history[0] >= res.length - 1e-12  # best of the iterations


def test_exact_partition_free_space_reaches_optimum_on_empty_map():
    inst = empty()
    res = fpp_lite(_graph(inst, "hm"))
    assert res.length == pytest.approx(math.dist(inst.start, inst.goal))


def test_disconnected_start_outside_cover():
    inst = maze()
    g = _graph(inst, "boxes", n_cells=2)  # cells too coarse: start/goal uncovered
    assert not g.reachable()
    assert fpp_lite(g).status == "disconnected"


def test_line_graph_structure_and_reuse():
    inst = l_shape()
    g = _graph(inst, "boxes", n_cells=20)
    lg = build_line_graph(g)
    assert len(lg.pairs) == len(g.decomposition.adjacency)
    # nodes sharing region r are pairwise connected with label r
    for k, nb in enumerate(lg.nbrs):
        for other, r in nb:
            assert r in lg.pairs[k] and r in lg.pairs[other]
    a = fpp_lite(g, line_graph=lg)
    b = fpp_lite(g)
    assert a.length == pytest.approx(b.length)
    assert a.offline_time_s == lg.build_time_s
