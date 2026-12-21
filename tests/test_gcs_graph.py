"""W3-B2: GCS graph construction (s/t attachment, directed edges, edge blocks)."""

import numpy as np
import pytest

from gcsplan.decomp import decompose
from gcsplan.gcs import attach, build_gcs_graph, build_region_graph
from gcsplan.instances import generate, load_trap

MAPS = [("random_convex", 10 + s, s) for s in range(10)] + [("random_nonconvex", 20 + s, s) for s in range(10)]


@pytest.mark.parametrize("fam,size,seed", MAPS, ids=[f"{f}-{n}-{s}" for f, n, s in MAPS])
def test_start_goal_located(fam, size, seed):
    inst = generate(fam, size, seed)
    dec = decompose(inst, kind="cdt")
    g = build_gcs_graph(dec, inst.start, inst.goal)
    assert g.start_regions and g.goal_regions
    assert g.start_regions == dec.locator().locate_all(inst.start)
    assert g.goal_regions == dec.locator().locate_all(inst.goal)
    for r in g.start_regions:
        assert dec.regions[r].contains(inst.start, dec.eps)
    for r in g.goal_regions:
        assert dec.regions[r].contains(inst.goal, dec.eps)
    # every other region misses the point
    others = set(range(dec.n_regions)) - set(g.start_regions)
    assert not any(dec.regions[r].contains(inst.start, dec.eps) for r in others)
    # edge blocks
    assert g.n_edges == 2 * len(dec.adjacency) + len(g.start_regions) + len(g.goal_regions)
    assert np.all(g.tail[g.source_edges] == g.s)
    assert list(g.head[g.source_edges]) == g.start_regions
    assert np.all(g.head[g.target_edges] == g.t)
    assert list(g.tail[g.target_edges]) == g.goal_regions
    assert g.reachable()


def test_directed_edges_both_ways():
    inst = generate("random_convex", 20, 1)
    dec = decompose(inst, kind="cdt")
    g = build_gcs_graph(dec, inst.start, inst.goal)
    rr = g.region_edges
    pairs = set(zip(g.tail[rr].tolist(), g.head[rr].tolist()))
    for a in dec.adjacency:
        assert (a.i, a.j) in pairs and (a.j, a.i) in pairs
        e = g.edge_id(a.i, a.j)
        np.testing.assert_array_equal(g.facet(e), a.facet)
    assert len(pairs) == 2 * len(dec.adjacency)
    assert g.facet(g.source_edges.start) is None


def test_start_on_shared_edge_attaches_to_all():
    # maze start/goal lie exactly on a CDT diagonal (docs/review_queue.md)
    hits = 0
    for seed in range(3):
        inst = generate("maze", 6, seed)
        dec = decompose(inst, kind="cdt")
        g = build_gcs_graph(dec, inst.start, inst.goal)
        hits += len(g.start_regions) >= 2
        assert g.reachable()
    assert hits >= 1


def test_enclosed_goal_unreachable():
    inst = load_trap("enclosed_goal")
    g = build_gcs_graph(decompose(inst, kind="cdt"), inst.start, inst.goal)
    assert g.start_regions and g.goal_regions
    assert not g.reachable()


def test_point_outside_free_space():
    inst = generate("random_convex", 10, 0)
    dec = decompose(inst, kind="cdt")
    inside_obstacle = np.asarray(inst.obstacles[0].vertices).mean(axis=0)  # convex obstacle
    g = build_gcs_graph(dec, inside_obstacle, inst.goal)
    assert g.start_regions == []
    assert not g.reachable()


def test_region_graph_reused_across_queries():
    # offline region graph built once; attach() per query gives the same graph as build_gcs_graph
    inst = generate("random_nonconvex", 20, 2)
    dec = decompose(inst, kind="cdt")
    rg = build_region_graph(dec)
    assert rg.n_region_edges == 2 * len(dec.adjacency) and rg.stats["graph_build_time_s"] > 0
    tail0 = rg.tail.copy()
    for s_pt, g_pt in ((inst.start, inst.goal), (inst.goal, inst.start)):
        g = attach(rg, s_pt, g_pt)
        ref = build_gcs_graph(dec, s_pt, g_pt)
        np.testing.assert_array_equal(g.tail, ref.tail)
        np.testing.assert_array_equal(g.head, ref.head)
        np.testing.assert_array_equal(g.adj_index, ref.adj_index)
        assert g.start_regions == ref.start_regions and g.goal_regions == ref.goal_regions
        assert g.stats["attach_time_s"] > 0
        assert g.stats["graph_build_time_s"] == rg.stats["graph_build_time_s"]
    np.testing.assert_array_equal(rg.tail, tail0)  # attach never modifies the region graph
    assert {"graph_build_time_s", "attach_time_s"} <= set(ref.stats)
