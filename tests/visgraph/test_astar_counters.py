"""A* instrumentation (W4-A2): exact counters on a 3-obstacle hand map.

Map (bounds [0,12]x[0,8]): s=(1,3), g=(11,3),
A = triangle (5,1),(7,1),(6,6)   labels (0,0),(0,1),(0,2)
B = triangle (1,6),(3,6),(2,7.5) labels (1,0),(1,1),(1,2)
C = triangle (9,.5),(11,.5),(10,2) labels (2,0),(2,1),(2,2)

Hand trace, h = Euclidean distance to g, f = g + h:

1. pop s (g=0). Tests 4 edges: (0,0) f=sqrt20+sqrt40=10.797, (0,2)
   f=2*sqrt34=11.662, (1,0) f=3+sqrt109=13.440, (1,1) f=sqrt13+sqrt73=12.150.
   4 pushes (5 incl. s).
2. pop (0,0) (g=4.472). Tests 6 edges: (0,1) g=6.472 f=10.944 push;
   (2,0) g=4.472+sqrt16.25=8.503 f=11.705 push; (0,2), (1,0), (1,1), s no
   improvement. pushes=7, edges=10.
3. pop (0,1) (g=6.472). Tests 5 edges: (2,2) g=6.472+sqrt10=9.634
   f=9.634+sqrt2=11.048 push; g g=10.944 f=10.944 push; (0,0), (0,2) and
   (2,0) (6.472+2.062=8.534 > 8.503) no. pushes=9, edges=15.
4. pop g (f=10.944 < 11.048): done, not scanned.

=> expanded=4, pushes=9, edges_relaxed=15, path s,(0,0),(0,1),g,
   L* = sqrt20 + 2 + sqrt20 = 2 + 4*sqrt5.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from gcsplan.geometry.types import Instance, Polygon
from gcsplan.instances import generate
from gcsplan.visgraph import astar, build_visgraph_naive, build_visgraph_sweep, optimal_length

P = Polygon.from_list


def _hand_map() -> Instance:
    return Instance(
        bounds=(0, 0, 12, 8),
        obstacles=[
            P([[5, 1], [7, 1], [6, 6]]),
            P([[1, 6], [3, 6], [2, 7.5]]),
            P([[9, 0.5], [11, 0.5], [10, 2]]),
        ],
        start=[1, 3],
        goal=[11, 3],
    )


def _deg(vg, label) -> int:
    return len(vg.adj[vg.labels.index(label)])


def test_hand_map_visibility_degrees():
    # Degrees used in the hand trace (checked by drawing the map).
    vg = build_visgraph_sweep(_hand_map())
    assert vg.edge_set() == build_visgraph_naive(_hand_map()).edge_set()
    assert _deg(vg, "s") == 4
    assert _deg(vg, (0, 0)) == 6
    assert _deg(vg, (0, 1)) == 5


@pytest.mark.parametrize("builder", [build_visgraph_sweep, build_visgraph_naive])
def test_exact_counts_on_hand_map(builder):
    vg = builder(_hand_map())
    r = astar(vg.adj, vg.coords, vg.s, vg.g)
    assert [vg.labels[i] for i in r.path] == ["s", (0, 0), (0, 1), "g"]
    assert r.length == pytest.approx(2 + 4 * math.sqrt(5), abs=1e-12)
    assert (r.expanded, r.pushes, r.edges_relaxed) == (4, 9, 15)
    assert r.counters() == {"expanded": 4, "pushes": 9, "edges_relaxed": 15}


def test_oracle_stats_carry_counters():
    L, _, st = optimal_length(_hand_map(), use_cache=False)
    assert L == pytest.approx(2 + 4 * math.sqrt(5), abs=1e-12)
    assert (st["expanded"], st["pushes"], st["edges_relaxed"]) == (4, 9, 15)


def test_dijkstra_counts_on_tiny_graph():
    # Path graph 0-1-2 plus a dead end 0-3; h = 0 (Dijkstra).
    pts = np.array([[0, 0], [1, 0], [2, 0], [0, 5]], dtype=float)
    adj = {0: [(1, 1.0), (3, 5.0)], 1: [(0, 1.0), (2, 1.0)], 2: [(1, 1.0)], 3: [(0, 5.0)]}
    r = astar(adj, pts, 0, 2, heuristic=lambda v: 0.0)
    # pop 0 (2 edges, push 1 and 3), pop 1 (2 edges, push 2), pop 2.
    assert (r.expanded, r.pushes, r.edges_relaxed) == (3, 4, 4)


def test_counter_invariants_on_random_maps():
    for seed in range(10):
        inst = generate("random_convex" if seed % 2 else "random_nonconvex", 20, seed)
        vg = build_visgraph_sweep(inst)
        r = astar(vg.adj, vg.coords, vg.s, vg.g)
        assert r.pushes >= r.expanded
        assert r.edges_relaxed >= r.pushes - 1  # every push after s follows an edge test
        assert r.edges_relaxed <= 2 * vg.n_edges * r.expanded
