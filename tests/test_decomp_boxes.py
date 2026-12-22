"""Axis-aligned box cover tests (W4-B5).

Checks: every box is obstacle-free (shapely, interiors), the boxes cover exactly
the free cells, coverage is reported and non-decreasing on nested grids
(n -> 2n), partition mode is interior-disjoint, corner-only contacts are not
edges by default, and GCS on boxes gives ``UB >= L*``.

Finding (logged, not fixed): on the ``narrow_gap`` trap (gap 1 in a 100 x 100
map) the cover misses the gap for ``n_cells <= 128`` (cell >= 0.78), so start
and goal are **disconnected** although L* = 100.34 exists (false
infeasibility); at ``n_cells = 256`` the gap is covered and UB = 100.56.
"""

import math

import numpy as np
import pytest
import shapely

from decomp_fixtures import HAND_MADE, random_grid
from gcsplan.decomp import available_kinds, box_decomposition, decompose
from gcsplan.gcs import solve_gcs
from gcsplan.geometry import Instance
from gcsplan.instances import TRAP_NAMES, generate, load_trap
from gcsplan.visgraph.oracle import optimal_length

MAPS = (
    [m() for m in HAND_MADE]
    + [random_grid(s) for s in range(5)]
    + [generate(f, n, s) for f in ("random_convex", "random_nonconvex") for n in (20, 80) for s in range(3)]
    + [generate("maze", 6, s) for s in range(3)]
    + [load_trap(t) for t in TRAP_NAMES]
)
IDS = [m.name for m in MAPS]
MODES = ("maximal", "partition")


def _obstacle_free(inst, dec):
    for r in dec.regions:
        g = r.to_shapely()
        for o in inst.obstacles:
            assert not g.relate_pattern(o.to_shapely(), "T********")


def test_registered():
    assert "boxes" in available_kinds()


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("inst", MAPS, ids=IDS)
def test_boxes_obstacle_free_and_cover_free_cells(inst, mode):
    dec = decompose(inst, kind="boxes", n_cells=24, mode=mode)
    assert dec.kind == "boxes" and not dec.exact
    _obstacle_free(inst, dec)
    s = dec.stats
    assert 0.0 <= s["coverage"] <= 1.0 + 1e-9
    union = shapely.union_all([r.to_shapely() for r in dec.regions]) if dec.regions else shapely.Polygon()
    assert math.isclose(union.area, s["covered_area"], rel_tol=1e-9, abs_tol=1e-12)
    assert s["start_covered"] == (dec.locator().locate(inst.start) is not None)
    if mode == "partition":
        assert math.isclose(dec.total_area(), s["covered_area"], rel_tol=1e-9, abs_tol=1e-12)
        assert all(e.kind == "facet" for e in dec.adjacency)


@pytest.mark.parametrize("inst", MAPS[:10], ids=IDS[:10])
def test_coverage_nondecreasing_on_nested_grids(inst):
    cov = [decompose(inst, kind="boxes", n_cells=n).stats["coverage"] for n in (8, 16, 32, 64)]
    assert all(b >= a - 1e-12 for a, b in zip(cov, cov[1:])), cov


def test_h_parameter():
    inst = Instance(bounds=(0, 0, 10, 5), obstacles=[], start=(1, 1), goal=(9, 4))
    dec = box_decomposition(inst, h=1.0)
    assert (dec.stats["nx"], dec.stats["ny"]) == (10, 5)
    assert dec.n_regions == 1 and math.isclose(dec.stats["coverage"], 1.0)
    with pytest.raises(ValueError):
        box_decomposition(inst, h=1.0, n_cells=4)
    with pytest.raises(ValueError):
        box_decomposition(inst, mode="bogus")


def test_corner_touch_not_an_edge():
    # one obstacle occupying the lower-left and upper-right quadrant cells of a 2x2 grid
    inst = Instance(
        bounds=(0, 0, 2, 2),
        obstacles=[[[0, 0], [1, 0], [1, 1], [0, 1]], [[1, 1], [2, 1], [2, 2], [1, 2]]],
        start=(1.5, 0.5),
        goal=(0.5, 1.5),
    )
    dec = box_decomposition(inst, n_cells=2)
    assert dec.n_regions == 2 and dec.adjacency == []
    dec2 = box_decomposition(inst, n_cells=2, include_point_contacts=True)
    assert [e.kind for e in dec2.adjacency] == ["point"]
    assert solve_gcs(inst, kind="boxes", decomp_kw={"n_cells": 2})["status"] == "disconnected"


def test_start_not_covered_reported():
    # start sits in a cell grazed by an obstacle: not attached to the nearest box
    inst = Instance(
        bounds=(0, 0, 10, 10), obstacles=[[[4, 4], [6, 4], [6, 6], [4, 6]]], start=(3.9, 3.9), goal=(9.5, 9.5)
    )
    dec = box_decomposition(inst, n_cells=4)
    assert not dec.stats["start_covered"] and dec.stats["goal_covered"]
    assert solve_gcs(inst, kind="boxes", decomp_kw={"n_cells": 4})["status"] == "disconnected"


def test_narrow_gap_under_cover():
    """Finding: coarse grids lose the gap (false infeasibility); fine grids recover it."""
    inst = load_trap("narrow_gap")
    L, _, _ = optimal_length(inst)
    assert math.isfinite(L)
    for n in (16, 32, 64, 128):
        out = solve_gcs(inst, kind="boxes", decomp_kw={"n_cells": n})
        assert out["status"] == "disconnected" and math.isinf(out["UB"]), n
    out = solve_gcs(inst, kind="boxes", decomp_kw={"n_cells": 256})
    assert out["feasible"] and L - 1e-6 <= out["UB"] <= 1.01 * L


GCS_MAPS = (
    [generate(f, n, s) for f in ("random_convex", "random_nonconvex") for n in (20, 50) for s in range(3)]
    + [generate("maze", 6, s) for s in range(2)]
    + [random_grid(1), load_trap("spiral")]
)


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("inst", GCS_MAPS, ids=[m.name for m in GCS_MAPS])
def test_gcs_ub_at_least_lstar(inst, mode):
    L, _, _ = optimal_length(inst)
    out = solve_gcs(inst, kind="boxes", decomp_kw={"n_cells": 48, "mode": mode})
    if out["feasible"]:
        assert out["UB"] >= L - 1e-6
        path = np.asarray(out["path"])
        line = shapely.LineString(path)
        for o in inst.obstacles:  # no crossing of an obstacle interior (shrunk by a tolerance)
            assert line.intersection(o.to_shapely().buffer(-1e-6 * inst.scale())).length == 0.0
    else:
        assert out["status"] == "disconnected"
