"""OMPL PRMstar cross-check (W4-C2); skipped when OMPL is not installed."""

from __future__ import annotations

import math

import numpy as np
import pytest

from gcsplan.crosscheck.prm_ompl import KernelChecker, summarize
from gcsplan.geometry import Instance, segment_is_free
from gcsplan.instances import generate


def _wall() -> Instance:
    # vertical wall with a gap above it: s and g on both sides
    return Instance(bounds=[0, 0, 10, 10], obstacles=[[[4, 0], [6, 0], [6, 8], [4, 8]]], start=[1, 1], goal=[9, 1])


def test_kernel_checker_matches_kernel():
    inst = generate("random_nonconvex", 40, 0)
    chk = KernelChecker(inst)
    g = np.random.default_rng(0)
    pts = g.uniform(0, 100, size=(300, 4))
    for px, py, qx, qy in pts:
        assert chk.segment_free(px, py, qx, qy) == segment_is_free((px, py), (qx, qy), inst)
    w = _wall()
    c = KernelChecker(w)
    assert c.point_valid(1, 1) and not c.point_valid(5, 4)
    assert c.point_valid(4, 4)  # on the boundary: touching is allowed
    assert not c.point_valid(-1, 4)


def test_summarize():
    rows = [
        {"map": "m", "method": "x", "seed": s, "L_star": 2.0, "cost_ratio": r, "found": math.isfinite(r),
         "n_samples": 10, "n_edges": 5, "collision_checks": 7, "time_s": 0.1}
        for s, r in enumerate([1.0, 1.1, 1.2, math.inf])
    ]
    (t,) = summarize(rows)
    assert t["median_cost_ratio"] == pytest.approx(1.15)
    assert t["success_rate"] == 0.75 and t["n_seeds"] == 4


def test_ompl_prmstar_runs():
    pytest.importorskip("ompl")
    from gcsplan.crosscheck.prm_ompl import ompl_prmstar, ours_prmstar

    w = _wall()
    l_star = 2 * math.hypot(4 - 1, 8 - 1) + 2  # around the wall top
    o = ompl_prmstar(w, 0.3, seed=1)
    r = ours_prmstar(w, 0.3, seed=1)
    for res in (o, r):
        assert res["found"]
        assert res["length"] >= l_star - 1e-9
        assert res["length"] < 1.15 * l_star
    assert o["n_samples"] > 50 and o["collision_checks"] > 0
