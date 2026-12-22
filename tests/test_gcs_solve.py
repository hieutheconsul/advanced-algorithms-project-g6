"""W3-B5: solve_gcs end to end and its stats dict (offline/online split)."""

import math

import numpy as np

from gcsplan.gcs import solve_gcs
from gcsplan.instances import generate, load_trap

FIELDS = {
    "LB", "UB", "path", "regions", "gap", "feasible", "status", "reason", "n_regions", "n_edges",
    "decomp_time_s", "graph_build_time_s", "attach_time_s", "model_build_time_s", "compile_time_s", "solve_time_s",
    "restriction_time_s", "kind", "constraints_on", "rounding", "n_candidates",
}


def test_fields_and_gap():
    inst = generate("random_nonconvex", 20, 3)
    out = solve_gcs(inst)
    assert FIELDS <= set(out)
    assert out["status"] == "optimal" and out["feasible"]
    assert out["gap"] == (out["UB"] - out["LB"]) / out["LB"]
    assert out["gap"] >= -1e-8
    for k in ("decomp_time_s", "graph_build_time_s", "attach_time_s", "model_build_time_s", "compile_time_s",
              "solve_time_s", "restriction_time_s"):
        assert out[k] > 0
    assert out["n_regions"] > 0 and out["n_edges"] >= 2 * 1 + 2
    path = out["path"]
    np.testing.assert_array_equal(path[0], inst.start)
    np.testing.assert_array_equal(path[-1], inst.goal)
    assert math.isclose(np.linalg.norm(np.diff(path, axis=0), axis=1).sum(), out["UB"], rel_tol=1e-12)


def test_greedy_rounding_option():
    inst = generate("random_convex", 15, 2)
    a = solve_gcs(inst, rounding="greedy")
    b = solve_gcs(inst, rounding="flow")
    assert a["n_candidates"] == 1
    assert b["UB"] <= a["UB"] + 1e-9


def test_enclosed_goal():
    out = solve_gcs(load_trap("enclosed_goal"))
    assert out["status"] == "disconnected" and not out["feasible"]
    assert out["LB"] == math.inf and out["UB"] == math.inf and out["path"] is None and out["reason"]


def test_maze_start_on_shared_edge():
    from gcsplan.visgraph import shortest_path_naive

    inst = generate("maze", 6, 0)
    out = solve_gcs(inst)
    L, _, _ = shortest_path_naive(inst)
    assert abs(out["UB"] - L) < 1e-6
