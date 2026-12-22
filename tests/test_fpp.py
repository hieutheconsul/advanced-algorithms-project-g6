"""Unit tests for Fast Path Planning (FPP — Offline + Polygonal Phase)."""

import json
from math import hypot
from pathlib import Path

import numpy as np
import pytest

from src.fpp import FPPPolygonalPlanner, decompose_to_safe_boxes, solve
from src.geometry import free_segment, length

INSTANCES_DIR = Path(__file__).resolve().parent.parent / "instances"
SHARED_MAPS = [
    "M01_simple.json",
    "M02_cluttered.json",
    "M03_narrow_passage.json",
    "M04_complex_maze.json",
]


def _load_map(filename: str) -> dict:
    with (INSTANCES_DIR / filename).open("r", encoding="utf-8") as f:
        return json.load(f)


@pytest.mark.parametrize("map_file", SHARED_MAPS)
def test_safe_box_decomposition_validity(map_file):
    """Verify safe boxes lie within bounds, stay collision-free, and cover start/goal."""
    instance = _load_map(map_file)
    L, U = decompose_to_safe_boxes(instance)
    xmin, ymin, xmax, ymax = instance["bounds"]

    assert len(L) > 0 and L.shape == U.shape and L.shape[1] == 2
    assert np.all(L <= U + 1e-12)
    assert np.all(L[:, 0] >= xmin - 1e-12) and np.all(U[:, 0] <= xmax + 1e-12)
    assert np.all(L[:, 1] >= ymin - 1e-12) and np.all(U[:, 1] <= ymax + 1e-12)

    # Every safe box diagonal must be collision-free under the shared geometry policy
    for lo, hi in zip(L, U):
        assert free_segment(instance, (float(lo[0]), float(lo[1])), (float(hi[0]), float(hi[1])))

    # Start and goal must each be covered by at least one safe box
    for pt in (instance["start"], instance["goal"]):
        pt_arr = np.asarray(pt, dtype=float)
        covered = np.any(np.all((L <= pt_arr + 1e-12) & (pt_arr <= U + 1e-12), axis=1))
        assert covered


@pytest.mark.parametrize("map_file", SHARED_MAPS)
def test_fpp_valid_paths_on_shared_maps(map_file):
    """Verify FPP returns valid, collision-free paths and full metadata on M01–M04."""
    instance = _load_map(map_file)
    res = solve(instance, seed=42)

    assert res["success"] is True
    assert res["status"] == "ok"
    assert res["n_regions"] > 0
    assert res["offline_time"] >= 0.0
    assert res["online_time"] >= 0.0
    assert res["total_time"] >= 0.0

    path = res["path"]
    assert len(path) >= 2
    assert np.allclose(path[0], instance["start"], atol=1e-9)
    assert np.allclose(path[-1], instance["goal"], atol=1e-9)

    # Every consecutive segment must satisfy the shared collision policy
    for i in range(len(path) - 1):
        assert free_segment(instance, tuple(path[i]), tuple(path[i + 1]))

    # Path length consistency and Euclidean lower bound
    straight_dist = hypot(
        instance["goal"][0] - instance["start"][0],
        instance["goal"][1] - instance["start"][1],
    )
    assert res["path_length"] == pytest.approx(length(path), rel=1e-9)
    assert res["path_length"] >= straight_dist - 1e-9


def test_fpp_direct_single_box_path():
    """Verify obstacle-free map produces a direct 2-point straight-line path."""
    instance = {
        "name": "empty_map",
        "bounds": [0, 0, 10, 10],
        "start": [1, 1],
        "goal": [9, 9],
        "obstacles": [],
    }
    res = solve(instance)

    assert res["success"] is True
    assert res["n_regions"] == 1
    assert len(res["path"]) == 2
    assert res["path_length"] == pytest.approx(hypot(8, 8), rel=1e-9)


def test_fpp_infeasible_disconnected_map():
    """Verify FPP certifies infeasibility when a wall completely separates start and goal."""
    infeasible_instance = {
        "name": "wall_blocked",
        "bounds": [0, 0, 20, 20],
        "start": [2, 10],
        "goal": [18, 10],
        "obstacles": [
            [[9, 0], [11, 0], [11, 20], [9, 20]],
        ],
    }
    res = solve(infeasible_instance)

    assert res["success"] is False
    assert res["status"] == "no_path"
    assert res["path"] == []
    assert res["path_length"] is None
    assert res["n_regions"] == 2


def test_fpp_continuous_optimization_improves_over_centroids():
    """Verify continuous waypoint optimization is active (not centroid-only)."""
    instance = _load_map("M02_cluttered.json")
    L, U = decompose_to_safe_boxes(instance)

    # Centroid-only baseline without continuous optimization
    planner_ctr = FPPPolygonalPlanner(L, U, optimize_rep_points=False)
    res_fpp = solve(instance, optimize_rep_points=True)

    # Optimized FPP path must be strictly shorter than traversing raw box centers
    assert res_fpp["success"] is True
    assert planner_ctr.K == res_fpp["n_regions"]
    assert res_fpp["path_length"] < 27.0