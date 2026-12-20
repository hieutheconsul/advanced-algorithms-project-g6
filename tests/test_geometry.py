"""Regression tests for four shared maps and collision rules.

Run: python -m pytest -q tests/test_geometry.py
"""
import math
from copy import deepcopy

import matplotlib.pyplot as plt
import pytest

from src.geometry import (
    free_point, free_segment, in_bounds, length, load_map, validate_instance
)
from src.visibility_graph import solve as visibility_solve
from src.visualization import plot_map

MAPS = [
    "instances/M01_simple.json",
    "instances/M02_cluttered.json",
    "instances/M03_narrow_passage.json",
    "instances/M04_complex_maze.json",
]

@pytest.mark.parametrize("path", MAPS)
def test_maps_valid_and_have_feasible_paths(path):
    instance = load_map(path)
    assert in_bounds(instance, instance["start"])
    assert in_bounds(instance, instance["goal"])
    result = visibility_solve(instance)
    assert result["success"], f"No visibility path on {path}"
    assert result["path"][0] == instance["start"]
    assert result["path"][-1] == instance["goal"]
    assert all(free_segment(instance, a, b)
               for a, b in zip(result["path"], result["path"][1:]))
    assert math.isclose(result["path_length"], length(result["path"]), abs_tol=1e-8)

@pytest.mark.parametrize("path", MAPS)
def test_straight_start_to_goal_is_blocked(path):
    instance = load_map(path)
    assert not free_segment(instance, instance["start"], instance["goal"])

def test_policy_interior_is_forbidden_boundary_is_allowed():
    instance = load_map(MAPS[0])
    assert not free_point(instance, (10, 10))
    assert free_point(instance, (8, 7))
    assert free_segment(instance, (8, 7), (12, 7))  # Along polygon boundary
    assert free_segment(instance, (2, 10), (8, 7))  # Vertex contact
    assert not free_segment(instance, (2, 10), (18, 10))  # Interior crossing
    assert not free_segment(instance, (-1, 10), (2, 10))  # Outside workspace
    assert length([[0, 0], [3, 4]]) == 5

@pytest.mark.parametrize("path", MAPS)
def test_visualization_draws_every_map(path, tmp_path):
    m = load_map(path)
    output = tmp_path / (m["name"] + ".png")
    fig, _ = plot_map(m, save_to=output)
    plt.close(fig)
    assert output.is_file()
    assert output.stat().st_size > 1000

def test_invalid_out_of_bounds_obstacle_rejected():
    instance = deepcopy(load_map(MAPS[0]))
    instance["obstacles"][0][0] = [-1, 7]
    with pytest.raises(ValueError):
        validate_instance(instance)

def test_invalid_overlapping_obstacles_rejected():
    instance = deepcopy(load_map(MAPS[0]))
    instance["obstacles"].append([[9, 8], [13, 8], [13, 11], [9, 11]])
    with pytest.raises(ValueError):
        validate_instance(instance)
