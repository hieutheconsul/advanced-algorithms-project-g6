"""gcsplan.gcs.solve_map: GCS on the team's JSON maps, in the benchmark configuration."""
from pathlib import Path

import pytest
import yaml

from gcsplan.gcs import solve_map
from gcsplan.gcs.map_api import CONFIG
from src import visibility_graph
from src.geometry import free_segment, length, load_map

ROOT = Path(__file__).resolve().parents[1]
MAPS = sorted((ROOT / "instances").glob("M0*.json")) + sorted((ROOT / "instances/benchmark30").glob("B*.json"))[::10]


@pytest.mark.parametrize("path", MAPS, ids=lambda p: p.stem)
def test_solve_map_on_team_maps(path):
    m = load_map(path)
    r = solve_map(m, seed=42)
    p = r["path"]
    assert r["success"] and r["status"] == "ok"
    assert p[0] == m["start"] and p[-1] == m["goal"]
    assert all(free_segment(m, a, b) for a, b in zip(p, p[1:]))
    assert abs(length(p) - r["path_length"]) < 1e-8
    L = visibility_graph.solve(m)["path_length"]
    assert r["lower_bound"] <= L * (1 + 1e-6) and r["path_length"] >= L * (1 - 1e-6)


def test_blocked_map_is_reported_as_no_path():
    m = {"name": "wall", "bounds": [0, 0, 10, 10], "start": [1, 5], "goal": [9, 5],
         "obstacles": [[[4, 0], [6, 0], [6, 10], [4, 10]]]}
    r = solve_map(m)
    assert not r["success"] and r["status"] == "no_path" and r["path"] == [] and r["path_length"] is None


def test_configuration_is_the_benchmark_configuration():
    cfg = yaml.safe_load((ROOT / "experiments/configs/benchmark30.yaml").read_text(encoding="utf-8"))
    assert next(m for m in cfg["methods"] if m["name"] == "gcs")["params"] == CONFIG
