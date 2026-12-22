"""QA for the 30 shared maps exported from Toàn's gcsplan generators."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
from shapely.geometry import Point

from gcsplan.instances import FAMILIES, generate
from gcsplan.instances.validate import check_instance
from gcsplan.experiments.runner import expand_config, load_config
from src.geometry import free_segment, validate_instance

from scripts.generate_benchmark30 import FAMILIES as BENCH_FAMILIES
from scripts.generate_benchmark30 import SEEDS, expected_maps

ROOT = Path(__file__).resolve().parents[1]
BENCH_DIR = ROOT / "instances" / "benchmark30"


def test_all_30_json_files_match_generator():
    expected = expected_maps()
    paths = sorted(p.name for p in BENCH_DIR.glob("*.json"))
    assert len(paths) == 30
    assert set(paths) == set(expected)
    for filename, doc in expected.items():
        actual = json.loads((BENCH_DIR / filename).read_text(encoding="utf-8"))
        assert set(actual) == {"name", "bounds", "start", "goal", "obstacles"}
        assert actual == doc
        validate_instance(actual)
        assert not free_segment(actual, actual["start"], actual["goal"])


@pytest.mark.parametrize("family,size", BENCH_FAMILIES)
@pytest.mark.parametrize("seed", SEEDS)
def test_generated_maps_are_rectangular_and_have_positive_clearance(family, size, seed):
    assert family in FAMILIES
    inst = generate(family, size, seed)
    assert inst.n_obstacles == size
    assert inst.family == family
    assert check_instance(inst, require_gap=True, expect_feasible=True) == []
    for obstacle in inst.obstacles:
        v = obstacle.vertices
        assert len(v) == 4
        assert obstacle.signed_area > 0
        for i in range(4):
            p, q = v[i], v[(i + 1) % 4]
            assert (p[0] == q[0]) != (p[1] == q[1])
        xmin, ymin, xmax, ymax = obstacle.bbox
        assert xmin > 0.0 and ymin > 0.0 and xmax < 20.0 and ymax < 20.0
        assert obstacle.to_shapely().distance(Point(inst.start)) > 0.0
        assert obstacle.to_shapely().distance(Point(inst.goal)) > 0.0
    assert inst.to_json() == generate(family, size, seed).to_json()
    assert inst.to_json() != generate(family, size, seed + 1).to_json()


def test_benchmark30_yaml_contains_30_maps_and_60_qa_runs():
    cfg = load_config(ROOT / "experiments" / "configs" / "benchmark30_qa.yaml")
    specs = expand_config(cfg)
    assert len(specs) == 60
    keys = {(s["instance"]["family"], s["instance"]["size"], s["instance"]["seed"]) for s in specs}
    assert len(keys) == 30
    assert {s["method"] for s in specs} == {"vg_hieu", "fpp_thu"}


@pytest.mark.parametrize("family,size", BENCH_FAMILIES)
def test_fpp_one_map_per_family_smoke(family, size):
    # Full 30-map success-rate QA is a separate team task; this checks
    # direct compatibility with the original team's partial FPP solver.
    from src.fpp import solve

    inst = generate(family, size, 1000)
    d = inst.to_dict()
    team = {k: d[k] for k in ("name", "bounds", "start", "goal", "obstacles")}
    out = solve(team)
    assert out["success"], (family, out.get("status"))
    assert out["path_length"] is not None
    assert out["path"][0] == team["start"]
    assert out["path"][-1] == team["goal"]
    assert all(free_segment(team, a, b) for a, b in zip(out["path"], out["path"][1:]))
