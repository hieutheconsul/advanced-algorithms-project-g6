"""gcsplan.prm.solve_map: PRM* on the team's JSON maps (replaces the old src/prm_star.py)."""
from pathlib import Path

import numpy as np
import pytest

from gcsplan.geometry.visibility import segment_is_free
from gcsplan.prm import prm_star, solve_map
from gcsplan.prm.map_api import instance_from_map
from gcsplan.visgraph.oracle import optimal_length
from src.geometry import free_segment, length, load_map

MAPS = sorted((Path(__file__).resolve().parents[1] / "instances").glob("M0*.json"))


@pytest.mark.parametrize("path", MAPS, ids=lambda p: p.stem)
def test_solve_map_on_team_maps(path):
    m = load_map(path)
    r = solve_map(m, seed=42)
    assert r["success"] and r["status"] == "ok"
    p = r["path"]
    assert p[0] == m["start"] and p[-1] == m["goal"]                      # what run_single checks
    assert all(free_segment(m, a, b) for a, b in zip(p, p[1:]))           # team collision policy
    inst = instance_from_map(m)
    assert all(segment_is_free(a, b, inst) for a, b in zip(p, p[1:]))     # gcsplan kernel (slit rule)
    assert abs(length(p) - r["path_length"]) < 1e-8
    L, _, _ = optimal_length(inst, use_cache=False)
    assert r["path_length"] >= L - 1e-9
    assert r["gamma"] == pytest.approx(1.1 * r["gamma_star"])


def test_solve_map_is_gcsplan_prm_star():
    m = load_map(MAPS[1])
    r = solve_map(m, seed=7, n_samples=500)
    direct = prm_star(instance_from_map(m), 500, np.random.default_rng(7))
    assert r["path_length"] == pytest.approx(direct.length, rel=1e-12)
    assert r["collision_checks"] == direct.stats["collision_checks"]


def test_solve_map_deterministic_and_options():
    m = load_map(MAPS[0])
    assert solve_map(m, seed=1)["path"] == solve_map(m, seed=1)["path"]
    assert solve_map(m, seed=1, mode="knn", n_samples=300)["mode"] == "knn"
    assert solve_map(m, seed=1, budget_s=0.05)["success"]
