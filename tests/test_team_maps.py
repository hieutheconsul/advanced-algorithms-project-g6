"""The team's shared maps M01–M04: they load, are valid, and all methods agree with the VG optimum."""
import numpy as np
import pytest

from gcsplan.geometry.cleanup import validate_instance
from gcsplan.instances import TEAM_NAMES, load_team
from gcsplan.visgraph.oracle import optimal_length

# Shortest lengths reported by the team repo (results/visibility_summary.csv, naive VG + A*).
TEAM_REPORTED_L = {
    "M01_simple": 17.41640786499874,
    "M02_cluttered": 26.525119586619375,
    "M03_narrow_passage": 20.09263530681289,
    "M04_complex_maze": 30.072545147123606,
}


@pytest.mark.parametrize("name", TEAM_NAMES)
def test_team_map_valid_and_matches_team_optimum(name):
    inst = load_team(name)
    assert inst.family == "team" and inst.name == name
    assert validate_instance(inst) == []
    L, path, _ = optimal_length(inst, use_cache=False)
    assert path is not None
    assert L == pytest.approx(TEAM_REPORTED_L[name], rel=1e-9)


@pytest.mark.parametrize("name", TEAM_NAMES)
def test_gcs_and_prm_not_below_optimum(name):
    from gcsplan.gcs import solve_gcs
    from gcsplan.prm import prm_star

    inst = load_team(name)
    L, _, _ = optimal_length(inst, use_cache=False)
    for kind in ("cdt", "hm"):
        r = solve_gcs(inst, kind=kind)
        assert r["LB"] <= L + 1e-6 and r["UB"] >= L - 1e-6
    res = prm_star(inst, 1000, np.random.default_rng(0))
    assert res.found and res.length >= L - 1e-9


def test_runner_accepts_team_entries():
    from gcsplan.experiments.runner import _instance_specs

    assert list(_instance_specs([{"team": "M01_simple"}])) == [{"team": "M01_simple"}]
