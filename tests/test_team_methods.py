"""Team methods registered in the runner: vg_hieu (src/visibility_graph.py) and fpp_thu (src/fpp.py)."""
import json
from pathlib import Path

import pytest

from gcsplan.geometry.types import Instance
from gcsplan.instances import generate
from gcsplan.methods import available_methods, get_method
from gcsplan.visgraph.oracle import optimal_length

ROOT = Path(__file__).resolve().parents[1]
TEAM_MAPS = sorted((ROOT / "instances").glob("M0*.json"))


def team_map(path: Path) -> Instance:
    d = json.loads(path.read_text())
    return Instance(bounds=tuple(d["bounds"]), obstacles=tuple(d["obstacles"]), start=d["start"],
                    goal=d["goal"], family="team", name=d["name"])


def test_registered():
    assert {"vg_hieu", "fpp_thu"} <= set(available_methods())
    assert not get_method("vg_hieu").randomized and not get_method("fpp_thu").randomized


@pytest.mark.parametrize("path", TEAM_MAPS, ids=lambda p: p.stem)
def test_team_methods_on_team_maps(path):
    inst = team_map(path)
    L, _, _ = optimal_length(inst, use_cache=False)
    vg = get_method("vg_hieu").fn(inst, {}, None)
    assert vg["found"] and vg["path_valid"] and vg["length"] == pytest.approx(L, rel=1e-9)
    fpp = get_method("fpp_thu").fn(inst, {}, None)
    assert fpp["found"] and fpp["path_valid"] and fpp["length"] >= L - 1e-6
    assert fpp["n_regions"] > 0


@pytest.mark.parametrize("seed", range(5))
def test_vg_hieu_matches_sweep_on_generated_maps(seed):
    inst = generate("random_convex", 30, seed)
    L, _, _ = optimal_length(inst, use_cache=False)
    vg = get_method("vg_hieu").fn(inst, {}, None)
    assert vg["found"] and vg["path_valid"] and vg["length"] == pytest.approx(L, rel=1e-9)


def test_fpp_thu_axis_aligned_limitation_is_reported_not_crashing():
    # fpp_thu replaces each obstacle by its bounding box (designed for axis-aligned maps);
    # on rotated polygons it may report no path. The wrapper must return a clean row.
    r = get_method("fpp_thu").fn(generate("random_convex", 40, 1), {}, None)
    assert set(r) >= {"found", "length", "path_valid", "n_regions", "team_status"}
    if not r["found"]:
        assert r["length"] is None and r["team_status"] == "no_path"


def test_params_validation():
    inst = generate("random_convex", 20, 0)
    with pytest.raises(TypeError):
        get_method("vg_hieu").fn(inst, {"x": 1}, None)
    with pytest.raises(TypeError):
        get_method("fpp_thu").fn(inst, {"x": 1}, None)
