"""L* cache of the optimum oracle (W4-A1)."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from gcsplan.geometry.types import Instance, Polygon
from gcsplan.instances import generate, load_trap
from gcsplan.visgraph import oracle
from gcsplan.visgraph.oracle import cache_key, cache_path, optimal_length


def _same(a, b):
    La, pa, sa = a
    Lb, pb, sb = b
    assert La == Lb
    if pa is None:
        assert pb is None
    else:
        assert np.array_equal(pa, pb)
    assert sa["node_path"] == sb["node_path"]
    for k in ("n_nodes", "n_edges", "expanded", "pushes", "edges_relaxed", "method"):
        assert sa[k] == sb[k]


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_cached_equals_fresh(tmp_path, seed):
    inst = generate("random_nonconvex", 30, seed)
    fresh = optimal_length(inst, use_cache=False)
    assert fresh[2]["cache_hit"] is False
    first = optimal_length(inst, cache_dir=tmp_path)
    assert first[2]["cache_hit"] is False
    assert cache_path(inst, cache_dir=tmp_path).is_file()
    hit = optimal_length(inst, cache_dir=tmp_path)
    assert hit[2]["cache_hit"] is True
    assert hit[2]["cache_key"] == cache_key(inst)
    _same(fresh, hit)
    assert isinstance(hit[2]["node_path"][1], tuple)  # labels round-trip as tuples


def test_infeasible_is_cached(tmp_path):
    inst = load_trap("enclosed_goal")
    optimal_length(inst, cache_dir=tmp_path)
    L, path, st = optimal_length(inst, cache_dir=tmp_path)
    assert st["cache_hit"] and L == math.inf and path is None and st["node_path"] is None


def test_key_changes_with_geometry_and_options():
    sq = Polygon.from_list([[4, 4], [6, 4], [6, 6], [4, 6]])
    a = Instance(bounds=(0, 0, 10, 10), obstacles=[sq], start=[1, 1], goal=[9, 9], seed=1)
    moved = Instance(bounds=(0, 0, 10, 10), obstacles=[Polygon.from_list([[4, 4], [6, 4], [6, 6.5], [4, 6]])],
                     start=[1, 1], goal=[9, 9], seed=1)
    other_goal = Instance(bounds=(0, 0, 10, 10), obstacles=[sq], start=[1, 1], goal=[9, 8.5], seed=1)
    same_geom_other_seed = Instance(bounds=(0, 0, 10, 10), obstacles=[sq], start=[1, 1], goal=[9, 9],
                                    seed=7, name="x")
    k = cache_key(a)
    assert cache_key(moved) != k
    assert cache_key(other_goal) != k
    assert cache_key(same_geom_other_seed) == k  # L* depends on the geometry only
    assert cache_key(a, method="naive") != k
    assert cache_key(a, prune="supporting") != k
    assert cache_key(a, eps=1e-6) != k
    assert cache_key(a, method="naive", prune="supporting") == cache_key(a, method="naive")


def test_geometry_change_misses_cache(tmp_path):
    sq = Polygon.from_list([[4, 4], [6, 4], [6, 6], [4, 6]])
    a = Instance(bounds=(0, 0, 10, 10), obstacles=[sq], start=[1, 1], goal=[9, 9])
    b = Instance(bounds=(0, 0, 10, 10), obstacles=[Polygon.from_list([[3, 3], [7, 3], [7, 7], [3, 7]])],
                 start=[1, 1], goal=[9, 9])
    La = optimal_length(a, cache_dir=tmp_path)[0]
    Lb, _, st = optimal_length(b, cache_dir=tmp_path)
    assert not st["cache_hit"] and Lb > La
    assert len(list(tmp_path.glob("*.json"))) == 2


@pytest.mark.parametrize("garbage", ["", "{not json", "[]", '{"key_fields": {}}', "null"])
def test_corrupted_file_is_ignored_and_rewritten(tmp_path, garbage):
    inst = generate("random_convex", 20, 3)
    fresh = optimal_length(inst, use_cache=False)
    p = cache_path(inst, cache_dir=tmp_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(garbage)
    got = optimal_length(inst, cache_dir=tmp_path)
    assert got[2]["cache_hit"] is False
    _same(fresh, got)
    json.loads(p.read_text())  # rewritten with a valid entry
    assert optimal_length(inst, cache_dir=tmp_path)[2]["cache_hit"] is True


def test_tampered_key_fields_are_rejected(tmp_path):
    inst = generate("random_convex", 20, 4)
    optimal_length(inst, cache_dir=tmp_path)
    p = cache_path(inst, cache_dir=tmp_path)
    doc = json.loads(p.read_text())
    doc["key_fields"]["version"] = -1
    doc["L_star"] = 1.0
    p.write_text(json.dumps(doc))
    L, _, st = optimal_length(inst, cache_dir=tmp_path)
    assert not st["cache_hit"] and L != 1.0


def test_env_var_and_use_cache_false(tmp_path, monkeypatch):
    monkeypatch.setenv(oracle.CACHE_ENV_VAR, str(tmp_path / "envcache"))
    assert oracle.default_cache_dir() == tmp_path / "envcache"
    inst = generate("random_convex", 20, 5)
    optimal_length(inst, use_cache=False)
    assert not (tmp_path / "envcache").exists()  # use_cache=False never writes
    optimal_length(inst)
    assert len(list((tmp_path / "envcache").glob("*.json"))) == 1
    assert optimal_length(inst)[2]["cache_hit"] is True


def test_default_dir_is_repo_results(monkeypatch):
    monkeypatch.delenv(oracle.CACHE_ENV_VAR, raising=False)
    d = oracle.default_cache_dir()
    assert d.parts[-2:] == ("results", "oracle_cache")
