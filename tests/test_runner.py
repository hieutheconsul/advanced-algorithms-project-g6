"""Tests for the experiment runner and the method registry (W2-C6)."""

from __future__ import annotations

import json
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from gcsplan.experiments import REQUIRED_ROW_FIELDS, config_hash, expand_config, load_config, run_id, run_specs
from gcsplan.experiments.runner import child_env
from gcsplan.methods import available_methods, get_method

ROOT = Path(__file__).resolve().parents[1]
SMOKE = ROOT / "experiments" / "configs" / "smoke.yaml"

PLUGIN_SRC = textwrap.dedent(
    """
    import os, time
    from gcsplan.methods import register_method

    @register_method("_test_raise")
    def _raise(instance, params, rng):
        raise RuntimeError("boom")

    @register_method("_test_hard_exit")
    def _hard_exit(instance, params, rng):
        os._exit(3)

    @register_method("_test_sleep")
    def _sleep(instance, params, rng):
        time.sleep(30)
        return {}

    @register_method("_test_ok", randomized=True)
    def _ok(instance, params, rng):
        print("noise on stdout must not break the protocol")
        return {"found": True, "length": float(rng.random()), "nv": instance.n_vertices}
    """
)


@pytest.fixture(scope="module")
def plugin_dir(tmp_path_factory):
    d = tmp_path_factory.mktemp("plugins")
    (d / "runner_test_plugin.py").write_text(PLUGIN_SRC)
    sys.path.insert(0, str(d))
    yield d
    sys.path.remove(str(d))


def _cfg(methods, instances=None, **kw):
    cfg = {
        "instances": instances or [{"family": "random_convex", "size": 12, "seeds": [0]}],
        "methods": methods,
        "plugins": ["runner_test_plugin"],
    }
    cfg.update(kw)
    return cfg


def test_registry_has_builtin_methods():
    names = set(available_methods())
    assert {"vg_naive", "cdt_regions", "prmstar"} <= names
    assert get_method("prmstar").randomized
    assert not get_method("vg_naive").randomized
    with pytest.raises(KeyError):
        get_method("no_such_method")


def test_smoke_expansion_count():
    specs = expand_config(load_config(SMOKE))
    # 4 instances (2 convex + 1 maze + 1 trap) x (vg_naive + cdt_regions + 2 prmstar seeds + 1 knn seed)
    assert len(specs) == 20
    assert len({s["run_id"] for s in specs}) == 20
    assert sum(s["method"] == "prmstar" for s in specs) == 12
    assert all(s["seed"] is None for s in specs if s["method"] != "prmstar")


def test_method_seeds_default_and_override(plugin_dir):
    cfg = _cfg([{"name": "_test_ok"}, {"name": "_test_ok", "params": {"a": 1}, "seeds": [5, 6, 7]}],
               method_seeds=[0, 1])
    specs = expand_config(cfg)
    assert [s["seed"] for s in specs] == [0, 1, 5, 6, 7]


def test_unknown_method_fails_fast():
    with pytest.raises(KeyError):
        expand_config({"instances": [{"trap": "spiral"}], "methods": [{"name": "nope"}]})


def test_run_id_stable():
    a = expand_config(load_config(SMOKE))
    b = expand_config(load_config(SMOKE))
    assert [s["run_id"] for s in a] == [s["run_id"] for s in b]
    spec = {"instance": {"family": "maze", "size": 5, "seed": 0}, "method": "prmstar",
            "params": {"n_samples": 500}, "seed": 1}
    rid = run_id(spec)
    assert rid == run_id(dict(reversed(list(spec.items()))))  # key order irrelevant
    assert rid == run_id({**spec, "run_id": "ignored"})
    assert rid != run_id({**spec, "seed": 2})
    assert rid != run_id({**spec, "params": {"n_samples": 501}})
    # Short hex id; the scheme must stay fixed once resume (W4-C4) relies on it.
    assert len(rid) == 16


def test_crashes_and_timeouts_yield_rows_and_runner_continues(plugin_dir):
    cfg = _cfg([{"name": "_test_raise"}, {"name": "_test_hard_exit"}, {"name": "_test_sleep"},
                {"name": "_test_ok", "seeds": [3]}])
    specs = expand_config(cfg)
    seen = []
    rows = run_specs(specs, timeout_s=3.0, plugins=cfg["plugins"], sink=seen.append,
                     env=child_env([str(plugin_dir)]))
    assert len(rows) == len(seen) == 4
    by = {r["method"]: r for r in rows}

    assert by["_test_raise"]["status"] == "error"
    assert by["_test_raise"]["error"]["type"] == "RuntimeError"
    assert "boom" in by["_test_raise"]["error"]["message"]

    assert by["_test_hard_exit"]["status"] == "error"
    assert by["_test_hard_exit"]["error"]["type"] == "ChildCrash"
    assert by["_test_hard_exit"]["error"]["returncode"] == 3

    assert by["_test_sleep"]["status"] == "timeout"
    assert by["_test_sleep"]["wall_time_s"] < 10

    ok = by["_test_ok"]
    assert ok["status"] == "ok"
    assert ok["metrics"]["found"] is True
    assert ok["metrics"]["nv"] == 12
    # Every row (even failed ones) carries the instance identity.
    for r in rows:
        assert r["instance_hash"] and r["family"] == "random_convex" and r["size"] == 12
        json.dumps(r, allow_nan=False)


def test_seeded_method_is_reproducible(plugin_dir):
    cfg = _cfg([{"name": "_test_ok", "seeds": [7, 7 + 1]}])
    env = child_env([str(plugin_dir)])
    r1 = run_specs(expand_config(cfg), plugins=cfg["plugins"], env=env)
    r2 = run_specs(expand_config(cfg), plugins=cfg["plugins"], env=env)
    assert [r["metrics"]["length"] for r in r1] == [r["metrics"]["length"] for r in r2]
    assert r1[0]["metrics"]["length"] != r1[1]["metrics"]["length"]


def test_dry_run_cli():
    out = subprocess.run([sys.executable, str(ROOT / "experiments" / "run.py"), str(SMOKE), "--dry-run"],
                         capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "20 runs"


def _prm_importable() -> bool:
    try:
        from gcsplan.prm import prm_star  # noqa: F401
    except Exception:
        return False
    return True


def test_smoke_end_to_end(tmp_path):
    out_file = tmp_path / "smoke.jsonl"
    proc = subprocess.run(
        [sys.executable, str(ROOT / "experiments" / "run.py"), str(SMOKE), "--out", str(out_file)],
        capture_output=True, text=True, timeout=120,
    )
    assert proc.returncode == 0, proc.stderr
    rows = [json.loads(ln) for ln in proc.stdout.splitlines() if ln.strip()]
    assert len(rows) == 20
    assert [json.loads(ln) for ln in out_file.read_text().splitlines()] == rows
    for r in rows:
        assert set(REQUIRED_ROW_FIELDS) <= r.keys(), set(REQUIRED_ROW_FIELDS) - r.keys()
    # One env snapshot per invocation: identical on every row and in env.json next to --out.
    env_file = tmp_path / "env.json"
    assert env_file.exists()
    env = json.loads(env_file.read_text())
    assert all(r["env"] == env for r in rows)
    assert len({r["config_hash"] for r in rows}) == 1
    assert rows[0]["config_hash"] == config_hash(load_config(SMOKE))
    non_prm = [r for r in rows if r["method"] != "prmstar"]
    assert all(r["status"] == "ok" for r in non_prm), [r["error"] for r in non_prm if r["status"] != "ok"]

    vg = {(r["family"], r["instance_seed"]): r["metrics"] for r in rows if r["method"] == "vg_naive"}
    assert vg[("trap", None)]["found"] is False  # enclosed_goal is infeasible
    assert vg[("random_convex", 0)]["found"] is True and vg[("random_convex", 0)]["length"] > 0
    assert all(r["metrics"]["n_regions"] > 0 for r in rows if r["method"] == "cdt_regions")

    if _prm_importable():
        prm = [r for r in rows if r["method"] == "prmstar"]
        assert all(r["status"] == "ok" for r in prm), [r["error"] for r in prm if r["status"] != "ok"]
        lstar = {(r["family"], r["instance_seed"]): r["metrics"]["length"]
                 for r in rows if r["method"] == "vg_naive"}
        assert {r["metrics"]["mode"] for r in prm} == {"radius", "knn"}
        for r in prm:
            m = r["metrics"]
            for k in ("collision_checks", "expanded", "n_components", "n_samples", "prm_k", "prm_radius",
                      "prm_rounds", "prm_collision_checks_total"):
                assert k in m
            L = lstar[(r["family"], r["instance_seed"])]
            if r["metrics"]["found"] and L is not None:
                assert r["metrics"]["length"] >= L - 1e-6


# --------------------------------------------------------------------------- #
# W3-C4: full JSONL records
# --------------------------------------------------------------------------- #


def _check_schema(r: dict) -> None:
    assert set(REQUIRED_ROW_FIELDS) <= r.keys(), set(REQUIRED_ROW_FIELDS) - r.keys()
    env = r["env"]
    for k in ("timestamp", "os", "cpu", "python", "libraries", "cvxpy_solvers", "git", "threads"):
        assert k in env
    assert env["libraries"]["numpy"] and env["python"]["version"]
    assert set(r["git"]) == {"commit", "dirty"}
    assert r["git"] == {"commit": env["git"]["commit"], "dirty": env["git"]["dirty"]}
    assert isinstance(r["config_hash"], str) and len(r["config_hash"]) == 16
    json.dumps(r, allow_nan=False)


def test_full_record_schema_including_crashed_children(plugin_dir):
    cfg = _cfg([{"name": "_test_ok", "seeds": [0]}, {"name": "_test_raise"}, {"name": "_test_hard_exit"},
                {"name": "_test_sleep"}])
    specs = expand_config(cfg)
    env_info = {"git": {"commit": "abc", "dirty": True}, "timestamp": "t", "os": {}, "cpu": {},
                "python": {"version": "3"}, "libraries": {"numpy": "x"}, "cvxpy_solvers": [], "threads": {}}
    rows = run_specs(specs, timeout_s=3.0, plugins=cfg["plugins"], env=child_env([str(plugin_dir)]),
                     env_info=env_info, cfg_hash=config_hash(cfg))
    by = {r["method"]: r for r in rows}
    for r in rows:
        _check_schema(r)
        assert r["env"] is env_info or r["env"] == env_info
        assert r["git"] == {"commit": "abc", "dirty": True}
        assert r["config_hash"] == config_hash(cfg)
    ok = by["_test_ok"]
    assert ok["peak_rss_bytes"] > 1_000_000  # an interpreter with numpy uses > 1 MB
    assert isinstance(ok["tracemalloc_peak_bytes"], int) and ok["tracemalloc_peak_bytes"] >= 0
    assert isinstance(by["_test_raise"]["peak_rss_bytes"], int)  # the child survived the exception
    for name in ("_test_hard_exit", "_test_sleep"):  # child died: memory unknown, identity kept
        assert by[name]["peak_rss_bytes"] is None and by[name]["tracemalloc_peak_bytes"] is None


def test_default_env_is_collected_once(plugin_dir, monkeypatch):
    from gcsplan.experiments import runner

    calls = []

    def fake_collect():
        calls.append(1)
        return {"git": {"commit": None, "dirty": None}}

    monkeypatch.setattr(runner, "collect", fake_collect)
    cfg = _cfg([{"name": "_test_ok", "seeds": [0, 1, 2]}])
    rows = run_specs(expand_config(cfg), plugins=cfg["plugins"], env=child_env([str(plugin_dir)]))
    assert len(calls) == 1 and len(rows) == 3
    assert len({r["config_hash"] for r in rows}) == 1
    assert all(r["git"] == {"commit": None, "dirty": None} for r in rows)


def test_real_env_has_git_hash(plugin_dir):
    cfg = _cfg([{"name": "_test_ok", "seeds": [0]}])
    (row,) = run_specs(expand_config(cfg), plugins=cfg["plugins"], env=child_env([str(plugin_dir)]))
    _check_schema(row)
    if (ROOT / ".git").exists():
        assert isinstance(row["git"]["commit"], str) and len(row["git"]["commit"]) == 40
        assert isinstance(row["git"]["dirty"], bool)


def test_tracemalloc_can_be_disabled(plugin_dir):
    cfg = _cfg([{"name": "_test_ok", "seeds": [0]}])
    (row,) = run_specs(expand_config(cfg), plugins=cfg["plugins"], env=child_env([str(plugin_dir)]),
                       env_info={}, tracemalloc=False)
    assert row["status"] == "ok" and row["tracemalloc_peak_bytes"] is None


def test_config_hash_ignores_out():
    cfg = load_config(SMOKE)
    assert config_hash(cfg) == config_hash({**cfg, "out": "elsewhere.jsonl"})
    assert config_hash(cfg) != config_hash({**cfg, "timeout_s": 1})


def test_prmstar_budget_and_knn_fields_in_jsonl():
    cfg = {
        "instances": [{"family": "random_convex", "size": 20, "seeds": [0]}, {"trap": "enclosed_goal"}],
        "methods": [{"name": "prmstar", "params": {"budget_s": 0.3, "mode": "knn"}, "seeds": [0]},
                    {"name": "prmstar", "params": {"n_samples": 300}, "seeds": [0]}],
    }
    rows = run_specs(expand_config(cfg), timeout_s=60, env_info={})
    assert all(r["status"] == "ok" for r in rows), [r["error"] for r in rows]
    for r in rows:
        m = r["metrics"]
        for k in ("collision_checks", "expanded", "n_components", "n_samples", "offline_time_s",
                  "online_time_s", "prm_collision_checks_total", "prm_rounds"):
            assert m[k] is not None, k
    budget = [r for r in rows if r["params"].get("budget_s")]
    assert all(r["metrics"]["budget_s"] == 0.3 and r["metrics"]["mode"] == "knn" for r in budget)
    assert all(r["metrics"]["prm_k"] > 0 for r in budget)
    trap = [r for r in rows if r["family"] == "trap"]
    assert all(r["metrics"]["found"] is False and r["metrics"]["expanded"] == 0 for r in trap)


def test_prmstar_rejects_unknown_params():
    import numpy as np

    from gcsplan.instances import load_trap

    with pytest.raises(TypeError):
        get_method("prmstar").fn(load_trap("enclosed_goal"), {"n_sample": 10}, np.random.default_rng(0))


def test_vg_sweep_and_gcs_methods_fields_in_jsonl():
    cfg = {
        "instances": [{"family": "random_convex", "size": 20, "seeds": [0]}, {"trap": "enclosed_goal"}],
        "methods": [{"name": "vg_sweep"}, {"name": "gcs", "params": {"kind": "cdt"}},
                    {"name": "gcs", "params": {"kind": "hm"}}],
    }
    assert not get_method("vg_sweep").randomized and not get_method("gcs").randomized
    rows = run_specs(expand_config(cfg), timeout_s=120, env_info={}, tracemalloc=False)
    assert all(r["status"] == "ok" for r in rows), [r["error"] for r in rows]
    vg = {r["family"]: r["metrics"] for r in rows if r["method"] == "vg_sweep"}
    for k in ("length", "found", "offline_time_s", "online_time_s", "n_nodes", "n_edges", "expanded", "pushes"):
        assert k in vg["random_convex"], k
    assert vg["random_convex"]["found"] and vg["trap"]["found"] is False and vg["trap"]["length"] is None
    lstar = vg["random_convex"]["length"]
    for r in rows:
        if r["method"] != "gcs":
            continue
        m = r["metrics"]
        for k in ("length", "lb", "gap_relax", "found", "status", "n_regions", "n_edges", "offline_time_s",
                  "online_time_s", "decomp_time_s", "graph_build_time_s", "model_build_time_s",
                  "compile_time_s", "solve_time_s", "restriction_time_s"):
            assert k in m, k
        assert m["kind"] == r["params"]["kind"]
        if r["family"] == "trap":
            assert m["found"] is False and m["length"] is None
        else:
            assert m["found"] and m["lb"] <= m["length"] + 1e-6
            assert m["length"] >= lstar * (1 - 1e-6)  # never below the exact optimum
            assert m["offline_time_s"] == pytest.approx(m["decomp_time_s"] + m["graph_build_time_s"])


def test_vg_sweep_and_gcs_reject_unknown_params():
    from gcsplan.instances import load_trap

    inst = load_trap("enclosed_goal")
    with pytest.raises(TypeError):
        get_method("vg_sweep").fn(inst, {"prun": "supporting"}, None)
    with pytest.raises(TypeError):
        get_method("gcs").fn(inst, {"knd": "hm"}, None)
