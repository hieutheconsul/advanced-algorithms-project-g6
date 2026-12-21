"""Tests for the experiment runner and the method registry (W2-C6)."""

from __future__ import annotations

import json
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from gcsplan.experiments import expand_config, load_config, run_id, run_specs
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
    # 4 instances (2 convex + 1 maze + 1 trap) x (vg_naive + cdt_regions + 2 prmstar seeds)
    assert len(specs) == 16
    assert len({s["run_id"] for s in specs}) == 16
    assert sum(s["method"] == "prmstar" for s in specs) == 8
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
    assert out.stdout.strip() == "16 runs"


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
    assert len(rows) == 16
    assert [json.loads(ln) for ln in out_file.read_text().splitlines()] == rows
    required = {"run_id", "family", "size", "instance_seed", "instance_hash", "method", "params",
                "seed", "status", "metrics", "wall_time_s"}
    for r in rows:
        assert required <= r.keys()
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
        for r in prm:
            L = lstar[(r["family"], r["instance_seed"])]
            if r["metrics"]["found"] and L is not None:
                assert r["metrics"]["length"] >= L - 1e-6
