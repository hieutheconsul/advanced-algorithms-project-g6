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
    lines = out.stdout.strip().splitlines()
    assert lines[0] == "20 runs"
    assert lines[-1].startswith("total: ") and " h " in lines[-1]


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
    assert not get_method("vg_sweep").randomized and get_method("gcs").randomized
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
                  "online_time_s", "decomp_time_s", "graph_build_time_s", "attach_time_s",
                  "model_build_time_s", "compile_time_s", "solve_time_s", "restriction_time_s"):
            assert k in m, k
        assert m["kind"] == r["params"]["kind"]
        if r["family"] == "trap":
            assert m["found"] is False and m["length"] is None
        else:
            assert m["found"] and m["lb"] <= m["length"] + 1e-6
            assert m["length"] >= lstar * (1 - 1e-6)  # never below the exact optimum
            assert m["offline_time_s"] == pytest.approx(m["decomp_time_s"] + m["graph_build_time_s"])
            assert m["online_time_s"] == pytest.approx(m["attach_time_s"] + m["model_build_time_s"]
                                                       + m["compile_time_s"] + m["solve_time_s"]
                                                       + m["restriction_time_s"])


def test_vg_sweep_and_gcs_reject_unknown_params():
    from gcsplan.instances import load_trap

    inst = load_trap("enclosed_goal")
    with pytest.raises(TypeError):
        get_method("vg_sweep").fn(inst, {"prun": "supporting"}, None)
    with pytest.raises(TypeError):
        get_method("gcs").fn(inst, {"knd": "hm"}, None)


# --------------------------------------------------------------------------- #
# W4-C4: seed ranges, repeats, resume, kill/restart
# --------------------------------------------------------------------------- #


def test_seed_ranges_and_repeats(plugin_dir):
    from gcsplan.experiments.runner import seed_list

    assert seed_list({"start": 1000, "count": 3}) == [1000, 1001, 1002]
    assert seed_list([4, 5]) == [4, 5] and seed_list(7) == [7]
    with pytest.raises(ValueError):
        seed_list({"start": 0, "stop": 3})
    cfg = _cfg([{"name": "_test_ok", "seeds": {"start": 10, "count": 2}}, {"name": "_test_raise", "repeats": 3},
                {"name": "_test_raise", "params": {"x": 1}}],
               instances=[{"family": "random_convex", "size": 12, "seeds": {"start": 1000, "count": 2}}])
    specs = expand_config(cfg)
    assert len(specs) == 2 * (2 + 3 + 1)
    assert sorted({s["instance"]["seed"] for s in specs}) == [1000, 1001]
    reps = [s for s in specs if s["method"] == "_test_raise" and not s["params"]]
    assert [s.get("repeat") for s in reps] == [0, 1, 2, 0, 1, 2]
    single = [s for s in specs if s["params"] == {"x": 1}]
    assert all("repeat" not in s for s in single)
    # repeat enters the run id only when set: ids of configs without repeats are unchanged
    base = {"instance": {"trap": "spiral"}, "method": "vg_sweep", "params": {}, "seed": None}
    assert run_id(base) == run_id({**base, "repeat": None}) != run_id({**base, "repeat": 0})
    with pytest.raises(ValueError):  # randomised methods take seeds, not repeats
        expand_config(_cfg([{"name": "_test_ok", "repeats": 2}]))


def test_config_hash_ignores_resume():
    cfg = load_config(SMOKE)
    assert config_hash(cfg) == config_hash({**cfg, "resume": False})


def test_repair_tail_and_completed_runs(tmp_path):
    from gcsplan.experiments.runner import completed_runs, pending_specs, repair_jsonl_tail

    f = tmp_path / "x.jsonl"
    assert repair_jsonl_tail(f) == 0 and completed_runs(f) == {}
    good = [{"run_id": "a", "status": "ok"}, {"run_id": "b", "status": "timeout"},
            {"run_id": "c", "status": None}, {"run_id": "d", "status": "error"}]
    body = "".join(json.dumps(r) + "\n" for r in good)
    f.write_text(body + '{"run_id": "e", "sta')
    assert set(completed_runs(f)) == {"a", "b", "d"}  # torn line and non-final rows ignored
    assert repair_jsonl_tail(f) == len('{"run_id": "e", "sta')
    assert f.read_text() == body
    assert repair_jsonl_tail(f) == 0  # idempotent
    specs = [{"run_id": x} for x in "abcde"]
    assert [s["run_id"] for s in pending_specs(specs, completed_runs(f))] == ["c", "e"]


def _write_cfg(path: Path, out: Path, n_seeds: int, **extra) -> Path:
    import yaml

    cfg = _cfg([{"name": "_test_ok", "seeds": list(range(n_seeds))}], out=str(out), **extra)
    path.write_text(yaml.safe_dump(cfg))
    return path


def _cli_env(plugin_dir) -> dict:
    import os

    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(p for p in (str(plugin_dir), env.get("PYTHONPATH", "")) if p)
    return env


def _ids(path: Path) -> list[str]:
    return [json.loads(ln)["run_id"] for ln in path.read_text().splitlines() if ln.strip()]


def test_resume_after_truncation_leaves_no_duplicates(plugin_dir, tmp_path):
    out = tmp_path / "runs.jsonl"
    cfg_path = _write_cfg(tmp_path / "cfg.yaml", out, 6)
    cmd = [sys.executable, str(ROOT / "experiments" / "run.py"), str(cfg_path)]
    env = _cli_env(plugin_dir)
    p1 = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=120)
    assert p1.returncode == 0, p1.stderr
    full = _ids(out)
    assert len(full) == len(set(full)) == 6
    first_rows = {json.loads(ln)["run_id"]: ln for ln in out.read_text().splitlines()}

    # Simulate a kill mid-write: keep the first half of the bytes (torn last line).
    data = out.read_bytes()
    # Cut in the middle of the line that contains the half-way byte, so the last line is always
    # torn (a cut on or right before a line boundary would leave a complete row).
    half = len(data) // 2
    start = data.rfind(b"\n", 0, half) + 1
    end = data.find(b"\n", half)
    cut = start + (end - start) // 2
    out.write_bytes(data[:cut])
    # Only newline-terminated lines are complete; the text after the last "\n" is the torn part
    # (empty when the cut lands exactly on a line boundary).
    kept = [json.loads(ln)["run_id"] for ln in out.read_text().split("\n")[:-1] if ln.strip()]
    assert 0 < len(kept) < 6

    dry = subprocess.run(cmd + ["--dry-run"], capture_output=True, text=True, env=env, check=True)
    assert f"{len(kept)} already done in out (resume), {6 - len(kept)} pending" in dry.stdout

    p2 = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=120)
    assert p2.returncode == 0, p2.stderr
    assert "torn last line" in p2.stderr
    rerun = [json.loads(ln)["run_id"] for ln in p2.stdout.splitlines() if ln.strip()]
    assert sorted(rerun) == sorted(set(full) - set(kept))  # only the missing runs were executed
    after = _ids(out)
    assert len(after) == len(set(after)) == 6 and set(after) == set(full)
    # The kept rows are untouched; the re-run rows reproduce the same metrics (seeded rng).
    for ln in out.read_text().splitlines():
        r = json.loads(ln)
        if r["run_id"] in kept:
            assert ln == first_rows[r["run_id"]]
        else:
            assert r["metrics"] == json.loads(first_rows[r["run_id"]])["metrics"]

    # A third run has nothing to do.
    p3 = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=120)
    assert p3.returncode == 0 and p3.stdout.strip() == ""
    assert _ids(out) == after

    # --no-resume re-runs everything (and appends; documented).
    p4 = subprocess.run(cmd + ["--no-resume"], capture_output=True, text=True, env=env, timeout=120)
    assert p4.returncode == 0 and len(p4.stdout.splitlines()) == 6
    assert len(_ids(out)) == 12


def test_resume_false_in_config(plugin_dir, tmp_path):
    out = tmp_path / "runs.jsonl"
    cfg_path = _write_cfg(tmp_path / "cfg.yaml", out, 2, resume=False)
    cmd = [sys.executable, str(ROOT / "experiments" / "run.py"), str(cfg_path)]
    env = _cli_env(plugin_dir)
    for _ in range(2):
        assert subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=120).returncode == 0
    assert len(_ids(out)) == 4
    p = subprocess.run(cmd + ["--resume"], capture_output=True, text=True, env=env, timeout=120)
    assert p.returncode == 0 and p.stdout.strip() == ""


@pytest.mark.parametrize("sig", ["SIGKILL", "SIGTERM"])
def test_kill_and_restart_leaves_no_duplicates(plugin_dir, tmp_path, sig):
    import signal
    import time

    # SIGKILL is POSIX-only; Windows supports SIGTERM but not SIGKILL.
    if not hasattr(signal, sig):
        pytest.skip(f"{sig} is unavailable on this platform")

    out = tmp_path / "runs.jsonl"
    n = 8
    cfg_path = _write_cfg(tmp_path / "cfg.yaml", out, n)
    cmd = [sys.executable, str(ROOT / "experiments" / "run.py"), str(cfg_path)]
    env = _cli_env(plugin_dir)
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env)
    t0 = time.time()
    while time.time() - t0 < 60:
        if out.exists() and len(out.read_text().splitlines()) >= 2:
            break
        time.sleep(0.05)
    proc.send_signal(getattr(signal, sig))
    proc.wait(timeout=30)
    partial = _ids(out) if out.exists() else []
    assert len(partial) < n, "runner finished before it could be killed"
    p2 = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=120)
    assert p2.returncode == 0, p2.stderr
    ids = _ids(out)
    assert len(ids) == len(set(ids)) == n


def test_e1_config_loads_and_dry_run_counts():
    cfg_path = ROOT / "experiments" / "configs" / "e1.yaml"
    cfg = load_config(cfg_path)
    assert cfg["tracemalloc"] is False and cfg.get("resume", True)
    specs = expand_config(cfg)
    fams = {s["instance"].get("family", "trap") for s in specs}
    assert fams == {"random_convex", "random_nonconvex", "maze", "trap"}
    # >= 30 reporting maps per family x size cell, seeds >= 1000
    cells: dict = {}
    for s in specs:
        inst = s["instance"]
        if "family" in inst:
            assert inst["seed"] >= 1000
            cells.setdefault((inst["family"], inst["size"]), set()).add(inst["seed"])
    assert len(cells) == 9 and all(len(v) >= 30 for v in cells.values())
    one_map = {"family": "maze", "size": 6, "seed": 1000}
    per_map = [s for s in specs if s["instance"] == one_map]
    prm = [s for s in per_map if s["method"] == "prmstar"]
    assert len(prm) == 50 and all(s["seed"] >= 1000 and s["params"]["mode"] == "radius" for s in prm)
    gcs_kinds: dict = {}
    for s in per_map:
        if s["method"] == "gcs":
            gcs_kinds.setdefault(s["params"]["kind"], []).append(s["seed"])
    assert set(gcs_kinds) == {"cdt", "hm", "trapezoid", "boxes"}
    assert all(len(v) >= 30 and min(v) >= 1000 for v in gcs_kinds.values())
    out = subprocess.run([sys.executable, str(ROOT / "experiments" / "run.py"), str(cfg_path), "--dry-run",
                          "--estimate-from", "/nonexistent.jsonl"],
                         capture_output=True, text=True, check=True, timeout=120)
    assert out.stdout.splitlines()[0] == f"{len(specs)} runs"
    assert "constant" in out.stdout and out.stdout.strip().splitlines()[-1].startswith("total: ")


def test_estimate_duration_uses_history(tmp_path):
    from gcsplan.experiments.runner import estimate_duration

    hist = tmp_path / "h.jsonl"
    rows = [{"run_id": f"g{i}", "status": "ok", "method": "gcs", "params": {"kind": "cdt"},
             "wall_time_s": w, "method_time_s": w - 0.5} for i, w in enumerate([1.0, 2.0, 3.0])]
    hist.write_text("".join(json.dumps(r) + "\n" for r in rows))
    specs = [{"run_id": "1", "method": "gcs", "params": {"kind": "cdt"}},
             {"run_id": "2", "method": "gcs", "params": {"kind": "hm"}},
             {"run_id": "3", "method": "prmstar", "params": {"budget_s": 2.0}},
             {"run_id": "4", "method": "vg_sweep", "params": {}}]
    est = estimate_duration(specs, hist, default_s=10.0)
    b = est["by_label"]
    assert b["gcs_cdt"]["per_run_s"] == 2.0 and b["gcs_cdt"]["source"] == "history"
    assert b["gcs_hm"]["per_run_s"] == 2.0 and b["gcs_hm"]["source"] == "history(method)"
    assert b["prmstar"]["per_run_s"] == pytest.approx(2.5)
    assert b["vg_sweep"]["per_run_s"] == 10.0
    assert est["total_s"] == pytest.approx(2.0 + 2.0 + 2.5 + 10.0)


# --------------------------------------------------------------------------- #
# W4: randomised gcs, gcs_micp, decomposition kinds
# --------------------------------------------------------------------------- #


def _small_inst():
    from gcsplan.instances import generate

    return generate("random_convex", 20, 0)


def test_gcs_is_randomised_and_seeded():
    import numpy as np

    inst = _small_inst()
    fn = get_method("gcs").fn
    params = {"kind": "cdt", "rounding": "random", "max_trials": 50, "max_paths": 3}
    a = fn(inst, params, np.random.default_rng(1000))
    b = fn(inst, params, np.random.default_rng(1000))
    for k in ("certified_optimal", "n_trials", "length", "lb", "gap_relax", "compile_time_s", "solve_time_s"):
        assert k in a, k
    assert isinstance(a["certified_optimal"], bool) and a["n_trials"] >= 1
    assert a["length"] == b["length"] and a["n_trials"] == b["n_trials"]
    assert a["certified_optimal"] == (a["gap_relax"] < 1e-6)
    with pytest.raises(TypeError):  # seeds come from the runner, not params
        fn(inst, {"kind": "cdt", "seed": 3}, np.random.default_rng(0))


@pytest.mark.parametrize("kind,decomp_kw", [("trapezoid", {}), ("boxes", {"n_cells": 32}), ("hm", {})])
def test_gcs_and_cdt_regions_pass_decomposition_kinds(kind, decomp_kw):
    import numpy as np

    from gcsplan.visgraph.oracle import optimal_length

    inst = _small_inst()
    m = get_method("gcs").fn(inst, {"kind": kind, "decomp_kw": decomp_kw}, np.random.default_rng(0))
    assert m["kind"] == kind and m["n_regions"] > 0
    lstar = optimal_length(inst, method="sweep", use_cache=False)[0]
    if m["found"]:
        assert m["length"] >= lstar * (1 - 1e-6)
    d = get_method("cdt_regions").fn(inst, {"kind": kind, **decomp_kw}, None)
    assert d["kind"] == kind and d["n_regions"] == m["n_regions"]


def _micp_available() -> bool:
    try:
        from gcsplan.gcs.solvers import pick_micp_solver

        pick_micp_solver("auto")
    except Exception:
        return False
    return True


@pytest.mark.skipif(not _micp_available(), reason="no MICP solver (MOSEK/SCIP) installed")
def test_gcs_micp_method_fields():
    from gcsplan.instances import load_trap
    from gcsplan.visgraph.oracle import optimal_length

    info = get_method("gcs_micp")
    assert not info.randomized
    inst = _small_inst()
    m = info.fn(inst, {"kind": "cdt", "time_limit_s": 60}, None)
    for k in ("value", "bound", "status", "optimal", "solver", "compile_time_s", "solve_time_s",
              "offline_time_s", "online_time_s", "n_regions"):
        assert k in m, k
    assert m["status"] == "optimal" and m["found"]
    lstar = optimal_length(inst, method="sweep", use_cache=False)[0]
    assert m["value"] == pytest.approx(lstar, rel=1e-5)  # exact partition: MICP = L*
    assert m["bound"] <= m["value"] + 1e-6
    assert m["online_time_s"] == pytest.approx(m["attach_time_s"] + m["model_build_time_s"] + m["compile_time_s"]
                                               + m["solve_time_s"])
    t = info.fn(load_trap("enclosed_goal"), {"kind": "hm"}, None)
    assert t["found"] is False and t["length"] is None
    with pytest.raises(TypeError):
        info.fn(inst, {"kind": "cdt", "time_limit": 5}, None)
