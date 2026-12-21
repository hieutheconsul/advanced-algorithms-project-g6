"""Experiment runner (W2-C6): YAML config -> run specs -> fresh subprocess per run.

Config format (YAML)::

    timeout_s: 60                 # per-run wall-clock limit (default 60)
    out: results/smoke.jsonl      # optional; rows are also appended here
    method_seeds: [0]             # default seeds for randomised methods
    plugins: [my_pkg.my_methods]  # optional modules that register extra methods
    instances:
      - {family: random_convex, size: 30, seeds: [0, 1]}   # optional "params": generator kwargs
      - {trap: enclosed_goal}
    methods:
      - {name: vg_naive}
      - {name: prmstar, params: {n_samples: 500}, seeds: [0, 1]}

Expansion: instance x method x method-seed. Deterministic methods (registered
without ``randomized=True``) get a single run with ``seed = None``; randomised
methods get one run per seed (``methods[i].seeds`` overrides ``method_seeds``).

Each run executes in a fresh ``python -m gcsplan.experiments.child`` process
with ``OMP/MKL/OPENBLAS_NUM_THREADS=1`` and a timeout. Every run produces
exactly one row (status ``ok``/``error``/``timeout``); rows are never dropped.
"""

from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator

import yaml

from gcsplan.envinfo import THREAD_ENV_VARS

from .common import build_instance, dumps, import_plugins, stable_hash

DEFAULT_TIMEOUT_S = 60.0
_SRC_DIR = str(Path(__file__).resolve().parents[2])  # .../src


# --------------------------------------------------------------------------- #
# Config -> run specs
# --------------------------------------------------------------------------- #


def load_config(path: str | os.PathLike) -> dict:
    with open(path, encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh) or {}
    if not isinstance(cfg, dict):
        raise ValueError(f"{path}: config must be a mapping")
    return cfg


def _instance_specs(entries: Iterable[dict]) -> Iterator[dict]:
    for e in entries:
        if "trap" in e:
            yield {"trap": str(e["trap"])}
            continue
        if "family" not in e or "size" not in e:
            raise ValueError(f"instance entry needs 'trap' or 'family'+'size': {e!r}")
        seeds = e.get("seeds", [e["seed"]] if "seed" in e else None)
        if seeds is None:
            raise ValueError(f"instance entry needs 'seeds': {e!r}")
        for s in seeds:
            spec = {"family": str(e["family"]), "size": int(e["size"]), "seed": int(s)}
            if e.get("params"):
                spec["params"] = dict(e["params"])
            yield spec


def run_id(spec: dict) -> str:
    """Stable 16-hex id of a run: hash of (instance spec, method, params, seed)."""
    key = {k: spec.get(k) for k in ("instance", "method", "params", "seed")}
    return stable_hash(key)


def expand_config(cfg: dict) -> list[dict]:
    """All run specs of ``cfg`` in a stable order (instance-major)."""
    from gcsplan.methods import get_method

    import_plugins(cfg.get("plugins"))
    default_seeds = cfg.get("method_seeds", [0])
    methods = []
    for m in cfg.get("methods") or []:
        if isinstance(m, str):
            m = {"name": m}
        info = get_method(m["name"])  # fail fast on unknown names
        seeds = [int(s) for s in m.get("seeds", default_seeds)] if info.randomized else [None]
        methods.append((info.name, dict(m.get("params") or {}), seeds))

    specs: list[dict] = []
    for inst in _instance_specs(cfg.get("instances") or []):
        for name, params, seeds in methods:
            for seed in seeds:
                spec = {"instance": inst, "method": name, "params": params, "seed": seed}
                spec["run_id"] = run_id(spec)
                specs.append(spec)
    ids = [s["run_id"] for s in specs]
    if len(set(ids)) != len(ids):
        raise ValueError("duplicate run specs in config")
    return specs


# --------------------------------------------------------------------------- #
# Execution
# --------------------------------------------------------------------------- #


def child_env(extra_pythonpath: Iterable[str] = ()) -> dict[str, str]:
    env = dict(os.environ)
    for var in THREAD_ENV_VARS:
        env[var] = "1"
    env["PYTHONHASHSEED"] = "0"
    parts = [*extra_pythonpath, _SRC_DIR, env.get("PYTHONPATH", "")]
    env["PYTHONPATH"] = os.pathsep.join(p for p in parts if p)
    return env


def _base_row(spec: dict) -> dict:
    inst = spec["instance"]
    return {
        "run_id": spec["run_id"],
        "family": "trap" if "trap" in inst else inst["family"],
        "size": inst.get("size"),
        "instance_seed": inst.get("seed"),
        "instance_name": inst.get("trap"),
        "instance": inst,
        "instance_hash": None,
        "method": spec["method"],
        "params": spec["params"],
        "seed": spec["seed"],
        "status": None,
        "metrics": {},
        "error": None,
    }


_hash_cache: dict[str, str | None] = {}


def _instance_hash(inst_spec: dict) -> str | None:
    """Parent-side fallback hash for rows where the child died before reporting it."""
    key = dumps(inst_spec)
    if key not in _hash_cache:
        try:
            _hash_cache[key] = build_instance(inst_spec).canonical_hash()
        except Exception:
            _hash_cache[key] = None
    return _hash_cache[key]


def run_one(
    spec: dict,
    timeout_s: float = DEFAULT_TIMEOUT_S,
    plugins: list[str] | None = None,
    env: dict[str, str] | None = None,
) -> dict:
    """Execute one spec in a fresh subprocess and return its row (never raises)."""
    import json

    row = _base_row(spec)
    payload = dumps({"spec": spec, "plugins": list(plugins or [])})
    cmd = [sys.executable, "-m", "gcsplan.experiments.child"]
    t0 = time.perf_counter()
    try:
        proc = subprocess.run(
            cmd,
            input=payload,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            env=env if env is not None else child_env(),
        )
    except subprocess.TimeoutExpired:
        row["wall_time_s"] = time.perf_counter() - t0
        row["status"] = "timeout"
        row["error"] = {"type": "Timeout", "message": f"run exceeded timeout_s={timeout_s}"}
    else:
        row["wall_time_s"] = time.perf_counter() - t0
        child_row = None
        lines = [ln for ln in proc.stdout.splitlines() if ln.strip()]
        if lines:
            try:
                child_row = json.loads(lines[-1])
            except json.JSONDecodeError:
                child_row = None
        if proc.returncode == 0 and isinstance(child_row, dict):
            row.update(child_row)
        else:
            row["status"] = "error"
            row["error"] = {
                "type": "ChildCrash",
                "message": f"child exited with code {proc.returncode} without a result",
                "returncode": proc.returncode,
                "stderr_tail": proc.stderr[-4000:],
            }
    row["timeout_s"] = timeout_s
    if row.get("instance_hash") is None:
        row["instance_hash"] = _instance_hash(spec["instance"])
    return row


def run_specs(
    specs: list[dict],
    timeout_s: float = DEFAULT_TIMEOUT_S,
    plugins: list[str] | None = None,
    sink: Callable[[dict], None] | None = None,
    env: dict[str, str] | None = None,
) -> list[dict]:
    """Run all specs sequentially (one subprocess each); call ``sink(row)`` after each."""
    env = env if env is not None else child_env()
    rows = []
    for spec in specs:
        row = run_one(spec, timeout_s=timeout_s, plugins=plugins, env=env)
        rows.append(row)
        if sink is not None:
            sink(row)
    return rows


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #


def main(argv: list[str] | None = None) -> int:
    import argparse

    ap = argparse.ArgumentParser(description="Run an experiment config; one JSON line per run on stdout.")
    ap.add_argument("config", help="YAML config file")
    ap.add_argument("--dry-run", action="store_true", help="print the number of runs and exit")
    ap.add_argument("--out", help="also append JSONL rows to this file (overrides config 'out')")
    ap.add_argument("--timeout", type=float, help="per-run timeout in seconds (overrides config 'timeout_s')")
    ap.add_argument("--fail-on-error", action="store_true", help="exit 1 if any run is not 'ok'")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    specs = expand_config(cfg)
    if args.dry_run:
        print(f"{len(specs)} runs")
        return 0

    timeout_s = float(args.timeout if args.timeout is not None else cfg.get("timeout_s", DEFAULT_TIMEOUT_S))
    out_path = args.out or cfg.get("out")
    out_fh = None
    if out_path:
        Path(out_path).parent.mkdir(parents=True, exist_ok=True)
        out_fh = open(out_path, "a", encoding="utf-8")

    n_bad = 0

    def sink(row: dict) -> None:
        nonlocal n_bad
        line = dumps(row)
        print(line, flush=True)
        if out_fh is not None:
            out_fh.write(line + "\n")
            out_fh.flush()
        if row["status"] != "ok":
            n_bad += 1
        print(f"[{row['status']}] {row['run_id']} {row['family']} {row['method']} seed={row['seed']} "
              f"{row.get('wall_time_s', 0):.2f}s", file=sys.stderr, flush=True)

    try:
        run_specs(specs, timeout_s=timeout_s, plugins=cfg.get("plugins"), sink=sink)
    finally:
        if out_fh is not None:
            out_fh.close()
    print(f"{len(specs)} runs, {len(specs) - n_bad} ok, {n_bad} not ok", file=sys.stderr)
    return 1 if (args.fail_on_error and n_bad) else 0


if __name__ == "__main__":
    sys.exit(main())
