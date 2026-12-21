"""Experiment runner (W2-C6): YAML config -> run specs -> fresh subprocess per run.

Config format (YAML)::

    timeout_s: 60                 # per-run wall-clock limit (default 60)
    out: results/smoke.jsonl      # optional; rows are also appended here
    tracemalloc: true             # measure tracemalloc peak in the child (default true)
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

Row fields for reproducibility (plan §2.4, W3-C4), present on *every* row,
including crashed and timed-out runs:

* ``env``: :func:`gcsplan.envinfo.collect` (OS, CPU, Python, library and
  solver versions, git, thread variables), captured once per runner
  invocation in the parent. The CLI also writes it to ``env.json`` next to the
  ``out`` file (``results/env.json`` when there is no ``out``; ``--env-out``
  overrides).
* ``git``: ``{"commit", "dirty"}`` (copy of ``env["git"]``).
* ``config_hash``: hash of the config (without ``out``); for
  :func:`run_specs` called directly, a hash of the run ids.
* ``peak_rss_bytes`` (child ``ru_maxrss`` in bytes) and
  ``tracemalloc_peak_bytes`` (around the method call); ``None`` when the
  child died before reporting them.
"""

from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator

import yaml

from gcsplan.envinfo import THREAD_ENV_VARS, collect

from .common import build_instance, dumps, import_plugins, stable_hash, to_jsonable

DEFAULT_TIMEOUT_S = 60.0

#: Fields every row carries (schema test, W3-C4).
REQUIRED_ROW_FIELDS: tuple[str, ...] = (
    "run_id", "family", "size", "instance_seed", "instance_name", "instance", "instance_hash",
    "method", "params", "seed", "status", "metrics", "error", "wall_time_s", "timeout_s",
    "env", "git", "config_hash", "peak_rss_bytes", "tracemalloc_peak_bytes",
)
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


def config_hash(cfg: dict) -> str:
    """Stable 16-hex hash of a config, ignoring the output location ``out``."""
    return stable_hash({k: v for k, v in cfg.items() if k != "out"})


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


def _git_of(env_info: dict | None) -> dict:
    git = (env_info or {}).get("git") or {}
    return {"commit": git.get("commit"), "dirty": git.get("dirty")}


def _base_row(spec: dict, env_info: dict | None = None, cfg_hash: str | None = None) -> dict:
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
        "env": env_info,
        "git": _git_of(env_info),
        "config_hash": cfg_hash,
        "peak_rss_bytes": None,
        "tracemalloc_peak_bytes": None,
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
    env_info: dict | None = None,
    cfg_hash: str | None = None,
    tracemalloc: bool = True,
) -> dict:
    """Execute one spec in a fresh subprocess and return its row (never raises).

    ``env`` is the child's process environment; ``env_info`` the
    :func:`gcsplan.envinfo.collect` snapshot copied into the row.
    """
    import json

    row = _base_row(spec, env_info, cfg_hash)
    payload = dumps({"spec": spec, "plugins": list(plugins or []), "tracemalloc": bool(tracemalloc)})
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
    env_info: dict | None = None,
    cfg_hash: str | None = None,
    tracemalloc: bool = True,
) -> list[dict]:
    """Run all specs sequentially (one subprocess each); call ``sink(row)`` after each.

    ``env_info`` defaults to one :func:`gcsplan.envinfo.collect` call for the
    whole batch; ``cfg_hash`` to a hash of the run ids.
    """
    env = env if env is not None else child_env()
    if env_info is None:
        env_info = collect()
    if cfg_hash is None:
        cfg_hash = stable_hash([s["run_id"] for s in specs])
    rows = []
    for spec in specs:
        row = run_one(spec, timeout_s=timeout_s, plugins=plugins, env=env, env_info=env_info,
                      cfg_hash=cfg_hash, tracemalloc=tracemalloc)
        rows.append(row)
        if sink is not None:
            sink(row)
    return rows


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #


def main(argv: list[str] | None = None) -> int:
    import argparse
    import json

    ap = argparse.ArgumentParser(description="Run an experiment config; one JSON line per run on stdout.")
    ap.add_argument("config", help="YAML config file")
    ap.add_argument("--dry-run", action="store_true", help="print the number of runs and exit")
    ap.add_argument("--out", help="also append JSONL rows to this file (overrides config 'out')")
    ap.add_argument("--timeout", type=float, help="per-run timeout in seconds (overrides config 'timeout_s')")
    ap.add_argument("--fail-on-error", action="store_true", help="exit 1 if any run is not 'ok'")
    ap.add_argument("--env-out", help="where to write env.json (default: next to --out/'out', else results/env.json)")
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

    env_info = collect()  # once per invocation, shared by all rows
    env_path = Path(args.env_out) if args.env_out else (
        Path(out_path).parent / "env.json" if out_path else Path("results") / "env.json")
    env_path.parent.mkdir(parents=True, exist_ok=True)
    env_path.write_text(json.dumps(to_jsonable(env_info), indent=2, sort_keys=True) + "\n", encoding="utf-8")
    cfg_hash = config_hash(cfg)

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
        run_specs(specs, timeout_s=timeout_s, plugins=cfg.get("plugins"), sink=sink, env_info=env_info,
                  cfg_hash=cfg_hash, tracemalloc=bool(cfg.get("tracemalloc", True)))
    finally:
        if out_fh is not None:
            out_fh.close()
    print(f"{len(specs)} runs, {len(specs) - n_bad} ok, {n_bad} not ok", file=sys.stderr)
    return 1 if (args.fail_on_error and n_bad) else 0


if __name__ == "__main__":
    sys.exit(main())
