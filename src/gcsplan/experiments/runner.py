"""Experiment runner (W2-C6): YAML config -> run specs -> fresh subprocess per run.

Config format (YAML)::

    timeout_s: 60                 # per-run wall-clock limit (default 60)
    out: results/smoke.jsonl      # optional; rows are also appended here
    resume: true                  # skip run_ids already final in 'out' (default true)
    tracemalloc: true             # measure tracemalloc peak in the child (default true)
    method_seeds: [0]             # default seeds for randomised methods
    plugins: [my_pkg.my_methods]  # optional modules that register extra methods
    instances:
      - {family: random_convex, size: 30, seeds: [0, 1]}   # optional "params": generator kwargs
      - {trap: enclosed_goal}
    methods:
      - {name: vg_naive}
      - {name: prmstar, params: {n_samples: 500}, seeds: [0, 1]}
      - {name: vg_sweep, repeats: 5}   # deterministic: 5 timing repetitions

Expansion: instance x method x method-seed. Deterministic methods (registered
without ``randomized=True``) get a single run with ``seed = None`` (or
``repeats: k`` runs with ``repeat = 0..k-1``, for repeated timing, Plan §2.4);
randomised methods get one run per seed (``methods[i].seeds`` overrides
``method_seeds``). Any ``seeds`` list may also be written as a range
``{start: 1000, count: 30}`` (= 1000..1029).

Resume (W4-C4): when ``out`` exists and ``resume`` is true (default; CLI
``--no-resume`` turns it off), run ids that already have a row with a final
status (``ok``/``error``/``timeout``) are skipped, so a killed runner can be
restarted with the same command without duplicating rows. A torn last line
(runner killed mid-write) is cut off first. Rows are flushed and fsync'ed one
at a time; SIGTERM is turned into a clean exit (the running child is killed).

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

#: Statuses that mark a run as finished (skipped on resume; censored if not ``ok``).
FINAL_STATUSES: frozenset[str] = frozenset({"ok", "error", "timeout"})

#: Config keys that do not change what is computed (ignored by :func:`config_hash`).
_NON_SEMANTIC_KEYS = ("out", "resume")

#: Dry-run estimate: seconds per run when no history is available for a method.
DEFAULT_EST_S = 5.0
#: Dry-run estimate: history file used by default (W3 milestone, tuning seeds).
DEFAULT_HISTORY = Path(__file__).resolve().parents[3] / "results" / "milestone_w3" / "runs.jsonl"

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


def seed_list(x: Any) -> list[int]:
    """Seeds from a config value: a list, a single int, or ``{start, count}`` (a range)."""
    if isinstance(x, dict):
        if set(x) != {"start", "count"}:
            raise ValueError(f"seed range must be {{start, count}}: {x!r}")
        start, count = int(x["start"]), int(x["count"])
        if count < 0:
            raise ValueError(f"seed range count must be >= 0: {x!r}")
        return list(range(start, start + count))
    if isinstance(x, (list, tuple)):
        return [int(v) for v in x]
    if isinstance(x, (int, str)) and not isinstance(x, bool):
        return [int(x)]
    raise ValueError(f"bad seeds value: {x!r}")


def _instance_specs(entries: Iterable[dict]) -> Iterator[dict]:
    for e in entries:
        if "trap" in e:
            yield {"trap": str(e["trap"])}
            continue
        if "team" in e:
            yield {"team": str(e["team"])}
            continue
        if "family" not in e or "size" not in e:
            raise ValueError(f"instance entry needs 'trap', 'team' or 'family'+'size': {e!r}")
        seeds = e.get("seeds", [e["seed"]] if "seed" in e else None)
        if seeds is None:
            raise ValueError(f"instance entry needs 'seeds': {e!r}")
        for s in seed_list(seeds):
            spec = {"family": str(e["family"]), "size": int(e["size"]), "seed": int(s)}
            if e.get("params"):
                spec["params"] = dict(e["params"])
            yield spec


def config_hash(cfg: dict) -> str:
    """Stable 16-hex hash of a config, ignoring ``out`` and ``resume`` (they change no result)."""
    return stable_hash({k: v for k, v in cfg.items() if k not in _NON_SEMANTIC_KEYS})


def run_id(spec: dict) -> str:
    """Stable 16-hex id of a run: hash of (instance spec, method, params, seed[, repeat]).

    ``repeat`` enters the key only when set, so ids of configs without
    ``repeats`` are unchanged (resume relies on stable ids).
    """
    key = {k: spec.get(k) for k in ("instance", "method", "params", "seed")}
    if spec.get("repeat") is not None:
        key["repeat"] = int(spec["repeat"])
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
        repeats = int(m.get("repeats", 1))
        if info.randomized:
            if "repeats" in m:
                raise ValueError(f"method {info.name!r} is randomised: use 'seeds', not 'repeats'")
            variants = [(int(s), None) for s in seed_list(m.get("seeds", default_seeds))]
        elif repeats < 1:
            raise ValueError(f"repeats must be >= 1: {m!r}")
        else:
            variants = [(None, None)] if repeats == 1 else [(None, i) for i in range(repeats)]
        methods.append((info.name, dict(m.get("params") or {}), variants))

    specs: list[dict] = []
    for inst in _instance_specs(cfg.get("instances") or []):
        for name, params, variants in methods:
            for seed, rep in variants:
                spec = {"instance": inst, "method": name, "params": params, "seed": seed}
                if rep is not None:
                    spec["repeat"] = rep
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
        "family": "trap" if "trap" in inst else ("team" if "team" in inst else inst["family"]),
        "size": inst.get("size"),
        "instance_seed": inst.get("seed"),
        "instance_name": inst.get("trap") or inst.get("team"),
        "instance": inst,
        "instance_hash": None,
        "method": spec["method"],
        "params": spec["params"],
        "seed": spec["seed"],
        "repeat": spec.get("repeat"),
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
# Resume (W4-C4)
# --------------------------------------------------------------------------- #


def repair_jsonl_tail(path: str | os.PathLike) -> int:
    """Cut a torn last line (no trailing newline) off ``path``; return the bytes removed.

    A runner killed in the middle of a write can leave a partial JSON line;
    appending after it would glue the next row onto it. Complete lines are
    never touched.
    """
    p = Path(path)
    if not p.exists():
        return 0
    with open(p, "rb+") as fh:
        fh.seek(0, os.SEEK_END)
        size = fh.tell()
        if size == 0:
            return 0
        fh.seek(size - 1)
        if fh.read(1) == b"\n":
            return 0
        # Scan backwards for the last newline.
        pos, chunk = size, 65536
        cut = 0
        while pos > 0:
            start = max(0, pos - chunk)
            fh.seek(start)
            buf = fh.read(pos - start)
            i = buf.rfind(b"\n")
            if i >= 0:
                cut = start + i + 1
                break
            pos = start
        fh.truncate(cut)
        return size - cut


def completed_runs(path: str | os.PathLike) -> dict[str, dict]:
    """``run_id -> row`` for rows of ``path`` with a final status (last row wins).

    Unparseable lines and rows without a final status are ignored, so their
    runs are executed again on resume. A missing file gives ``{}``.
    """
    import json

    done: dict[str, dict] = {}
    p = Path(path)
    if not p.exists():
        return done
    with open(p, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(row, dict) and row.get("run_id") and row.get("status") in FINAL_STATUSES:
                done[str(row["run_id"])] = row
    return done


def pending_specs(specs: list[dict], done: dict[str, Any] | Iterable[str]) -> list[dict]:
    """The specs whose ``run_id`` is not in ``done``, in their original order."""
    done_ids = set(done)
    return [s for s in specs if s["run_id"] not in done_ids]


# --------------------------------------------------------------------------- #
# Dry-run estimate (W4-C3)
# --------------------------------------------------------------------------- #


def spec_label(method: str, params: dict | None) -> str:
    """Table label of a run: ``gcs``/``gcs_micp`` rows split by decomposition kind."""
    if method in ("gcs", "gcs_micp"):
        return f"{method}_{(params or {}).get('kind') or 'cdt'}"
    return method


def _median(xs: list[float]) -> float | None:
    xs = sorted(xs)
    if not xs:
        return None
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def history_medians(path: str | os.PathLike | None) -> tuple[dict[str, float], dict[str, float], float | None]:
    """Median ``wall_time_s`` of ``ok`` rows per label and per method, and the median start-up overhead.

    Overhead = ``wall_time_s - method_time_s`` (interpreter start-up + imports
    + instance build). Missing or unreadable history gives empty maps.
    """
    by_label: dict[str, list[float]] = {}
    by_method: dict[str, list[float]] = {}
    overhead: list[float] = []
    if path is None or not Path(path).exists():
        return {}, {}, None
    for row in completed_runs(path).values():
        w = row.get("wall_time_s")
        if row.get("status") != "ok" or not isinstance(w, (int, float)):
            continue
        by_label.setdefault(spec_label(row.get("method"), row.get("params")), []).append(float(w))
        by_method.setdefault(str(row.get("method")), []).append(float(w))
        mt = row.get("method_time_s")
        if isinstance(mt, (int, float)):
            overhead.append(float(w) - float(mt))
    return ({k: _median(v) for k, v in by_label.items()}, {k: _median(v) for k, v in by_method.items()},
            _median(overhead))


def estimate_duration(specs: list[dict], history: str | os.PathLike | None = DEFAULT_HISTORY,
                      default_s: float = DEFAULT_EST_S) -> dict:
    """Estimated sequential wall time of ``specs``.

    Per run: PRM* with ``budget_s`` -> ``budget_s`` + start-up overhead; else
    the history median for the run's label (e.g. ``gcs_cdt``), then for its
    method, then ``default_s``. History rows come from other sizes and
    settings, so this is an order-of-magnitude figure.

    Returns ``{"total_s", "by_label": {label: {"runs", "per_run_s", "source", "total_s"}}}``.
    """
    lab_med, meth_med, over = history_medians(history)
    over = over if over is not None else 1.0
    by_label: dict[str, dict] = {}
    for s in specs:
        lab = spec_label(s["method"], s.get("params"))
        params = s.get("params") or {}
        if s["method"] == "prmstar" and params.get("budget_s") is not None:
            per, src = float(params["budget_s"]) + over, "budget+overhead"
        elif lab in lab_med:
            per, src = lab_med[lab], "history"
        elif s["method"] in meth_med:
            per, src = meth_med[s["method"]], "history(method)"
        else:
            per, src = default_s, "constant"
        d = by_label.setdefault(lab, {"runs": 0, "per_run_s": per, "source": src, "total_s": 0.0})
        d["runs"] += 1
        d["total_s"] += per
    return {"total_s": sum(d["total_s"] for d in by_label.values()), "by_label": by_label,
            "history": str(history) if history is not None and Path(history).exists() else None}


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #


def _print_dry_run(specs: list[dict], todo: list[dict], history: str | None) -> None:
    """Run counts and an estimated duration of the runs still to do (all runs without resume)."""
    print(f"{len(specs)} runs")
    if len(todo) != len(specs):
        print(f"{len(specs) - len(todo)} already done in out (resume), {len(todo)} pending")
    est = estimate_duration(todo, history)
    src = est["history"] or f"none (constant {DEFAULT_EST_S:g} s/run)"
    print(f"estimate for {len(todo)} runs (sequential, per-run wall time incl. start-up; history: {src}):")
    for lab, d in sorted(est["by_label"].items()):
        print(f"  {lab:<20} {d['runs']:>7} runs x {d['per_run_s']:8.2f} s = {d['total_s'] / 3600:8.2f} h"
              f"  [{d['source']}]")
    print(f"total: {est['total_s'] / 3600:.1f} h ({est['total_s'] / 86400:.2f} days) on one core")


def main(argv: list[str] | None = None) -> int:
    import argparse
    import json
    import signal

    ap = argparse.ArgumentParser(description="Run an experiment config; one JSON line per run on stdout.")
    ap.add_argument("config", help="YAML config file")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the number of runs and an estimated duration, then exit")
    ap.add_argument("--estimate-from", default=str(DEFAULT_HISTORY),
                    help="JSONL whose per-method median wall times feed the dry-run estimate "
                         "(default: results/milestone_w3/runs.jsonl)")
    ap.add_argument("--out", help="also append JSONL rows to this file (overrides config 'out')")
    ap.add_argument("--timeout", type=float, help="per-run timeout in seconds (overrides config 'timeout_s')")
    res = ap.add_mutually_exclusive_group()
    res.add_argument("--resume", dest="resume", action="store_true", default=None,
                     help="skip run_ids already final in the out file (default; config 'resume')")
    res.add_argument("--no-resume", dest="resume", action="store_false",
                     help="run every spec again and append (analysis keeps the last row per run_id)")
    ap.add_argument("--fail-on-error", action="store_true", help="exit 1 if any run is not 'ok'")
    ap.add_argument("--env-out", help="where to write env.json (default: next to --out/'out', else results/env.json)")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    specs = expand_config(cfg)
    out_path = args.out or cfg.get("out")
    resume = bool(cfg.get("resume", True)) if args.resume is None else args.resume

    done: dict[str, dict] = {}
    if resume and out_path and Path(out_path).exists():
        done = completed_runs(out_path)
    todo = pending_specs(specs, done) if done else specs

    if args.dry_run:
        _print_dry_run(specs, todo, args.estimate_from)
        return 0

    timeout_s = float(args.timeout if args.timeout is not None else cfg.get("timeout_s", DEFAULT_TIMEOUT_S))
    cfg_hash = config_hash(cfg)
    out_fh = None
    if out_path:
        Path(out_path).parent.mkdir(parents=True, exist_ok=True)
        if resume:
            cut = repair_jsonl_tail(out_path)
            if cut:
                print(f"resume: removed a torn last line ({cut} bytes) from {out_path}", file=sys.stderr)
        elif Path(out_path).exists() and Path(out_path).stat().st_size:
            print(f"warning: --no-resume appends to existing {out_path}; rows of re-run ids are duplicated",
                  file=sys.stderr)
        out_fh = open(out_path, "a", encoding="utf-8")
    if done:
        mine = {s["run_id"] for s in specs}
        reused = [r for rid, r in done.items() if rid in mine]
        print(f"resume: {len(specs) - len(todo)} of {len(specs)} runs already in {out_path}; "
              f"{len(todo)} to run", file=sys.stderr)
        other_cfg = sum(1 for r in reused if r.get("config_hash") != cfg_hash)
        if other_cfg:
            print(f"warning: {other_cfg} reused rows have a different config_hash (config changed since)",
                  file=sys.stderr)

    env_info = collect()  # once per invocation, shared by all rows
    if done:
        commits = {(r.get("git") or {}).get("commit") for rid, r in done.items()}
        here = (env_info.get("git") or {}).get("commit")
        if commits - {here}:
            print(f"warning: reused rows come from other git commits {sorted(map(str, commits - {here}))}; "
                  f"now at {here} (E1 contract: a code change forces a re-run)", file=sys.stderr)
    env_path = Path(args.env_out) if args.env_out else (
        Path(out_path).parent / "env.json" if out_path else Path("results") / "env.json")
    env_path.parent.mkdir(parents=True, exist_ok=True)
    env_path.write_text(json.dumps(to_jsonable(env_info), indent=2, sort_keys=True) + "\n", encoding="utf-8")

    n_bad = 0

    def sink(row: dict) -> None:
        nonlocal n_bad
        line = dumps(row)
        print(line, flush=True)
        if out_fh is not None:
            out_fh.write(line + "\n")
            out_fh.flush()
            os.fsync(out_fh.fileno())
        if row["status"] != "ok":
            n_bad += 1
        print(f"[{row['status']}] {row['run_id']} {row['family']} {row['method']} seed={row['seed']} "
              f"{row.get('wall_time_s', 0):.2f}s", file=sys.stderr, flush=True)

    def _on_term(signum, frame):  # SIGTERM -> SystemExit: subprocess.run kills the child, files close
        raise SystemExit(128 + signum)

    old_term = signal.signal(signal.SIGTERM, _on_term)
    try:
        run_specs(todo, timeout_s=timeout_s, plugins=cfg.get("plugins"), sink=sink, env_info=env_info,
                  cfg_hash=cfg_hash, tracemalloc=bool(cfg.get("tracemalloc", True)))
    finally:
        signal.signal(signal.SIGTERM, old_term)
        if out_fh is not None:
            out_fh.close()
    print(f"{len(todo)} runs, {len(todo) - n_bad} ok, {n_bad} not ok"
          + (f" ({len(specs) - len(todo)} skipped by resume)" if len(todo) != len(specs) else ""),
          file=sys.stderr)
    return 1 if (args.fail_on_error and n_bad) else 0


if __name__ == "__main__":
    sys.exit(main())
