#!/usr/bin/env python
"""Progress of an experiment run (W4-C5): % done, statuses, NaN metrics, rate and ETA.

Usage::

    .venv/bin/python scripts/progress.py                                  # E1 defaults
    .venv/bin/python scripts/progress.py experiments/configs/e1.yaml --out results/e1/runs.jsonl

Reads the config (expanded exactly like the runner, so run ids match) and the
JSONL ``out`` file while the runner is still writing it: unparseable lines
(a torn last line) are counted and skipped; rows of run ids that are not in
the config are reported as "foreign". For a run id with several rows the last
row with a final status wins (same rule as the runner's resume).

* **NaN metrics**: on ``ok`` rows that found a path, a core metric
  (``length``, ``offline_time_s``, ``online_time_s``; for ``gcs`` also ``lb``,
  ``gap_relax``) that is missing, ``null`` (the runner writes non-finite
  floats as ``null``) or a non-finite number; plus any non-finite number
  anywhere in ``metrics``.
* **Rate**: rows of the latest runner invocation (same ``env.timestamp``)
  divided by the time from that timestamp to the last write of the file
  (mtime); if that is not available, 60 / mean ``wall_time_s``.
* **ETA**: pending runs of each label x mean ``wall_time_s`` of the finished
  runs of that label (overall mean for labels with no finished run), scaled
  by the observed overhead between runs when the session rate is known.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import os
import sys
from pathlib import Path
from typing import Any, Iterable

ROOT = Path(__file__).resolve().parents[1]
_SRC = ROOT / "src"
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

DEFAULT_CONFIG = ROOT / "experiments" / "configs" / "e1.yaml"
FINAL_STATUSES = ("ok", "error", "timeout")
CORE_METRICS = ("length", "offline_time_s", "online_time_s")
EXTRA_METRICS = {"gcs": ("lb", "gap_relax")}


def spec_label(method: str, params: dict | None) -> str:
    """Same labels as the runner's dry run / tables: ``gcs`` split by decomposition kind."""
    if method in ("gcs", "gcs_micp"):
        return f"{method}_{(params or {}).get('kind') or 'cdt'}"
    return str(method)


def read_rows(path: str | os.PathLike) -> tuple[list[dict], int]:
    """Parsed rows of a JSONL file and the number of unparseable lines (torn tail, garbage).

    A missing file gives ``([], 0)``. Never raises on bad content.
    """
    rows: list[dict] = []
    bad = 0
    p = Path(path)
    if not p.exists():
        return rows, 0
    with open(p, "rb") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue
            try:
                row = json.loads(line.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                bad += 1
                continue
            if isinstance(row, dict):
                rows.append(row)
            else:
                bad += 1
    return rows, bad


def _non_finite(x: Any) -> bool:
    return isinstance(x, float) and not math.isfinite(x)


def _walk_non_finite(obj: Any) -> bool:
    if isinstance(obj, dict):
        return any(_walk_non_finite(v) for v in obj.values())
    if isinstance(obj, (list, tuple)):
        return any(_walk_non_finite(v) for v in obj)
    return _non_finite(obj)


def nan_metrics(row: dict) -> list[str]:
    """Names of NaN-like metrics of a row (empty for non-``ok`` rows: they are censored)."""
    if row.get("status") != "ok":
        return []
    m = row.get("metrics")
    if not isinstance(m, dict):
        return ["metrics"]
    bad: list[str] = []
    if m.get("found"):
        for k in CORE_METRICS + EXTRA_METRICS.get(str(row.get("method")), ()):
            v = m.get(k)
            if v is None or _non_finite(v) or not isinstance(v, (int, float)):
                bad.append(k)
    for k, v in m.items():
        if k not in bad and _walk_non_finite(v):
            bad.append(k)
    return bad


def _parse_ts(ts: Any) -> float | None:
    if not isinstance(ts, str):
        return None
    try:
        d = _dt.datetime.fromisoformat(ts)
    except ValueError:
        return None
    if d.tzinfo is None:
        d = d.replace(tzinfo=_dt.timezone.utc)
    return d.timestamp()


def summarize(specs: list[dict], rows: Iterable[dict], bad_lines: int = 0,
              mtime: float | None = None) -> dict:
    """Progress summary of ``rows`` against the run specs of a config.

    ``mtime``: last-write time of the JSONL (epoch seconds) for the session rate.
    """
    spec_by_id = {s["run_id"]: s for s in specs}
    final: dict[str, dict] = {}
    foreign: set[str] = set()
    n_rows = 0
    for r in rows:
        n_rows += 1
        rid = r.get("run_id")
        if not rid or r.get("status") not in FINAL_STATUSES:
            continue
        rid = str(rid)
        if rid not in spec_by_id:
            foreign.add(rid)
            continue
        final[rid] = r

    labels: dict[str, dict] = {}
    for s in specs:
        lab = spec_label(s["method"], s.get("params"))
        d = labels.setdefault(lab, {"total": 0, "done": 0, "ok": 0, "error": 0, "timeout": 0,
                                    "nan": 0, "wall": []})
        d["total"] += 1
        r = final.get(s["run_id"])
        if r is None:
            continue
        d["done"] += 1
        d[r["status"]] += 1
        if nan_metrics(r):
            d["nan"] += 1
        w = r.get("wall_time_s")
        if isinstance(w, (int, float)) and math.isfinite(w):
            d["wall"].append(float(w))

    nan_keys: dict[str, int] = {}
    for r in final.values():
        for k in nan_metrics(r):
            nan_keys[k] = nan_keys.get(k, 0) + 1

    total = len(specs)
    done = len(final)
    counts = {st: sum(d[st] for d in labels.values()) for st in FINAL_STATUSES}
    all_wall = [w for d in labels.values() for w in d["wall"]]
    mean_all = sum(all_wall) / len(all_wall) if all_wall else None

    # Session rate: rows of the latest runner invocation over (last write - start).
    rate, rate_src = None, None
    ts_rows: dict[float, int] = {}
    for r in final.values():
        t = _parse_ts((r.get("env") or {}).get("timestamp"))
        if t is not None:
            ts_rows[t] = ts_rows.get(t, 0) + 1
    if ts_rows and mtime is not None:
        start = max(ts_rows)
        elapsed = mtime - start
        if elapsed > 0:
            rate, rate_src = 60.0 * ts_rows[start] / elapsed, "session"
    if rate is None and mean_all:
        rate, rate_src = 60.0 / mean_all, "wall_time"

    # ETA: per-label mean wall time for the pending runs, scaled by the between-run overhead.
    eta_s = None
    if mean_all:
        eta_s = 0.0
        for d in labels.values():
            per = sum(d["wall"]) / len(d["wall"]) if d["wall"] else mean_all
            eta_s += (d["total"] - d["done"]) * per
        if rate_src == "session":
            eta_s *= max(1.0, (60.0 / rate) / mean_all)
    elif rate:
        eta_s = 60.0 * (total - done) / rate
    if total == done:
        eta_s = 0.0

    return {
        "total": total, "done": done, "pending": total - done,
        "pct": 100.0 * done / total if total else 100.0,
        "counts": counts, "nan_rows": sum(d["nan"] for d in labels.values()), "nan_keys": nan_keys,
        "labels": {k: {kk: vv for kk, vv in v.items() if kk != "wall"} for k, v in labels.items()},
        "rows": n_rows, "bad_lines": bad_lines, "foreign": len(foreign),
        "rate_per_min": rate, "rate_source": rate_src, "eta_s": eta_s,
    }


def _fmt_dur(s: float | None) -> str:
    if s is None:
        return "unknown"
    s = int(round(s))
    d, s = divmod(s, 86400)
    h, s = divmod(s, 3600)
    m, s = divmod(s, 60)
    return (f"{d}d " if d else "") + f"{h:d}h{m:02d}m{s:02d}s"


def format_report(summary: dict, out_path: str | None = None) -> str:
    s = summary
    lines = []
    if out_path:
        lines.append(f"file: {out_path}  ({s['rows']} rows, {s['bad_lines']} unparseable lines, "
                     f"{s['foreign']} foreign run ids)")
    c = s["counts"]
    lines.append(f"overall: {s['done']}/{s['total']} runs ({s['pct']:.1f}%)  "
                 f"ok={c['ok']} error={c['error']} timeout={c['timeout']}  NaN-metric rows={s['nan_rows']}")
    if s["nan_keys"]:
        lines.append("  NaN metrics: " + ", ".join(f"{k}={v}" for k, v in sorted(s["nan_keys"].items())))
    rate = s["rate_per_min"]
    lines.append(f"rate: {rate:.1f} runs/min ({s['rate_source']})" if rate else "rate: unknown (no finished runs)")
    eta = s["eta_s"]
    when = ""
    if eta:
        when = "  (~" + (_dt.datetime.now() + _dt.timedelta(seconds=eta)).strftime("%Y-%m-%d %H:%M") + ")"
    lines.append(f"ETA: {_fmt_dur(eta)}{when}")
    lines.append("")
    lines.append(f"{'label':<16} {'done':>7} {'total':>7} {'%':>6} {'ok':>7} {'error':>6} {'timeout':>7} {'NaN':>5}")
    for lab, d in sorted(s["labels"].items()):
        pct = 100.0 * d["done"] / d["total"] if d["total"] else 100.0
        lines.append(f"{lab:<16} {d['done']:>7} {d['total']:>7} {pct:>5.1f}% {d['ok']:>7} {d['error']:>6} "
                     f"{d['timeout']:>7} {d['nan']:>5}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    from gcsplan.experiments.runner import expand_config, load_config

    ap = argparse.ArgumentParser(description="Progress of an experiment run (% done, statuses, NaN, rate, ETA).")
    ap.add_argument("config", nargs="?", default=str(DEFAULT_CONFIG), help="YAML config (default: E1)")
    ap.add_argument("--out", help="JSONL rows (default: the config's 'out')")
    ap.add_argument("--json", action="store_true", help="print the summary as JSON")
    args = ap.parse_args(argv)

    cfg = load_config(args.config)
    out_path = args.out or cfg.get("out")
    if not out_path:
        print("error: no --out and no 'out' in the config", file=sys.stderr)
        return 2
    p = Path(out_path)
    if not p.is_absolute() and not p.exists():  # config paths are relative to the repo root
        p = ROOT / p
    specs = expand_config(cfg)
    rows, bad = read_rows(p)
    mtime = p.stat().st_mtime if p.exists() else None
    summary = summarize(specs, rows, bad, mtime)
    if args.json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    else:
        if not p.exists():
            print(f"note: {p} does not exist yet (nothing run)")
        print(format_report(summary, str(p)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
