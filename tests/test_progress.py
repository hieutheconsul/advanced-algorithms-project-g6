"""Tests for scripts/progress.py (W4-C5) on synthetic configs and JSONL files."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("progress", ROOT / "scripts" / "progress.py")
progress = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(progress)

TS = "2026-12-21T10:00:00+00:00"
T0 = progress._parse_ts(TS)


def _specs() -> list[dict]:
    specs = []
    for i in range(4):
        specs.append({"run_id": f"v{i}", "method": "vg_sweep", "params": {}})
    for i in range(4):
        specs.append({"run_id": f"g{i}", "method": "gcs", "params": {"kind": "cdt"}})
    for i in range(2):
        specs.append({"run_id": f"b{i}", "method": "gcs", "params": {"kind": "boxes"}})
    return specs


def _row(rid, method="vg_sweep", status="ok", wall=2.0, ts=TS, **metrics):
    m = {"found": True, "length": 1.0, "offline_time_s": 0.1, "online_time_s": 0.1}
    if method == "gcs":
        m.update(lb=0.9, gap_relax=0.1)
    m.update(metrics)
    return {"run_id": rid, "method": method, "status": status, "wall_time_s": wall,
            "metrics": m if status == "ok" else {}, "env": {"timestamp": ts}}


def test_summary_counts_labels_and_statuses():
    rows = [_row("v0"), _row("v1"), _row("v2", status="error"), _row("g0", "gcs", wall=4.0),
            _row("g1", "gcs", status="timeout", wall=4.0)]
    s = progress.summarize(_specs(), rows)
    assert s["total"] == 10 and s["done"] == 5 and s["pending"] == 5
    assert s["pct"] == pytest.approx(50.0)
    assert s["counts"] == {"ok": 3, "error": 1, "timeout": 1}
    labs = s["labels"]
    assert set(labs) == {"vg_sweep", "gcs_cdt", "gcs_boxes"}
    assert labs["vg_sweep"]["done"] == 3 and labs["vg_sweep"]["error"] == 1
    assert labs["gcs_cdt"]["timeout"] == 1 and labs["gcs_boxes"]["done"] == 0
    assert s["nan_rows"] == 0


def test_nan_metrics_detection():
    rows = [
        _row("v0", length=None),                      # runner writes non-finite as null
        _row("v1", online_time_s=float("nan")),       # literal NaN (json.loads accepts it)
        _row("g0", "gcs", lb=None),                   # gcs-specific core metric
        _row("g1", "gcs", found=False, length=None, gap_relax=None),  # no path: null length is fine
        _row("g2", "gcs", extra=[1.0, float("inf")]),  # non-finite anywhere in metrics
        _row("v2", status="error"),                   # censored rows are not NaN rows
    ]
    s = progress.summarize(_specs(), rows)
    assert s["nan_rows"] == 4
    assert s["nan_keys"] == {"length": 1, "online_time_s": 1, "lb": 1, "extra": 1}
    assert s["labels"]["vg_sweep"]["nan"] == 2 and s["labels"]["gcs_cdt"]["nan"] == 2


def test_last_final_row_wins_and_foreign_and_nonfinal_ignored():
    rows = [_row("v0", status="error"), _row("v0"), _row("zz"), {"run_id": "v1", "status": None},
            {"no_run_id": True}]
    s = progress.summarize(_specs(), rows)
    assert s["done"] == 1 and s["counts"]["ok"] == 1 and s["counts"]["error"] == 0
    assert s["foreign"] == 1 and s["rows"] == 5


def test_rate_and_eta_from_session_timestamp():
    # 4 rows in a session that started at T0 and last wrote at T0 + 120 s -> 2 runs/min.
    old = "2026-12-20T09:00:00+00:00"
    rows = [_row("v0", ts=old), _row("v1", ts=old)] + [_row(f"g{i}", "gcs", wall=10.0) for i in range(4)]
    s = progress.summarize(_specs(), rows, mtime=T0 + 120.0)
    assert s["rate_source"] == "session"
    assert s["rate_per_min"] == pytest.approx(2.0)
    # pending: 2 vg (mean 2 s) + 2 boxes (overall mean (2+2+40)/6) ; scaled by 30 s/run vs mean
    mean_all = (2 * 2.0 + 4 * 10.0) / 6
    expect = (2 * 2.0 + 2 * mean_all) * (30.0 / mean_all)
    assert s["eta_s"] == pytest.approx(expect)


def test_rate_falls_back_to_wall_times():
    rows = [_row("v0", wall=3.0, ts=None), _row("v1", wall=3.0, ts=None)]
    s = progress.summarize(_specs(), rows, mtime=None)
    assert s["rate_source"] == "wall_time" and s["rate_per_min"] == pytest.approx(20.0)
    # 2 vg pending at 3 s + 6 others at overall mean 3 s
    assert s["eta_s"] == pytest.approx(8 * 3.0)


def test_empty_and_complete():
    s = progress.summarize(_specs(), [])
    assert s["done"] == 0 and s["rate_per_min"] is None and s["eta_s"] is None
    assert "unknown" in progress.format_report(s)
    rows = [_row(sp["run_id"], sp["method"]) for sp in _specs()]
    s = progress.summarize(_specs(), rows)
    assert s["pct"] == 100.0 and s["eta_s"] == 0.0


def test_read_rows_torn_and_garbage(tmp_path):
    p = tmp_path / "runs.jsonl"
    good = [_row("v0"), _row("v1")]
    p.write_text(json.dumps(good[0]) + "\n\nnot json\n" + json.dumps(good[1]) + "\n" + json.dumps(_row("v2"))[:25])
    rows, bad = progress.read_rows(p)
    assert [r["run_id"] for r in rows] == ["v0", "v1"] and bad == 2
    assert progress.read_rows(tmp_path / "missing.jsonl") == ([], 0)


def test_format_report_lists_labels():
    s = progress.summarize(_specs(), [_row("v0"), _row("g0", "gcs", lb=None)])
    txt = progress.format_report(s, "x.jsonl")
    assert "overall: 2/10 runs (20.0%)" in txt and "NaN-metric rows=1" in txt
    assert "gcs_cdt" in txt and "gcs_boxes" in txt and "lb=1" in txt


def test_cli_on_runner_config(tmp_path):
    """End to end: a real config (expanded by the runner) + a partial, torn JSONL."""
    from gcsplan.experiments.runner import expand_config, load_config

    cfg = tmp_path / "c.yaml"
    out = tmp_path / "runs.jsonl"
    cfg.write_text(f"out: {out}\ninstances:\n  - {{family: random_convex, size: 20, seeds: [0, 1]}}\n"
                   "methods:\n  - {name: vg_sweep}\n  - {name: prmstar, params: {n_samples: 50}, seeds: [0, 1]}\n")
    specs = expand_config(load_config(cfg))
    assert len(specs) == 6
    rows = [_row(specs[0]["run_id"]), _row(specs[1]["run_id"], "prmstar", status="timeout")]
    out.write_text("".join(json.dumps(r) + "\n" for r in rows) + '{"run_id": "torn')
    env = dict(os.environ, PYTHONPATH=str(ROOT / "src"))
    p = subprocess.run([sys.executable, str(ROOT / "scripts" / "progress.py"), str(cfg), "--json"],
                       capture_output=True, text=True, env=env, timeout=120)
    assert p.returncode == 0, p.stderr
    s = json.loads(p.stdout)
    assert s["total"] == 6 and s["done"] == 2 and s["bad_lines"] == 1
    assert s["counts"] == {"ok": 1, "error": 0, "timeout": 1}
    assert set(s["labels"]) == {"vg_sweep", "prmstar"}
    p = subprocess.run([sys.executable, str(ROOT / "scripts" / "progress.py"), str(cfg)],
                       capture_output=True, text=True, env=env, timeout=120)
    assert p.returncode == 0 and "33.3%" in p.stdout
