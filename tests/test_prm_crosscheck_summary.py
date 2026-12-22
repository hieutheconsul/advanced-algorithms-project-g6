"""Generated OMPL cross-check summary (W4-C2 re-run, G4 decision 4): numbers come from the runs, not by hand."""

from __future__ import annotations

import math

import pytest

from gcsplan.crosscheck.prm_ompl import METHODS, _write_csv, read_runs, summarize, summary_markdown


def _rows():
    rows = []
    for mi, m in enumerate(METHODS):
        for fam in ("random_convex", "random_nonconvex"):
            for s in range(3):
                for seed in range(4):
                    ratio = 1.0 + 0.01 * (mi + 1) + 0.001 * seed
                    rows.append({"map": f"{fam}_40_s{s}", "method": m, "seed": seed, "budget_s": 1.0,
                                 "L_star": 10.0, "cost_ratio": ratio, "length": 10.0 * ratio, "found": True,
                                 "n_samples": 1000 * (3 - mi) + seed, "n_edges": 50, "collision_checks": 70,
                                 "point_checks": 0, "time_s": 1.0, "status": "ok"})
    return rows


def test_read_runs_roundtrip(tmp_path):
    rows = _rows()
    rows[0] = {**rows[0], "cost_ratio": math.inf, "found": False}
    _write_csv(tmp_path / "prm_runs.csv", rows)
    back = read_runs(tmp_path / "prm_runs.csv")
    assert len(back) == len(rows)
    assert back[0]["found"] is False and math.isinf(back[0]["cost_ratio"])
    assert back[1]["n_samples"] == rows[1]["n_samples"] and back[1]["cost_ratio"] == pytest.approx(rows[1]["cost_ratio"])
    assert summarize(back)[0]["n_seeds"] == 4


def test_summary_numbers_are_computed():
    pytest.importorskip("statsmodels")
    md = summary_markdown(_rows(), elapsed_s=12.0, workers=5)
    # per map: median over seeds 0..3 of 1 + 0.01 (mi + 1) + 0.001 seed
    assert "| OMPL PRMstar | 1.0115 [1.0115–1.0115]" in md
    assert "| ours, knn | 1.0315 [1.0315–1.0315]" in md
    assert "| 3002 | 1.00 |" in md and "| 2002 | 0.67 |" in md  # median n and n / OMPL
    assert "72 runs in 12 s" in md
    assert "Paired Wilcoxon" in md and "Before / after" in md
    assert "0 run(s) are below L\\*" in md
