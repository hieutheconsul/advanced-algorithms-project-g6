"""Tests for analysis/plots.py (W5-C5): log-log fit on synthetic data, censoring, theory overlay, stamp."""

from __future__ import annotations

import importlib.util
import json
import math
import re
import sys
import zlib
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("analysis_plots", ROOT / "analysis" / "plots.py")
plots = importlib.util.module_from_spec(_spec)
sys.modules["analysis_plots"] = plots
_spec.loader.exec_module(plots)

import matplotlib  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402


def _synthetic(slope=1.5, c=2e-3, noise=0.03, seed=0):
    rng = np.random.default_rng(seed)
    x = np.repeat(2.0 ** np.arange(4, 14), 5)
    y = c * x**slope * np.exp(rng.normal(0.0, noise, len(x)))
    return x, y


def test_backend_and_fonttype():
    assert matplotlib.get_backend().lower() == "agg"
    assert matplotlib.rcParams["pdf.fonttype"] == 42


def test_known_slope_recovered():
    x, y = _synthetic(slope=1.5)
    fig, ax = plots.new_figure()
    fit = plots.loglog_with_fit(ax, x, y, label="synthetic")
    plt.close(fig)
    assert isinstance(fit, plots.FitResult)
    assert abs(fit.slope - 1.5) < 3 * fit.se + 0.01
    assert 0 < fit.se < 0.02
    assert fit.n_points == len(x)
    assert fit.fit_range == (16.0, 8192.0)
    assert math.isclose(10**fit.intercept, 2e-3, rel_tol=0.1)
    assert fit.r2 > 0.99


def test_exact_power_law_zero_se():
    x = 2.0 ** np.arange(3, 10)
    fig, ax = plots.new_figure()
    fit = plots.loglog_with_fit(ax, x, 5 * x**3)
    plt.close(fig)
    assert math.isclose(fit.slope, 3.0, abs_tol=1e-12)
    assert fit.se < 1e-10
    assert math.isclose(10**fit.intercept, 5.0, rel_tol=1e-9)


def test_fit_min_restricts_to_asymptotic_regime():
    # constant overhead dominates small x: y = 1 + 1e-4 x^2
    x = 2.0 ** np.arange(2, 15)
    y = 1.0 + 1e-4 * x**2
    fig, ax = plots.new_figure()
    full = plots.loglog_with_fit(ax, x, y)
    asym = plots.loglog_with_fit(ax, x, y, fit_min=2**11)
    plt.close(fig)
    assert full.slope < 1.8
    assert abs(asym.slope - 2.0) < 0.05
    assert asym.n_points == 4 and asym.fit_range == (2048.0, 16384.0)


def test_censored_excluded_and_hollow():
    x, y = _synthetic(slope=2.0, noise=0.01)
    cens = x >= 4096
    y_c = y.copy()
    y_c[cens] = 1.0  # timeout value (a lower bound), would bend the fit if used
    fig, ax = plots.new_figure()
    fit = plots.loglog_with_fit(ax, x, y_c, censored=cens, color="#257de0")
    assert abs(fit.slope - 2.0) < 0.02
    assert fit.n_censored == int(cens.sum())
    assert fit.n_points == int((~cens).sum())
    assert fit.fit_range[1] == 2048.0
    hollow = [ln for ln in ax.lines if ln.get_markerfacecolor() == "none"]
    assert len(hollow) == 1
    hx = np.asarray(hollow[0].get_xdata())
    assert len(hx) == int(cens.sum()) and (hx >= 4096).all()
    plt.close(fig)


def test_nonpositive_dropped_and_too_few_points():
    fig, ax = plots.new_figure()
    fit = plots.loglog_with_fit(ax, [1, 2, 4, 8, 16], [0.0, np.nan, 4, 8, 16])
    assert fit.n_dropped == 2 and fit.n_points == 3 and math.isclose(fit.slope, 1.0)
    with pytest.raises(ValueError):
        plots.loglog_with_fit(ax, [1, 2, 4], [1, 2, 4], censored=[True, True, False])
    with pytest.raises(ValueError):
        plots.loglog_with_fit(ax, [1, 2], [1, 2, 3])
    two = plots.loglog_with_fit(ax, [1, 2], [1, 4])
    assert math.isnan(two.se) and math.isclose(two.slope, 2.0)
    plt.close(fig)


def test_theory_overlay_passes_through_median():
    x, y = _synthetic(slope=1.0, noise=0.02)
    fig, ax = plots.new_figure()
    before = len(ax.lines)
    plots.loglog_with_fit(ax, x, y, theory=[("n log n", plots.nlogn), ("n", 1)], fit_min=2**8)
    labels = [ln.get_label() for ln in ax.lines[before:]]
    assert "n log n" in labels and "n" in labels
    m = x >= 2**8
    c = plots.theory_scale(1, x[m], y[m])
    assert math.isclose(np.median(np.log10(y[m]) - np.log10(c * x[m])), 0.0, abs_tol=1e-12)
    # exponent and callable forms agree
    assert math.isclose(plots.theory_scale(2, x, y), plots.theory_scale(lambda t: t**2, x, y))
    plt.close(fig)


def test_label_contains_slope():
    x = 2.0 ** np.arange(3, 10)
    fig, ax = plots.new_figure()
    plots.loglog_with_fit(ax, x, x**2 * (1 + 0.01 * np.sin(x)), label="data")
    assert any(re.fullmatch(r"data \(slope 1\.99\d ± 0\.00\d\)", ln.get_label()) for ln in ax.lines)
    plt.close(fig)


def _pdf_text(raw: bytes) -> bytes:
    """Raw PDF plus decompressed streams (the Info dict may sit in either)."""
    out = [raw]
    for part in raw.split(b"stream")[1:]:
        body = part.split(b"endstream")[0].strip(b"\r\n")
        try:
            out.append(zlib.decompress(body))
        except zlib.error:
            pass
    return b"\n".join(out)


def test_save_fig_stamps_pdf(tmp_path):
    fig, ax = plots.new_figure()
    ax.plot([1, 2], [1, 2])
    p = plots.save_fig(fig, tmp_path / "sub" / "f.pdf", script="analysis/test_script.py", ghash="abc1234")
    raw = _pdf_text(p.read_bytes())
    assert b"AUTO-GENERATED by analysis/test_script.py @ abc1234: do not edit" in raw
    assert b"script=analysis/test_script.py; git=abc1234" in raw
    assert b"CreationDate" not in raw
    assert b"/Type3" not in raw  # fonttype 42


def test_save_fig_deterministic(tmp_path):
    def make(path):
        fig, ax = plots.new_figure()
        plots.loglog_with_fit(ax, [1, 2, 4, 8], [1, 4, 16, 64], label="a")
        return plots.save_fig(fig, path, script="s.py", ghash="h").read_bytes()

    assert make(tmp_path / "a.pdf") == make(tmp_path / "b.pdf")


def test_save_fig_png(tmp_path):
    fig, ax = plots.new_figure()
    ax.plot([1, 2], [1, 2])
    p = plots.save_fig(fig, tmp_path / "f.png", script="x.py", ghash="h1")
    assert b"AUTO-GENERATED by x.py @ h1" in p.read_bytes()


def test_fit_text_digits():
    f = plots.FitResult(1.1834, 0.0042, 0.0, 5, (1.0, 2.0))
    assert f.text() == "slope 1.183 ± 0.004"
    assert plots.FitResult(1.2, 0.017, 0.0, 5, (1.0, 2.0)).text() == "slope 1.20 ± 0.02"
    assert plots.FitResult(2.0, float("nan"), 0.0, 2, (1.0, 2.0)).text() == "slope 2.00 ± n/a"


def test_median_by_x():
    xs, ys, cs = plots.median_by_x([1, 1, 2, 2, 2], [1, 3, 5, 6, 100], [False, False, False, True, False])
    assert xs.tolist() == [1, 2] and ys.tolist() == [2, 6] and cs.tolist() == [False, True]


def test_e2_prm_figure_from_rows(tmp_path):
    rows = []
    for mp in range(2):
        for n in (256, 512, 1024, 2048, 4096):
            for s in range(3):
                rid = f"{mp}-{n}-{s}"
                ok = not (n == 4096 and s == 0 and mp == 0)
                rows.append({"run_id": rid, "method": "prmstar", "params": {"n_samples": n},
                             "instance_name": f"map{mp}", "status": "ok" if ok else "timeout",
                             "wall_time_s": 9.0,
                             "metrics": {"offline_time_s": 1e-5 * n * math.log(n) * (1 + 0.01 * s),
                                         "collision_checks": 7 * n * math.log(n)} if ok else {}})
    jl = tmp_path / "prm.jsonl"
    jl.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    out = tmp_path / "e2.pdf"
    assert plots.main(["e2_prm", str(jl), "--out", str(out), "--fit-min", "512"]) == 0
    assert out.exists()
    fits = json.loads((tmp_path / "prm_fits.json").read_text())["fits"]
    assert 1.0 < fits["collision_checks"]["slope"] < 1.2
    assert fits["offline_time_s"]["n_censored"] == 1
