"""Tests for analysis/stats.py (W4-C1)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

pd = pytest.importorskip("pandas")
pytest.importorskip("statsmodels")

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis import stats as S  # noqa: E402


# ----------------------------------------------------------------- summaries


def test_median_iqr_hand():
    assert S.median_iqr([1, 2, 3, 4, 5]) == (3.0, 2.0, 4.0)
    assert S.median_iqr([4, 1, 3, 2]) == (2.5, 1.75, 3.25)
    assert S.median_iqr([1, np.nan, 3]) == (2.0, 1.5, 2.5)
    assert all(math.isnan(v) for v in S.median_iqr([]))


def test_bootstrap_deterministic_and_covers():
    x = np.random.default_rng(1).normal(10.0, 2.0, 200)
    a = S.bootstrap_ci(x, rng=7)
    b = S.bootstrap_ci(x, rng=np.random.default_rng(7))
    assert a == b
    # median bootstrap quantiles are discrete (may coincide across seeds): use the mean
    assert S.bootstrap_ci(x, stat=np.mean, rng=7) != S.bootstrap_ci(x, stat=np.mean, rng=8)
    est, lo, hi = a
    assert est == pytest.approx(np.median(x))
    assert lo < est < hi
    assert 9.0 < lo and hi < 11.0


def test_bootstrap_custom_stat_without_axis():
    x = np.arange(20.0)
    est, lo, hi = S.bootstrap_ci(x, stat=lambda v: float(np.mean(v)), n_boot=500, rng=0)
    assert est == pytest.approx(9.5)
    assert lo < 9.5 < hi
    with pytest.raises(TypeError):
        S.bootstrap_ci(x, rng=None)


# ----------------------------------------------------------------- effect sizes


def test_rank_biserial_paired_hand():
    # d = a - b = [1, -2, 3, 4, -5, 0]; zero dropped; ranks of |d| = 1..5
    # T+ = 1 + 3 + 4 = 8, T- = 2 + 5 = 7  ->  r = (8 - 7) / 15
    a = [1, 0, 3, 4, 0, 7]
    b = [0, 2, 0, 0, 5, 7]
    assert S.rank_biserial_paired(a, b) == pytest.approx(1 / 15)
    assert S.rank_biserial_paired(b, a) == pytest.approx(-1 / 15)
    # ties are mid-ranked: d = [1, 1, -2] -> ranks 1.5, 1.5, 3 -> r = 0
    assert S.rank_biserial_paired([1, 1, 0], [0, 0, 2]) == pytest.approx(0.0)
    w = S.paired_wilcoxon(a, b)
    assert (w.t_plus, w.t_minus, w.n, w.n_nonzero) == (8.0, 7.0, 6, 5)
    assert w.statistic == 7.0
    assert w.r == pytest.approx(1 / 15)


def test_rank_biserial_unpaired_hand():
    # a = [3, 4], b = [1, 2, 5]: pairs with a > b: (3,1) (3,2) (4,1) (4,2) -> U_a = 4
    m = S.mannwhitney([3, 4], [1, 2, 5])
    assert m.U == 4.0
    assert m.r == pytest.approx(2 * 4 / 6 - 1)
    assert S.mannwhitney([1, 2, 3], [4, 5]).r == pytest.approx(-1.0)


# ----------------------------------------------------------------- tests on known shifts


def test_paired_wilcoxon_known_shift():
    g = np.random.default_rng(42)
    base = g.lognormal(0.0, 1.0, 30)  # 30 maps with very different scales
    a = base
    b = base * 1.2 + g.normal(0, 0.01, 30)  # b is 20% worse on every map
    w = S.paired_wilcoxon(a, b)
    assert w.p < 1e-3
    assert w.r == pytest.approx(-1.0)  # a smaller on every pair
    assert w.n == 30
    w2 = S.paired_wilcoxon(b, a)
    assert w2.p == pytest.approx(w.p)
    assert w2.r == pytest.approx(1.0)


def test_paired_wilcoxon_null_and_zero_handling():
    g = np.random.default_rng(3)
    a = g.normal(0, 1, 40)
    b = a + g.normal(0, 1, 40)
    assert S.paired_wilcoxon(a, b).p > 0.01
    same = S.paired_wilcoxon([1, 2, 3], [1, 2, 3])
    assert (same.p, same.r, same.n, same.n_nonzero) == (1.0, 0.0, 3, 0)
    # zero_tol drops near-ties; NaN pairs dropped; inf vs inf is a tie
    w = S.paired_wilcoxon([1, 2, np.nan, np.inf, 5], [1 + 1e-12, 3, 4, np.inf, 6], zero_tol=1e-9)
    assert (w.n, w.n_nonzero) == (4, 2)
    # inf (failure of a only) ranks as the largest difference
    w = S.paired_wilcoxon([np.inf, 2, 3], [1, 3, 4])
    assert w.t_plus == 3.0 and w.t_minus == 3.0


def test_mannwhitney_known_shift():
    g = np.random.default_rng(5)
    a = g.normal(0, 1, 50)
    b = g.normal(2, 1, 60)
    m = S.mannwhitney(a, b)
    assert m.p < 1e-6
    assert m.r < -0.7
    assert (m.n_a, m.n_b) == (50, 60)
    assert S.mannwhitney(g.normal(0, 1, 50), g.normal(0, 1, 50)).p > 0.01


# ----------------------------------------------------------------- Holm


def test_holm_hand_example():
    # m = 4, sorted p: 0.005 0.01 0.03 0.04
    # step-down: 4*0.005=0.02, 3*0.01=0.03, 2*0.03=0.06, 1*0.04=0.04 -> max-accumulated 0.06
    p = [0.01, 0.04, 0.03, 0.005]
    reject, adj = S.holm(p)
    np.testing.assert_allclose(adj, [0.03, 0.06, 0.06, 0.02])
    assert reject.tolist() == [True, False, False, True]


def test_holm_nan_and_cap():
    reject, adj = S.holm([0.5, np.nan, 0.6])
    assert math.isnan(adj[1]) and not reject[1]
    np.testing.assert_allclose(adj[[0, 2]], [1.0, 1.0])  # capped at 1


# ----------------------------------------------------------------- per-map pipeline


def _runs(n_maps=12, n_seeds=50, shift=0.1, seed=0):
    g = np.random.default_rng(seed)
    rows = []
    for m in range(n_maps):
        level = g.uniform(1.0, 3.0)
        for s in range(n_seeds):
            rows.append({"instance_hash": f"m{m:02d}", "method": "fast", "seed": s,
                         "gap": level + g.normal(0, 0.05)})
            rows.append({"instance_hash": f"m{m:02d}", "method": "slow", "seed": s,
                         "gap": level + shift + g.normal(0, 0.05)})
    return pd.DataFrame(rows)


def test_aggregate_per_map_no_pseudo_replication():
    df = _runs()
    agg = S.aggregate_per_map(df, "gap", by="method")
    assert len(agg) == 24
    assert set(agg["n_seeds"]) == {50}
    one = df[(df.instance_hash == "m03") & (df.method == "fast")]["gap"].median()
    got = agg[(agg.instance_hash == "m03") & (agg.method == "fast")]["gap"].item()
    assert got == pytest.approx(one)
    out = S.compare_pairs(df, "gap", [("fast", "slow")])
    row = out.iloc[0]
    assert row["n"] == 12  # maps, not 12 * 50 runs
    assert row["r"] == pytest.approx(-1.0)
    assert row["p_holm"] == pytest.approx(row["p"])  # family of one
    assert row["reject"]


def test_compare_pairs_holm_family():
    df = pd.concat([_runs(shift=0.1), _runs(shift=0.0, seed=1).assign(method=lambda d: d.method + "2")])
    out = S.compare_pairs(df, "gap", [("fast", "slow"), ("fast2", "slow2"), ("fast", "missing")])
    assert len(out) == 3
    assert math.isnan(out.loc[2, "p"]) and out.loc[2, "n"] == 0
    rej, adj = S.holm(out["p"].to_numpy())
    np.testing.assert_allclose(out["p_holm"], adj)


# ----------------------------------------------------------------- formatting


def test_format_stat():
    s = S.format_stat((12.3, 10.1, 14.0), p=0.0004, r=0.62, n=30)
    assert s == "median 12.3 [IQR 10.1\u201314.0], Wilcoxon p<0.001 (Holm), r=0.62, n=30"
    assert S.format_stat((1, 0.5, 2), p=0.0123, correction=None) == "median 1.0 [IQR 0.5\u20132.0], Wilcoxon p=0.012"
    assert S.format_stat(x=[1, 2, 3, 4, 5]) == "median 3.0 [IQR 2.0\u20134.0], n=5"
    assert S.format_p(float("nan")) == "p=n/a"
