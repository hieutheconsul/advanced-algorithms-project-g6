"""Statistics for the experiment tables and claims (W4-C1; base for W6-C3; Plan §2.4, W4-C#1).

Conventions
-----------
* **Summaries.** :func:`median_iqr` (median, Q1, Q3 with numpy's default
  linear interpolation) and :func:`bootstrap_ci` (percentile bootstrap,
  10 000 resamples, always seeded: the caller passes a
  ``numpy.random.Generator`` or an ``int`` seed, the global numpy state is
  never used).
* **No pseudo-replication** (Plan W6 pitfalls). 50 PRM* seeds on one map are
  *not* 50 independent samples. Use :func:`aggregate_per_map` first (median
  over seeds for every ``(method, map)``), then test *across maps*
  (:func:`paired_frame` + :func:`paired_wilcoxon`, or :func:`compare_pairs`).
* **Paired test** (same maps): :func:`paired_wilcoxon` wraps
  ``scipy.stats.wilcoxon`` with ``zero_method="wilcox"``: pairs with a zero
  difference (``|a - b| <= zero_tol``) are **dropped** before ranking
  (Wilcoxon's original rule; the standard choice in Demšar 2006). Ties are
  mid-ranked. ``n`` is the number of complete pairs, ``n_nonzero`` the number
  actually ranked.
* **Effect size, paired**: matched-pairs rank-biserial correlation
  (Kerby 2014)::

      r = (T+ - T-) / (T+ + T-)

  where ``T+`` (``T-``) is the sum of the ranks of ``|d|`` over the pairs with
  ``d = a - b > 0`` (``< 0``), on the same non-zero pairs as the test.
  **Sign convention:** ``r > 0`` means ``a`` tends to be *larger* than ``b``;
  ``r = 1`` means ``a > b`` on every non-zero pair. For "lower is better"
  metrics (time, gap) a negative ``r`` therefore means ``a`` is better.
* **Unpaired test**: :func:`mannwhitney` wraps ``scipy.stats.mannwhitneyu``
  (two-sided). ``U`` is the statistic of ``a``; the rank-biserial
  ``r = 2 U / (n_a n_b) - 1`` (= P(a > b) - P(a < b)), same sign convention.
* **Multiple tests**: :func:`holm` = ``statsmodels multipletests(method="holm")``
  over one family of claims (W6-C3: the family in ``docs/claims.md``).
* **Report string**: :func:`format_stat`, e.g.
  ``median 12.3 [IQR 10.1–14.0], Wilcoxon p<0.001 (Holm), r=0.62, n=30``.

Run as a module from the repo root: ``python -c "from analysis import stats"``.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any, Callable, Iterable, Sequence

import numpy as np
from scipy import stats as _sps

__all__ = [
    "WilcoxonResult",
    "MannWhitneyResult",
    "median_iqr",
    "bootstrap_ci",
    "rank_biserial_paired",
    "rank_biserial_unpaired",
    "paired_wilcoxon",
    "mannwhitney",
    "holm",
    "aggregate_per_map",
    "paired_frame",
    "compare_pairs",
    "format_p",
    "format_stat",
]


# --------------------------------------------------------------------------- #
# Helpers
# --------------------------------------------------------------------------- #


def _as_1d(x: Iterable[float], name: str = "x") -> np.ndarray:
    if not hasattr(x, "__len__"):
        x = list(x)
    return np.asarray(x, dtype=float).ravel()


def _finite_or_inf(x: np.ndarray) -> np.ndarray:
    """Drop NaN (missing) values; keep ``±inf`` (a failure/censored value still ranks)."""
    return x[~np.isnan(x)]


def _rng(rng: np.random.Generator | int | None) -> np.random.Generator:
    if isinstance(rng, np.random.Generator):
        return rng
    if rng is None:
        raise TypeError("rng must be a numpy.random.Generator or an int seed (no global RNG)")
    return np.random.default_rng(int(rng))


# --------------------------------------------------------------------------- #
# Summaries
# --------------------------------------------------------------------------- #


def median_iqr(x: Iterable[float]) -> tuple[float, float, float]:
    """``(median, Q1, Q3)`` of ``x`` ignoring NaN; all NaN if ``x`` is empty."""
    a = _finite_or_inf(_as_1d(x))
    if a.size == 0:
        return (math.nan, math.nan, math.nan)
    q1, med, q3 = np.percentile(a, [25.0, 50.0, 75.0])
    return (float(med), float(q1), float(q3))


def bootstrap_ci(
    x: Iterable[float],
    stat: Callable[..., Any] = np.median,
    n_boot: int = 10_000,
    alpha: float = 0.05,
    rng: np.random.Generator | int | None = 0,
) -> tuple[float, float, float]:
    """Percentile-bootstrap ``(estimate, lo, hi)`` for ``stat(x)``.

    ``n_boot`` resamples of size ``len(x)`` with replacement; ``lo``/``hi`` are
    the ``alpha/2`` and ``1 - alpha/2`` quantiles of the resampled statistic.
    ``stat`` is called once on an ``(n_boot, n)`` array with ``axis=1`` when it
    accepts ``axis`` (numpy reductions), otherwise once per resample. ``rng``
    is a Generator or an ``int`` seed (default seed 0): same seed, same CI.
    NaNs in ``x`` are dropped first.
    """
    if not 0 < alpha < 1:
        raise ValueError(f"alpha must be in (0, 1), got {alpha}")
    if n_boot < 1:
        raise ValueError(f"n_boot must be >= 1, got {n_boot}")
    a = _finite_or_inf(_as_1d(x))
    if a.size == 0:
        return (math.nan, math.nan, math.nan)
    g = _rng(rng)
    est = float(stat(a))
    idx = g.integers(0, a.size, size=(n_boot, a.size))
    samples = a[idx]
    try:
        boot = np.asarray(stat(samples, axis=1), dtype=float)
        if boot.shape != (n_boot,):
            raise TypeError
    except TypeError:
        boot = np.array([float(stat(row)) for row in samples])
    lo, hi = np.quantile(boot, [alpha / 2.0, 1.0 - alpha / 2.0])
    return (est, float(lo), float(hi))


# --------------------------------------------------------------------------- #
# Effect sizes
# --------------------------------------------------------------------------- #


def rank_biserial_paired(a: Iterable[float], b: Iterable[float], zero_tol: float = 0.0) -> float:
    """Matched-pairs rank-biserial ``r = (T+ - T-) / (T+ + T-)`` of ``d = a - b``.

    Zero differences (``|d| <= zero_tol``) are dropped, as in the test; NaN
    pairs are dropped. Returns ``0.0`` if no non-zero pair is left.
    """
    d = _paired_diffs(a, b)
    d = d[np.abs(d) > zero_tol]
    if d.size == 0:
        return 0.0
    ranks = _sps.rankdata(np.abs(d))
    t_plus = float(ranks[d > 0].sum())
    t_minus = float(ranks[d < 0].sum())
    return (t_plus - t_minus) / (t_plus + t_minus)


def rank_biserial_unpaired(u_a: float, n_a: int, n_b: int) -> float:
    """``r = 2 U_a / (n_a n_b) - 1``; ``r > 0`` iff ``a`` tends to be larger."""
    return 2.0 * float(u_a) / (n_a * n_b) - 1.0


# --------------------------------------------------------------------------- #
# Tests
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class WilcoxonResult:
    """Paired Wilcoxon signed-rank test of ``a`` vs ``b`` (``d = a - b``).

    ``statistic`` is scipy's two-sided statistic ``min(T+, T-)``; ``t_plus`` /
    ``t_minus`` are the rank sums; ``r`` the matched-pairs rank-biserial
    (``r > 0``: ``a`` larger). ``n`` complete pairs, ``n_nonzero`` ranked.
    """

    statistic: float
    p: float
    n: int
    n_nonzero: int
    r: float
    t_plus: float
    t_minus: float
    median_diff: float

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class MannWhitneyResult:
    """Two-sided Mann–Whitney U test; ``U`` is the statistic of ``a``; ``r`` rank-biserial."""

    U: float
    p: float
    n_a: int
    n_b: int
    r: float

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _paired_diffs(a: Iterable[float], b: Iterable[float]) -> np.ndarray:
    x, y = _as_1d(a, "a"), _as_1d(b, "b")
    if x.shape != y.shape:
        raise ValueError(f"paired samples need equal length, got {x.size} and {y.size}")
    ok = ~(np.isnan(x) | np.isnan(y))
    x, y = x[ok], y[ok]
    with np.errstate(invalid="ignore"):
        d = x - y
    # inf - inf (both methods failed) is a tie, not a missing value.
    both_inf = np.isinf(x) & np.isinf(y) & (np.sign(x) == np.sign(y))
    d[both_inf] = 0.0
    return d


def paired_wilcoxon(
    a: Iterable[float],
    b: Iterable[float],
    zero_tol: float = 0.0,
    alternative: str = "two-sided",
) -> WilcoxonResult:
    """Wilcoxon signed-rank test on the pairs ``(a_i, b_i)`` (same maps).

    NaN pairs are dropped. Zero differences (``|d| <= zero_tol``) are dropped
    (``zero_method="wilcox"``). ``+inf`` (a failed run of one method only) is
    a valid, maximal difference; its rank is the largest. With no non-zero
    pair the result is ``p = 1``, ``r = 0`` (no evidence of a difference).
    """
    d = _paired_diffs(a, b)
    n = int(d.size)
    nz = d[np.abs(d) > zero_tol]
    m = int(nz.size)
    med = float(np.median(d)) if n else math.nan
    if m == 0:
        return WilcoxonResult(0.0, 1.0, n, 0, 0.0, 0.0, 0.0, med)
    ranks = _sps.rankdata(np.abs(nz))
    t_plus = float(ranks[nz > 0].sum())
    t_minus = float(ranks[nz < 0].sum())
    r = (t_plus - t_minus) / (t_plus + t_minus)
    # scipy cannot rank inf: replace by a finite value larger than every finite |d|
    finite = nz[np.isfinite(nz)]
    big = (np.abs(finite).max() if finite.size else 1.0) * 2.0 + 1.0
    nz_f = np.where(np.isinf(nz), np.sign(nz) * big, nz)
    res = _sps.wilcoxon(nz_f, zero_method="wilcox", alternative=alternative)
    return WilcoxonResult(float(res.statistic), float(res.pvalue), n, m, r, t_plus, t_minus, med)


def mannwhitney(a: Iterable[float], b: Iterable[float], alternative: str = "two-sided") -> MannWhitneyResult:
    """Mann–Whitney U test for independent samples (NaN dropped; ties mid-ranked)."""
    x = _finite_or_inf(_as_1d(a, "a"))
    y = _finite_or_inf(_as_1d(b, "b"))
    if x.size == 0 or y.size == 0:
        raise ValueError("mannwhitney needs at least one value in each sample")
    res = _sps.mannwhitneyu(x, y, alternative=alternative)
    u = float(res.statistic)
    return MannWhitneyResult(u, float(res.pvalue), int(x.size), int(y.size), rank_biserial_unpaired(u, x.size, y.size))


def holm(pvals: Sequence[float], alpha: float = 0.05) -> tuple[np.ndarray, np.ndarray]:
    """Holm–Bonferroni over one family: ``(reject, p_adjusted)``.

    Uses ``statsmodels.stats.multitest.multipletests(method="holm")``. NaN
    p-values (tests that could not run) are left out of the family and come
    back as ``reject=False``, ``p_adjusted=NaN``.
    """
    from statsmodels.stats.multitest import multipletests

    p = np.asarray(pvals, dtype=float).ravel()
    reject = np.zeros(p.size, dtype=bool)
    adj = np.full(p.size, np.nan)
    ok = ~np.isnan(p)
    if ok.any():
        rj, pa, _, _ = multipletests(p[ok], alpha=alpha, method="holm")
        reject[ok] = rj
        adj[ok] = pa
    return reject, adj


# --------------------------------------------------------------------------- #
# Per-map aggregation (no pseudo-replication)
# --------------------------------------------------------------------------- #


def aggregate_per_map(
    df: Any,
    value: str,
    by: str | Sequence[str] = "method",
    map_col: str = "instance_hash",
    agg: str = "median",
) -> Any:
    """One row per ``(by..., map)``: ``agg`` (default median) of ``value`` over seeds.

    ``df`` is a pandas DataFrame of runs (one row per seed). NaN values are
    skipped; ``inf`` (failed run) is kept, so a map where most seeds fail gets
    ``inf``. The output has the ``by`` columns, ``map_col``, ``value`` and
    ``n_seeds`` (non-NaN values aggregated).
    """
    import pandas as pd

    keys = [by] if isinstance(by, str) else list(by)
    cols = keys + [map_col]
    g = df.groupby(cols, sort=True, dropna=False)[value]
    out = g.agg(agg).rename(value).to_frame()
    out["n_seeds"] = g.count()
    out = out.reset_index()
    return pd.DataFrame(out)


def paired_frame(
    agg_df: Any,
    value: str,
    a: Any,
    b: Any,
    method_col: str = "method",
    map_col: str = "instance_hash",
) -> Any:
    """Maps present for both methods: DataFrame ``[map_col, 'a', 'b']`` (sorted by map)."""
    piv = agg_df.pivot_table(index=map_col, columns=method_col, values=value, aggfunc="first")
    if a not in piv.columns or b not in piv.columns:
        raise KeyError(f"methods {a!r} / {b!r} not both in column {method_col!r}")
    out = piv[[a, b]].dropna().reset_index()
    out.columns = [map_col, "a", "b"]
    return out.sort_values(map_col).reset_index(drop=True)


def compare_pairs(
    df: Any,
    value: str,
    pairs: Sequence[tuple[Any, Any]],
    method_col: str = "method",
    map_col: str = "instance_hash",
    alpha: float = 0.05,
    zero_tol: float = 0.0,
) -> Any:
    """Full pipeline over one claim family (W6-C3 base).

    Median over seeds per map (:func:`aggregate_per_map`) → paired Wilcoxon
    across maps for every ``(a, b)`` in ``pairs`` → Holm over the family.
    Returns one row per pair: ``a, b, n, n_nonzero, median_a, median_b,
    statistic, p, p_holm, reject, r``.
    """
    import pandas as pd

    agg = aggregate_per_map(df, value, by=method_col, map_col=map_col)
    rows = []
    for a, b in pairs:
        try:
            pf = paired_frame(agg, value, a, b, method_col, map_col)
        except KeyError:  # a method has no rows: the test cannot run (p = NaN, left out of Holm)
            pf = []
        if len(pf) == 0:
            rows.append(dict(a=a, b=b, n=0, n_nonzero=0, median_a=math.nan, median_b=math.nan,
                             statistic=math.nan, p=math.nan, r=math.nan))
            continue
        w = paired_wilcoxon(pf["a"], pf["b"], zero_tol=zero_tol)
        rows.append(dict(a=a, b=b, n=w.n, n_nonzero=w.n_nonzero, median_a=float(np.median(pf["a"])),
                         median_b=float(np.median(pf["b"])), statistic=w.statistic, p=w.p, r=w.r))
    out = pd.DataFrame(rows)
    rej, adj = holm(out["p"].to_numpy(), alpha=alpha) if len(out) else (np.array([]), np.array([]))
    out["p_holm"] = adj
    out["reject"] = rej
    return out[["a", "b", "n", "n_nonzero", "median_a", "median_b", "statistic", "p", "p_holm", "reject", "r"]]


# --------------------------------------------------------------------------- #
# Formatting
# --------------------------------------------------------------------------- #


def format_p(p: float, floor: float = 1e-3) -> str:
    """``p<0.001`` below ``floor``, otherwise ``p=0.012`` (3 decimals); ``p=n/a`` for NaN."""
    if p is None or (isinstance(p, float) and math.isnan(p)):
        return "p=n/a"
    if p < floor:
        return f"p<{floor:g}"
    return f"p={p:.3f}"


def format_stat(
    summary: Sequence[float] | None = None,
    p: float | None = None,
    r: float | None = None,
    n: int | None = None,
    *,
    x: Iterable[float] | None = None,
    test: str = "Wilcoxon",
    correction: str | None = "Holm",
    digits: int = 1,
    r_digits: int = 2,
) -> str:
    """Report string ``median 12.3 [IQR 10.1–14.0], Wilcoxon p<0.001 (Holm), r=0.62, n=30``.

    Give ``summary = (median, q1, q3)`` or the raw values ``x`` (then
    :func:`median_iqr` is used, and ``n`` defaults to ``len(x)``). The test
    part appears only when ``p`` is given; ``correction=None`` drops
    ``(Holm)`` (use it for uncorrected p-values). ``r``/``n`` are optional.
    """
    if summary is None:
        if x is None:
            raise ValueError("give summary=(median, q1, q3) or x")
        xa = _as_1d(x)
        summary = median_iqr(xa)
        if n is None:
            n = int((~np.isnan(xa)).sum())
    med, q1, q3 = (float(v) for v in summary)
    parts = [f"median {med:.{digits}f} [IQR {q1:.{digits}f}\u2013{q3:.{digits}f}]"]
    if p is not None:
        t = f"{test} {format_p(p)}" if test else format_p(p)
        if correction:
            t += f" ({correction})"
        parts.append(t)
    if r is not None:
        parts.append(f"r={r:.{r_digits}f}")
    if n is not None:
        parts.append(f"n={int(n)}")
    return ", ".join(parts)
