#!/usr/bin/env python
"""``report/tables/numbers.tex``: one LaTeX macro per number quoted in the report text (Plan §9.1.2).

Usage::

    .venv/bin/python analysis/numbers_tex.py --out report/tables/numbers.tex
    .venv/bin/python analysis/numbers_tex.py --strict      # fail instead of writing \\textbf{??} placeholders

Global rule 7: the report text never contains hand-typed numbers. Every number
in ``sections/*.tex`` is a macro defined here, read from the generated result
summaries (never from the raw timings):

* ``results/e2/vg_slopes.json`` (analysis/fig_vg.py), ``results/e2/gcs_slopes.json``
  (analysis/fig_gcs.py), ``results/e2/prm_fits.json`` (analysis/plots.py e2_prm);
* ``results/e3/{vg,gcs,prm}_profile.json`` (analysis/profile_*.py);
* ``results/repro/summary.json`` (analysis/repro.py table).

Two quantities are not in those summaries and are computed here from the run
files, if present (otherwise their macros are placeholders): the growth of the
number of GCS edges with the number of regions (``results/e2/gcs.jsonl``) and
the PRM* collision checks per ``n ln n`` at the smallest and largest ``n``
(``results/e2/prm.jsonl``).

Macro names are letters only (TeX control words cannot contain digits):
``\\Etwo...`` (E2 scaling), ``\\Ethree...`` (E3 profiles), ``\\Repro...`` (paper
reproduction). Values use siunitx ``\\num{}`` / ``\\SI{}{}``; percentages are
``\\num{x}\\,\\%`` (Plan §9.1.2). A slope comes as ``...Slope``, ``...SlopeSE``
and ``...SlopePM`` (``\\num{1.98}\\,±\\,\\num{0.04}``, Plan §9.1.6); the SE gets
enough decimals to show one significant digit (at least 2), and the slope the
same number of decimals. Each macro line ends with a comment naming its source
(file and key path), so every number can be traced back.

A missing file or key never breaks the LaTeX build: the macro becomes
``\\textbf{??}`` and a warning goes to stderr (``--strict`` turns that into exit 1).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Callable, Iterable

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCRIPT = "analysis/numbers_tex.py"
OUT = ROOT / "report" / "tables" / "numbers.tex"
PLACEHOLDER = r"\textbf{??}"

#: input name -> default path (relative to the repo root)
INPUTS: dict[str, str] = {
    "vg_slopes": "results/e2/vg_slopes.json",
    "gcs_slopes": "results/e2/gcs_slopes.json",
    "prm_fits": "results/e2/prm_fits.json",
    "gcs_runs": "results/e2/gcs.jsonl",
    "prm_runs": "results/e2/prm.jsonl",
    "vg_profile": "results/e3/vg_profile.json",
    "gcs_profile": "results/e3/gcs_profile.json",
    "prm_profile": "results/e3/prm_profile.json",
    "repro": "results/repro/summary.json",
}

_NAME_RE = re.compile(r"^[A-Za-z]+$")


# --------------------------------------------------------------------------- #
# Formatting
# --------------------------------------------------------------------------- #


def _finite(x: Any) -> float | None:
    if x is None or isinstance(x, bool):
        return None
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _fixed(x: float, d: int) -> str:
    s = f"{x:.{d}f}"
    if re.fullmatch(r"-0(\.0*)?", s):  # no "-0.00"
        s = s[1:]
    return s


def num(x: float, d: int = 2) -> str:
    """``\\num{x}`` with ``d`` decimals."""
    return f"\\num{{{_fixed(x, d)}}}"


def num_g(x: float, d: int = 2) -> str:
    """``\\num{x}`` rounded to ``d`` decimals, trailing zeros removed (3.00 -> 3, 2.160 -> 2.16)."""
    s = _fixed(x, d)
    if "." in s:
        s = s.rstrip("0").rstrip(".")
    return f"\\num{{{s}}}"


def num_int(x: float) -> str:
    return f"\\num{{{int(round(x))}}}"


def pct(x: float, d: int = 0) -> str:
    """Fraction -> ``\\num{100x}\\,\\%``; solver noise (|x| below half the last digit) prints as 0."""
    if abs(x) < 0.5 * 10 ** (-d - 2):
        x = 0.0
    return f"\\num{{{_fixed(100 * x, d)}}}\\,\\%"


def seconds(x: float, sig: int = 3) -> str:
    """``\\SI{x}{\\second}`` with ``sig`` significant digits (no exponent for 1e-3 <= x < 1e4)."""
    d = max(0, sig - 1 - int(math.floor(math.log10(abs(x))))) if x else 0
    return f"\\SI{{{_fixed(x, d)}}}{{\\second}}"


def se_decimals(se: float, min_d: int = 2) -> int:
    """Decimals that show the first significant digit of ``se`` (0.0188 -> 2, 0.0038 -> 3)."""
    # Exact linear fits may have tiny nonzero stderr from floating-point noise.
    # Treat numerical zero as zero so Linux/Windows format the same number.
    if se <= 1e-10 or not math.isfinite(se):
        return min_d
    return max(min_d, -int(math.floor(math.log10(se))))


def pm(slope: float, se: float) -> tuple[str, str, str]:
    """(slope, se, "slope ± se") as ``\\num`` strings with matching decimals."""
    d = se_decimals(se)
    return num(slope, d), num(se, d), f"{num(slope, d)}\\,\\ensuremath{{\\pm}}\\,{num(se, d)}"


# --------------------------------------------------------------------------- #
# Collector
# --------------------------------------------------------------------------- #


class Macros:
    """Ordered ``\\newcommand`` collection; a missing value becomes a placeholder."""

    def __init__(self) -> None:
        self.items: list[tuple[str, str, str]] = []  # (name, tex, source)
        self.missing: list[tuple[str, str]] = []
        self._names: set[str] = set()

    def _check(self, name: str) -> None:
        if not _NAME_RE.match(name):
            raise ValueError(f"macro name must be letters only: {name!r}")
        if name in self._names:
            raise ValueError(f"duplicate macro {name!r}")
        self._names.add(name)

    def add(self, name: str, tex: str | None, source: str) -> None:
        self._check(name)
        if tex is None:
            self.missing.append((name, source))
            tex = PLACEHOLDER
        self.items.append((name, tex, source))

    def value(self, name: str, x: Any, fmt: Callable[[float], str], source: str) -> None:
        v = _finite(x)
        self.add(name, fmt(v) if v is not None else None, source)

    def slope(self, prefix: str, fit: dict | None, source: str) -> None:
        """``<prefix>Slope``, ``<prefix>SlopeSE``, ``<prefix>SlopePM`` from a fit dict (slope, se)."""
        s = _finite((fit or {}).get("slope"))
        e = _finite((fit or {}).get("se"))
        if s is None or e is None:
            for suf in ("Slope", "SlopeSE", "SlopePM"):
                self.add(prefix + suf, None, source)
            return
        a, b, c = pm(s, e)
        self.add(prefix + "Slope", a, f"{source}.slope")
        self.add(prefix + "SlopeSE", b, f"{source}.se")
        self.add(prefix + "SlopePM", c, f"{source}.slope/se")

    def names(self) -> list[str]:
        return [n for n, _, _ in self.items]

    def render(self, ghash: str, inputs: Iterable[str] = ()) -> str:
        lines = [f"% AUTO-GENERATED by {SCRIPT} @ {ghash}: do not edit",
                 "% Numbers quoted in the report text (Plan §9.1.2, Global rule 7).",
                 f"% Inputs: {', '.join(inputs)}" if inputs else "% Inputs: (none)",
                 "% All Week 5 timings are DEV timings until scripts/run_week5_timing.sh is re-run on an idle machine.",
                 "% Regenerate: .venv/bin/python analysis/numbers_tex.py --out report/tables/numbers.tex"]
        if self.missing:
            lines.append(f"% MISSING ({len(self.missing)}): " + ", ".join(n for n, _ in self.missing))
        for name, tex, src in self.items:
            lines.append(f"\\newcommand{{\\{name}}}{{{tex}}} % {src}")
        return "\n".join(lines) + "\n"


def get(d: Any, *path: Any) -> Any:
    """Nested lookup that returns ``None`` on any missing level."""
    for k in path:
        if isinstance(d, dict):
            d = d.get(k)
        elif isinstance(d, list) and isinstance(k, int) and -len(d) <= k < len(d):
            d = d[k]
        else:
            return None
    return d


def _loglog_slope(x: Iterable[float], y: Iterable[float]) -> dict | None:
    """OLS slope and its SE of log10 y on log10 x (same estimator as scipy linregress)."""
    xa = np.asarray(list(x), float)
    ya = np.asarray(list(y), float)
    ok = (xa > 0) & (ya > 0) & np.isfinite(xa) & np.isfinite(ya)
    xa, ya = np.log10(xa[ok]), np.log10(ya[ok])
    if len(xa) < 3 or np.ptp(xa) == 0:
        return None
    from scipy.stats import linregress

    r = linregress(xa, ya)
    # A perfect power law has zero residuals to floating-point precision, but
    # scipy may report ~1e-8 stderr on some platforms due to 1-rvalue**2
    # cancellation. Check the actual residuals instead of trusting that value.
    fitted = r.intercept + r.slope * xa
    se = 0.0 if np.allclose(ya, fitted, rtol=0.0, atol=1e-12) else float(r.stderr)
    return {"slope": float(r.slope), "se": se, "n_points": int(len(xa)),
            "fit_range": [float(10 ** xa.min()), float(10 ** xa.max())]}


def nlogn_slope(ns: Iterable[float]) -> float | None:
    """Least-squares log-log slope of ``n ln n`` itself over the given n (≈ 1 + 1/ln n, not 1)."""
    n = np.unique(np.asarray([v for v in ns if v and v > 1], float))
    if len(n) < 2:
        return None
    return float(np.polyfit(np.log(n), np.log(n * np.log(n)), 1)[0])


# --------------------------------------------------------------------------- #
# Sections
# --------------------------------------------------------------------------- #


def add_e2_vg(M: Macros, d: dict | None, src: str) -> None:
    d = d or {}
    meths = d.get("methods") or {}
    for key, nm in (("vg_naive", "Naive"), ("vg_sweep", "Sweep")):
        m = meths.get(key) or {}
        base = f"{src}: methods.{key}"
        M.slope(f"EtwoVg{nm}", m.get("fit_per_n_median"), f"{base}.fit_per_n_median")
        M.slope(f"EtwoVg{nm}PerMap", m.get("fit_per_map_median"), f"{base}.fit_per_map_median")
        M.value(f"EtwoVg{nm}TheorySlope", m.get("theory_slope_on_fit_range"), num_g,
                f"{base}.theory_slope_on_fit_range")
        M.value(f"EtwoVg{nm}Runs", m.get("n_runs"), num_int, f"{base}.n_runs")
        M.value(f"EtwoVg{nm}RunsCensored", m.get("n_runs_censored"), num_int, f"{base}.n_runs_censored")
    naive, sweep = meths.get("vg_naive") or {}, meths.get("vg_sweep") or {}
    M.value("EtwoVgNtwoLogNSlope", sweep.get("n2logn_slope_on_fit_range"), num_g,
            f"{src}: methods.vg_sweep.n2logn_slope_on_fit_range")
    fr = get(naive, "fit_per_n_median", "fit_range") or [None, None]
    M.value("EtwoVgFitMin", fr[0], num_int, f"{src}: methods.vg_naive.fit_per_n_median.fit_range[0]")
    M.value("EtwoVgFitMax", fr[1], num_int, f"{src}: methods.vg_naive.fit_per_n_median.fit_range[1]")
    M.value("EtwoVgFitPoints", get(naive, "fit_per_n_median", "n_points"), num_int,
            f"{src}: methods.vg_naive.fit_per_n_median.n_points")
    pn = {p["n"]: p for p in naive.get("points") or [] if not p.get("censored")}
    ps = {p["n"]: p for p in sweep.get("points") or [] if not p.get("censored")}
    both = sorted(set(pn) & set(ps))
    M.value("EtwoVgMaps", get(naive, "points", 0, "n_maps"), num_int, f"{src}: methods.vg_naive.points[0].n_maps")
    psrc = f"{src}: methods.*.points (uncensored n in both methods)"
    if both:
        nmax = both[-1]
        tn, ts = pn[nmax]["median_t_s"], ps[nmax]["median_t_s"]
        M.value("EtwoVgNmax", nmax, num_int, psrc)
        M.value("EtwoVgNaiveTimeNmax", tn, seconds, psrc)
        M.value("EtwoVgSweepTimeNmax", ts, seconds, psrc)
        M.value("EtwoVgSpeedupNmax", tn / ts if ts else None, lambda v: num(v, 1), psrc)
        # crossover: smallest n from which the sweep is faster at every larger n
        cross = None
        for n in reversed(both):
            if ps[n]["median_t_s"] < pn[n]["median_t_s"]:
                cross = n
            else:
                break
        M.value("EtwoVgCrossoverN", cross, num_int, psrc)
    else:
        for nm in ("EtwoVgNmax", "EtwoVgNaiveTimeNmax", "EtwoVgSweepTimeNmax", "EtwoVgSpeedupNmax",
                   "EtwoVgCrossoverN"):
            M.add(nm, None, psrc)


GCS_SERIES = (("cdt", "Cdt"), ("boxes", "Boxes"), ("micp", "Micp"))
GCS_FITS = (("compile", "Compile"), ("solve", "Solve"), ("build", "Build"), ("restriction", "Restriction"),
            ("offline", "Offline"))
GCS_COUNTS = (("runs", "Runs"), ("optimal_inaccurate", "Inaccurate"), ("solver_error", "SolverError"),
              ("disconnected", "Disconnected"), ("time_limit", "TimeLimit"))


def gcs_edge_fits(rows: list[dict] | None, fit_min: dict) -> dict[str, dict | None]:
    """Log-log slope of #edges vs #regions per relaxation series (method ``gcs``), on n_regions >= fit_min."""
    out: dict[str, dict | None] = {}
    if rows is None:
        return out
    pts: dict[str, set] = {}
    for r in rows:
        if r.get("method") != "gcs":
            continue
        m = r.get("metrics") or {}
        kind = (r.get("params") or {}).get("kind") or m.get("kind")
        k, e = _finite(m.get("n_regions")), _finite(m.get("n_edges"))
        if kind and k and e:
            pts.setdefault(kind, set()).add((k, e))
    for kind, s in pts.items():
        lo = _finite(fit_min.get(kind)) or 0.0
        a = [(k, e) for k, e in s if k >= lo]
        out[kind] = _loglog_slope([k for k, _ in a], [e for _, e in a])
    return out


def add_e2_gcs(M: Macros, d: dict | None, src: str, runs: list[dict] | None, runs_src: str) -> None:
    d = d or {}
    series = d.get("series") or {}
    edges = gcs_edge_fits(runs, d.get("fit_min") or {})
    for key, nm in GCS_SERIES:
        s = series.get(key) or {}
        base = f"{src}: series.{key}"
        for fk, fn in GCS_FITS:
            if key == "micp" and fk in ("build", "restriction", "offline"):
                continue
            M.slope(f"EtwoGcs{nm}{fn}", get(s, "fits", fk), f"{base}.fits.{fk}")
        M.value(f"EtwoGcs{nm}SolvePoints", get(s, "fits", "solve", "n_points"), num_int,
                f"{base}.fits.solve.n_points")
        fr = get(s, "fits", "solve", "fit_range") or [None, None]
        M.value(f"EtwoGcs{nm}FitMin", fr[0], num_int, f"{base}.fits.solve.fit_range[0]")
        M.value(f"EtwoGcs{nm}FitMax", fr[1], num_int, f"{base}.fits.solve.fit_range[1]")
        for ck, cn in GCS_COUNTS:
            M.value(f"EtwoGcs{nm}{cn}", get(s, "counts", ck), num_int, f"{base}.counts.{ck}")
        if key != "micp":
            M.slope(f"EtwoGcs{nm}SolveVsEdges", s.get("solve_vs_edges"), f"{base}.solve_vs_edges")
            M.slope(f"EtwoGcs{nm}EdgesVsRegions", edges.get(key),
                    f"{runs_src}: n_edges vs n_regions, method gcs, kind {key}, n_regions >= fit_min")
            M.value(f"EtwoGcs{nm}RegionsMax", get(s, "n_regions_range", 1), num_int, f"{base}.n_regions_range[1]")


def prm_checks_per_nlogn(rows: list[dict] | None) -> dict | None:
    """Median over maps of the per-map median ``collision_checks / (n ln n)`` at the smallest and largest n."""
    if not rows:
        return None
    from analysis.plots import e2_prm_points

    p = e2_prm_points(rows, "collision_checks")
    if len(p["n"]) == 0:
        return None
    ok = ~p["censored"] & np.isfinite(p["y"])
    if not ok.any():
        return None
    n, y = p["n"][ok], p["y"][ok]
    lo, hi = float(n.min()), float(n.max())

    def at(v: float) -> float:
        return float(np.median(y[n == v] / (v * np.log(v))))

    return {"n_min": lo, "n_max": hi, "ratio_min": at(lo), "ratio_max": at(hi),
            "ns": sorted({float(v) for v in p["n"]})}


def add_e2_prm(M: Macros, d: dict | None, src: str, runs: list[dict] | None, runs_src: str) -> None:
    d = d or {}
    fits = d.get("fits") or {}
    M.slope("EtwoPrmBuild", fits.get("offline_time_s"), f"{src}: fits.offline_time_s")
    M.slope("EtwoPrmChecks", fits.get("collision_checks"), f"{src}: fits.collision_checks")
    fr = get(fits, "offline_time_s", "fit_range") or [None, None]
    M.value("EtwoPrmFitMin", fr[0], num_int, f"{src}: fits.offline_time_s.fit_range[0]")
    M.value("EtwoPrmFitMax", fr[1], num_int, f"{src}: fits.offline_time_s.fit_range[1]")
    M.value("EtwoPrmFitPoints", get(fits, "offline_time_s", "n_points"), num_int,
            f"{src}: fits.offline_time_s.n_points")
    M.value("EtwoPrmCensored", get(fits, "offline_time_s", "n_censored"), num_int,
            f"{src}: fits.offline_time_s.n_censored")
    cr = prm_checks_per_nlogn(runs)
    if cr and fr[0] and fr[1]:
        grid = [v for v in cr["ns"] if fr[0] <= v <= fr[1]]
        grid_src = f"{runs_src}: distinct n in the fit range"
    elif fr[0] and fr[1]:
        grid = [2.0 ** k for k in range(int(math.ceil(math.log2(fr[0]))), int(math.floor(math.log2(fr[1]))) + 1)]
        grid_src = "powers of 2 in the fit range"
    else:
        grid, grid_src = [], "fit range"
    M.value("EtwoPrmTheorySlope", nlogn_slope(grid), num_g, f"slope of n ln n over {grid_src}")
    csrc = f"{runs_src}: median over maps of collision_checks/(n ln n)"
    M.value("EtwoPrmNmin", (cr or {}).get("n_min"), num_int, csrc)
    M.value("EtwoPrmNmax", (cr or {}).get("n_max"), num_int, csrc)
    M.value("EtwoPrmChecksPerNlogNmin", (cr or {}).get("ratio_min"), num, csrc)
    M.value("EtwoPrmChecksPerNlogNmax", (cr or {}).get("ratio_max"), num, csrc)


def add_e3_vg(M: Macros, d: dict | None, src: str) -> None:
    d = d or {}
    summ = d.get("summary") or {}
    sizes = sorted(summ, key=lambda k: float(k))
    for tag, idx in (("Small", 0), ("", -1)):  # "" = largest size (the headline number)
        k = sizes[idx] if sizes else None
        s = summ.get(k) or {} if k is not None else {}
        base = f"{src}: summary.{k}"
        M.value(f"EthreeSweepN{tag}", k, num_int, f"{src}: summary keys")
        M.value(f"EthreeSweepStatusShare{tag}", get(s, "top_shares_median", "status BST (SortedList)"), pct,
                f"{base}.top_shares_median.status BST (SortedList)")
        M.value(f"EthreeSweepVisShare{tag}", get(s, "top_shares_median", "visibility tests"), pct,
                f"{base}.top_shares_median.visibility tests")
        M.value(f"EthreeSweepSortShare{tag}", get(s, "top_shares_median", "angular sort + events"), pct,
                f"{base}.top_shares_median.angular sort + events")
        M.value(f"EthreeSweepTime{tag}", s.get("median_total_s"), seconds, f"{base}.median_total_s")
        cp = s.get("cprofile_function_shares_median") or {}
        a, r = _finite(cp.get("SortedList.add (cum)")), _finite(cp.get("SortedList.remove (cum)"))
        M.value(f"EthreeSweepSortedListShare{tag}", a + r if a is not None and r is not None else None, pct,
                f"{base}.cprofile_function_shares_median.SortedList.add+remove (cum)")
        M.value(f"EthreeSweepComparatorShare{tag}", cp.get("comparator __lt__ + dist (self)"), pct,
                f"{base}.cprofile_function_shares_median.comparator __lt__ + dist (self)")
    M.value("EthreeSweepMaps", len(get(d, "config", "seeds") or []) or None, num_int, f"{src}: config.seeds")
    a = d.get("astar") or {}
    M.value("EthreeAstarExpandedFrac", a.get("expanded_over_V_median"), num, f"{src}: astar.expanded_over_V_median")
    M.slope("EthreeAstarExpanded", {"slope": a.get("loglog_slope"), "se": a.get("loglog_slope_se")},
            f"{src}: astar.loglog_slope")


GCS_PROFILE_SIZES = (("small", "Small"), ("medium", "Medium"), ("large", "Large"))


def add_e3_gcs(M: Macros, d: dict | None, src: str) -> None:
    by = {s.get("label"): s for s in (d or {}).get("sizes") or []}
    for lab, nm in GCS_PROFILE_SIZES:
        s = by.get(lab) or {}
        sh = s.get("stage_share") or {}
        base = f"{src}: sizes[label={lab}]"

        def tot(*keys: str) -> float | None:
            v = [_finite(sh.get(k)) for k in keys]
            return sum(v) if v and all(x is not None for x in v) else None

        M.value(f"EthreeGcs{nm}Regions", s.get("n_regions"), num_int, f"{base}.n_regions")
        M.value(f"EthreeGcs{nm}Edges", s.get("n_edges"), num_int, f"{base}.n_edges")
        M.value(f"EthreeGcs{nm}Time", s.get("wall_s"), seconds, f"{base}.wall_s")
        M.value(f"EthreeGcs{nm}SolveShare", sh.get("solve"), pct, f"{base}.stage_share.solve")
        M.value(f"EthreeGcs{nm}RestrictionCvxpyShare", sh.get("restriction_cvxpy"), pct,
                f"{base}.stage_share.restriction_cvxpy")
        M.value(f"EthreeGcs{nm}RestrictionShare", tot("restriction_cvxpy", "restriction_solve"), pct,
                f"{base}.stage_share.restriction_cvxpy+restriction_solve")
        M.value(f"EthreeGcs{nm}BuildCompileShare", tot("model_build", "compile"), pct,
                f"{base}.stage_share.model_build+compile")
        M.value(f"EthreeGcs{nm}DecompShare", tot("decomposition", "region_graph"), pct,
                f"{base}.stage_share.decomposition+region_graph")
        M.value(f"EthreeGcs{nm}Restrictions", s.get("n_restrictions"), num_int, f"{base}.n_restrictions")


PRM_PROFILE_RUNS = (("random_nonconvex", "NonConvex"), ("random_convex", "Convex"), ("maze", "Maze"))


def add_e3_prm(M: Macros, d: dict | None, src: str) -> None:
    d = d or {}
    M.value("EthreePrmSamples", d.get("n_samples"), num_int, f"{src}: n_samples")
    by = {r.get("family"): r for r in d.get("runs") or []}
    for fam, nm in PRM_PROFILE_RUNS:
        r = by.get(fam) or {}
        sh = r.get("shares") or {}
        base = f"{src}: runs[family={fam}]"
        M.value(f"EthreePrm{nm}KernelShare", sh.get("kernel segment checks"), pct,
                f"{base}.shares.kernel segment checks")
        e, a = _finite(sh.get("edge loop bookkeeping")), _finite(sh.get("adjacency build"))
        M.value(f"EthreePrm{nm}BookkeepingShare", e + a if e is not None and a is not None else None, pct,
                f"{base}.shares.edge loop bookkeeping+adjacency build")
        M.value(f"EthreePrm{nm}Checks", r.get("collision_checks_mean"), num_int, f"{base}.collision_checks_mean")
        M.value(f"EthreePrm{nm}Time", r.get("wall_s_unprofiled"), seconds, f"{base}.wall_s_unprofiled")


MAZE_COVERS = (("cdt", "Cdt"), ("hm", "Hm"), ("trapezoid", "Trapezoid"), ("boxes/3", "BoxesThird"),
               ("boxes/10", "BoxesTenth"))


def add_repro(M: Macros, d: dict | None, src: str) -> None:
    d = d or {}
    groups = {(g.get("family"), g.get("cover")): g for g in get(d, "maze", "groups") or []}
    for fam, fnm in (("maze_loops", ""), ("maze", "Perfect")):
        for cov, cnm in MAZE_COVERS:
            g = groups.get((fam, cov)) or {}
            base = f"{src}: maze.groups[{fam},{cov}]"
            M.value(f"ReproMaze{fnm}Delta{cnm}", g.get("delta_relax_median"), lambda v: pct(v, 2),
                    f"{base}.delta_relax_median")
            M.value(f"ReproMaze{fnm}DeltaMax{cnm}", g.get("delta_relax_max"), lambda v: pct(v, 2),
                    f"{base}.delta_relax_max")
            M.value(f"ReproMaze{fnm}DeltaOpt{cnm}", g.get("delta_opt_median"), lambda v: pct(v, 2),
                    f"{base}.delta_opt_median")
            M.value(f"ReproMaze{fnm}Regions{cnm}", get(g, "n_regions_median", 0), num_int,
                    f"{base}.n_regions_median[0]")
            M.value(f"ReproMaze{fnm}Tight{cnm}", g.get("n_tight"), num_int, f"{base}.n_tight")
    M.value("ReproMazeSeeds", get(groups.get(("maze_loops", "cdt")), "n"), num_int, f"{src}: maze.groups[maze_loops,cdt].n")
    paper = d.get("paper") or {}
    M.value("ReproPaperMazeDelta", paper.get("maze_delta_relax"), lambda v: pct(v, 2), f"{src}: paper.maze_delta_relax")
    M.value("ReproPaperMazeCells", paper.get("maze_n_regions"), num_int, f"{src}: paper.maze_n_regions")
    M.value("ReproPaperWallsRemoved", paper.get("maze_walls_removed"), num_int, f"{src}: paper.maze_walls_removed")
    M.value("ReproPaperFppOfflineSlope", paper.get("fpp_offline_slope"), num_g, f"{src}: paper.fpp_offline_slope")

    by = get(d, "tightness", "by") or {}
    M.value("ReproTightGraphs", get(d, "tightness", "n_graphs"), num_int, f"{src}: tightness.n_graphs")
    M.value("ReproTightCensored", get(d, "tightness", "n_censored"), num_int, f"{src}: tightness.n_censored")
    for lab, lnm in (("all", ""), ("cdt", "Cdt"), ("hm", "Hm")):
        for cc, cnm in (("on", ""), ("off", "NoCycle")):
            s = get(by, lab, cc) or {}
            base = f"{src}: tightness.by.{lab}.{cc}"
            M.value(f"ReproTight{lnm}{cnm}Median", s.get("median"), lambda v: pct(v, 2), f"{base}.median")
            M.value(f"ReproTight{lnm}{cnm}FracTight", s.get("frac_tight"), pct, f"{base}.frac_tight")
            if lab == "all":
                M.value(f"ReproTight{cnm}QOne", s.get("q1"), lambda v: pct(v, 2), f"{base}.q1")
                M.value(f"ReproTight{cnm}QThree", s.get("q3"), lambda v: pct(v, 2), f"{base}.q3")
                M.value(f"ReproTight{cnm}Max", s.get("max"), lambda v: pct(v, 2), f"{base}.max")
    M.value("ReproTightTol", d.get("tight_tol"), lambda v: f"\\num{{{v:g}}}", f"{src}: tight_tol")

    sc = d.get("scaling") or {}
    for key, nm in (("relax_time_s", "Relax"), ("relax_solve_time_s", "RelaxSolve"),
                    ("fpp_online_time_s", "FppOnline"), ("fpp_offline_time_s", "FppOffline")):
        M.slope(f"Repro{nm}", sc.get(key), f"{src}: scaling.{key}")
    fr = get(sc, "relax_time_s", "fit_range") or [None, None]
    M.value("ReproBoxesFitMin", fr[0], num_int, f"{src}: scaling.relax_time_s.fit_range[0]")
    M.value("ReproBoxesFitMax", fr[1], num_int, f"{src}: scaling.relax_time_s.fit_range[1]")


# --------------------------------------------------------------------------- #
# I/O
# --------------------------------------------------------------------------- #


def _load_json(path: Path) -> dict | None:
    if not path.is_file():
        print(f"warning: {path} not found; its macros are placeholders", file=sys.stderr)
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def _load_jsonl(path: Path) -> list[dict] | None:
    if not path.is_file():
        print(f"warning: {path} not found; its macros are placeholders", file=sys.stderr)
        return None
    rows = []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue  # torn last line of a file still being written
    return rows


def _rel(p: Path, root: Path) -> str:
    try:
        return p.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:
        return p.as_posix()


def build(paths: dict[str, Path], root: Path = ROOT) -> Macros:
    """All macros from the inputs in ``paths`` (keys of :data:`INPUTS`; missing keys are skipped)."""
    src = {k: _rel(p, root) for k, p in paths.items()}

    def js(k: str) -> dict | None:
        return _load_json(paths[k]) if k in paths else None

    def jl(k: str) -> list[dict] | None:
        return _load_jsonl(paths[k]) if k in paths else None

    M = Macros()
    add_e2_vg(M, js("vg_slopes"), src.get("vg_slopes", "vg_slopes"))
    add_e2_gcs(M, js("gcs_slopes"), src.get("gcs_slopes", "gcs_slopes"), jl("gcs_runs"), src.get("gcs_runs", "gcs_runs"))
    add_e2_prm(M, js("prm_fits"), src.get("prm_fits", "prm_fits"), jl("prm_runs"), src.get("prm_runs", "prm_runs"))
    add_e3_vg(M, js("vg_profile"), src.get("vg_profile", "vg_profile"))
    add_e3_gcs(M, js("gcs_profile"), src.get("gcs_profile", "gcs_profile"))
    add_e3_prm(M, js("prm_profile"), src.get("prm_profile", "prm_profile"))
    add_repro(M, js("repro"), src.get("repro", "repro"))
    return M


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", default=str(OUT))
    ap.add_argument("--root", default=str(ROOT), help="base directory of the default input paths")
    for k, v in INPUTS.items():
        ap.add_argument(f"--{k.replace('_', '-')}", dest=k, default=None, help=f"default {v}")
    ap.add_argument("--strict", action="store_true", help="exit 1 if any macro is missing")
    ap.add_argument("--git-hash", default=None, help="override the git hash in the header (tests)")
    args = ap.parse_args(argv)
    root = Path(args.root)
    paths = {k: Path(getattr(args, k)) if getattr(args, k) else root / v for k, v in INPUTS.items()}
    M = build(paths, root)
    if M.missing:
        for name, s in M.missing:
            print(f"warning: missing \\{name} ({s})", file=sys.stderr)
        if args.strict:
            print(f"error: {len(M.missing)} macro(s) missing (--strict)", file=sys.stderr)
            return 1
    if args.git_hash is not None:
        gh = args.git_hash
    else:
        from analysis.plots import git_hash

        gh = git_hash()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(M.render(gh, [_rel(p, root) for p in paths.values() if p.exists()]), encoding="utf-8")
    print(f"wrote {out} ({len(M.items)} macros, {len(M.missing)} missing)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
