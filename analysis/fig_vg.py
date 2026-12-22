#!/usr/bin/env python
"""E2 log-log figure and slopes for the visibility-graph builds (W5-A3, Plan W5-A#3, W5-Pit).

Usage::

    .venv/bin/python analysis/fig_vg.py                                  # results/e2/vg.jsonl
    .venv/bin/python analysis/fig_vg.py results/e2/vg.jsonl --fit-min 128 --out report/figures/e2_vg_loglog.pdf

Writes ``report/figures/e2_vg_loglog.pdf`` and ``results/e2/vg_slopes.json``.

Aggregation (brief W5-A2/A3): the timed quantity is ``metrics.offline_time_s``
(the graph build only; A* is excluded). For every (method, map) the median
over the timing repeats is taken; then for every (method, n) the median over
the maps. Censoring (Global rule 6, W5-Pit): a repeat with status
``timeout``/``error`` is censored; a map is censored when fewer than half of
its repeats finished (its value is then the time limit, a lower bound), and an
``n`` is censored when any of its maps is. Censored points are drawn hollow
and excluded from the fit; nothing is dropped.

Fit: ``scipy.stats.linregress`` of log10 t on log10 n over the uncensored
per-n medians with ``n >= fit_min`` (default 2^7, the asymptotic regime),
through :func:`analysis.plots.loglog_with_fit` (shared E2 style). Theory
overlays: c·n^3 on the naive curve and c·n^2 log n on the sweep curve (c from
the fitted points). ``vg_slopes.json`` also records the slope of n^2 log n
itself over the same n (≈ 2.1-2.2, not 2.0; W5-Pit), a per-map fit (every
uncensored map median as one point) as a sensitivity check, and the local
slopes between consecutive sizes.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable

import numpy as np
from scipy.stats import linregress

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

METHODS: tuple[str, ...] = ("vg_naive", "vg_sweep")
LABELS = {"vg_naive": "naive", "vg_sweep": "rotational sweep"}
THEORY = {"vg_naive": ("n^3", 3.0), "vg_sweep": ("n^2 log n", None)}  # None -> n^2 log n
METRIC = "offline_time_s"


def n2logn(x: Any) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    return x**2 * np.log(x)


# --------------------------------------------------------------------------- #
# Aggregation
# --------------------------------------------------------------------------- #


def load_rows(path: str | Path) -> list[dict]:
    """JSONL rows; re-runs of a ``run_id`` keep the last row; torn lines are skipped."""
    rows: dict[Any, dict] = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            rows[r.get("run_id", len(rows))] = r
    return list(rows.values())


def _map_key(r: dict) -> tuple:
    return (r.get("family"), int(r.get("size")), r.get("instance_seed"))


def per_map(rows: Iterable[dict], metric: str = METRIC) -> dict[str, list[dict]]:
    """``{method: [{n, seed, t, censored, n_ok, n_rep}, ...]}`` with ``t`` = median over ok repeats.

    A map is censored when fewer than half of its repeats are ``ok`` (with a
    value); its ``t`` is then the largest ``timeout_s`` of its rows (a lower
    bound on the build time), or ``nan`` if no row has one.
    """
    cells: dict[tuple[str, tuple], list[dict]] = defaultdict(list)
    for r in rows:
        if r.get("method") in METHODS and r.get("size") is not None:
            cells[(r["method"], _map_key(r))].append(r)
    out: dict[str, list[dict]] = defaultdict(list)
    for (meth, key), rs in sorted(cells.items(), key=lambda kv: (kv[0][0], kv[0][1][1], str(kv[0][1][2]))):
        ok = [float(r["metrics"][metric]) for r in rs
              if r.get("status") == "ok" and (r.get("metrics") or {}).get(metric) is not None]
        cens = len(ok) * 2 < len(rs)
        if cens:
            lims = [float(r["timeout_s"]) for r in rs if r.get("timeout_s") is not None]
            t = max(lims) if lims else math.nan
        else:
            t = statistics.median(ok)
        out[meth].append({"n": key[1], "seed": key[2], "t": t, "censored": cens, "n_ok": len(ok),
                          "n_rep": len(rs)})
    return dict(out)


def per_n(maps: list[dict]) -> dict[str, np.ndarray]:
    """Per-n median over maps; an n is censored if any of its maps is."""
    g: dict[int, list[dict]] = defaultdict(list)
    for m in maps:
        g[m["n"]].append(m)
    ns = sorted(g)
    return {
        "n": np.array(ns, dtype=float),
        "t": np.array([float(np.median([m["t"] for m in g[n]])) for n in ns]),
        "censored": np.array([any(m["censored"] for m in g[n]) for n in ns], dtype=bool),
        "n_maps": np.array([len(g[n]) for n in ns], dtype=int),
    }


def fit_loglog(n: np.ndarray, t: np.ndarray, censored: np.ndarray | None = None,
               fit_min: float | None = None) -> dict[str, Any]:
    """linregress of log10 t on log10 n over uncensored, finite points with n >= fit_min."""
    n = np.asarray(n, dtype=float)
    t = np.asarray(t, dtype=float)
    mask = np.isfinite(n) & np.isfinite(t) & (n > 0) & (t > 0)
    if censored is not None:
        mask &= ~np.asarray(censored, dtype=bool)
    if fit_min is not None:
        mask &= n >= fit_min
    if mask.sum() < 2:
        return {"slope": math.nan, "se": math.nan, "intercept": math.nan, "r2": math.nan,
                "n_points": int(mask.sum()), "fit_range": None}
    reg = linregress(np.log10(n[mask]), np.log10(t[mask]))
    k = int(mask.sum())
    return {"slope": float(reg.slope), "se": float(reg.stderr) if k >= 3 else math.nan,
            "intercept": float(reg.intercept), "r2": float(reg.rvalue**2) if k >= 3 else math.nan,
            "n_points": k, "fit_range": [float(n[mask].min()), float(n[mask].max())]}


def local_slopes(n: np.ndarray, t: np.ndarray, censored: np.ndarray) -> list[dict]:
    out = []
    for i in range(1, len(n)):
        if censored[i] or censored[i - 1] or not (t[i] > 0 and t[i - 1] > 0):
            s = None
        else:
            s = float(math.log(t[i] / t[i - 1]) / math.log(n[i] / n[i - 1]))
        out.append({"n_from": float(n[i - 1]), "n_to": float(n[i]), "slope": s})
    return out


def theory_slope(fn, n: np.ndarray) -> float:
    """Slope of log f(n) vs log n fitted over the given n (what a perfect f-shaped curve would give)."""
    n = np.asarray(n, dtype=float)
    return float(linregress(np.log10(n), np.log10(fn(n))).slope)


def analyse(rows: list[dict], fit_min: float = 2**7) -> dict[str, Any]:
    maps = per_map(rows)
    res: dict[str, Any] = {}
    for meth in METHODS:
        if meth not in maps:
            continue
        p = per_n(maps[meth])
        fit = fit_loglog(p["n"], p["t"], p["censored"], fit_min)
        mp = maps[meth]
        fit_maps = fit_loglog(np.array([m["n"] for m in mp]), np.array([m["t"] for m in mp]),
                              np.array([m["censored"] for m in mp]), fit_min)
        fit_ns = p["n"][(p["n"] >= fit_min) & ~p["censored"]]
        tname, texp = THEORY[meth]
        fn = n2logn if texp is None else (lambda x, e=texp: np.asarray(x, dtype=float) ** e)
        res[meth] = {
            "label": LABELS[meth],
            "fit_per_n_median": fit,
            "fit_per_map_median": fit_maps,
            "theory": tname,
            "theory_slope_on_fit_range": theory_slope(fn, fit_ns) if len(fit_ns) >= 2 else None,
            "n2logn_slope_on_fit_range": theory_slope(n2logn, fit_ns) if len(fit_ns) >= 2 else None,
            "points": [{"n": float(a), "median_t_s": float(b), "censored": bool(c), "n_maps": int(d)}
                       for a, b, c, d in zip(p["n"], p["t"], p["censored"], p["n_maps"])],
            "local_slopes": local_slopes(p["n"], p["t"], p["censored"]),
            "n_runs": sum(m["n_rep"] for m in mp),
            "n_runs_censored": sum(m["n_rep"] - m["n_ok"] for m in mp),
            "n_maps_censored": sum(1 for m in mp if m["censored"]),
        }
    return res


# --------------------------------------------------------------------------- #
# Figure
# --------------------------------------------------------------------------- #


def make_figure(rows: list[dict], out: str | Path, fit_min: float = 2**7,
                script: str = "analysis/fig_vg.py") -> dict[str, Any]:
    """Log-log figure through ``analysis.plots``; returns ``{method: FitResult}``."""
    from analysis.plots import COLORS, _TEXT2, loglog_with_fit, new_figure, save_fig

    maps = per_map(rows)
    fig, ax = new_figure(width="single", aspect=0.85)
    fits = {}
    n_runs = n_cens = 0
    for i, meth in enumerate(METHODS):
        if meth not in maps:
            continue
        p = per_n(maps[meth])
        tname, texp = THEORY[meth]
        f = n2logn if texp is None else texp
        tlabel = r"$c\,n^3$" if texp is not None else r"$c\,n^2 \log n$"
        fits[meth] = loglog_with_fit(ax, p["n"], p["t"], censored=p["censored"], fit_min=fit_min,
                                     theory=[(tlabel, f)], label=LABELS[meth], color=COLORS[i],
                                     marker="o" if i == 0 else "s")
        n_runs += sum(m["n_rep"] for m in maps[meth])
        n_cens += sum(m["n_rep"] - m["n_ok"] for m in maps[meth])
    ax.set_xscale("log", base=2)
    ax.set_xlabel("total obstacle vertices $n$")
    ax.set_ylabel("VG build time [s] (median)")
    ax.legend(loc="lower right", fontsize=6.0)
    nmaps = len({(m["n"], m["seed"]) for ms in maps.values() for m in ms})
    ax.set_title(f"E2 visibility graph, random non-convex ({nmaps} maps, {n_runs} runs, {n_cens} censored)\n"
                 f"median of repeats, then of maps; fit on $n \\geq 2^{{{int(round(math.log2(fit_min)))}}}$; "
                 "hollow = censored", fontsize=6.3, color=_TEXT2)
    save_fig(fig, out, script=script, title="E2 visibility-graph log-log scaling")
    return fits


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("jsonl", nargs="?", default=str(ROOT / "results" / "e2" / "vg.jsonl"))
    ap.add_argument("--fit-min", type=float, default=2**7)
    ap.add_argument("--out", default=str(ROOT / "report" / "figures" / "e2_vg_loglog.pdf"))
    ap.add_argument("--slopes-out", default=None, help="default: vg_slopes.json next to the JSONL")
    args = ap.parse_args(argv)

    from analysis.plots import git_hash, stamp

    rows = load_rows(args.jsonl)
    res = analyse(rows, args.fit_min)
    fits = make_figure(rows, args.out, args.fit_min)
    for meth, fr in fits.items():  # the plotted fit and the stored fit must be the same regression
        mine = res[meth]["fit_per_n_median"]
        if not math.isclose(fr.slope, mine["slope"], rel_tol=1e-9, abs_tol=1e-12):
            raise RuntimeError(f"{meth}: plots.loglog_with_fit slope {fr.slope} != {mine['slope']}")
    gits = sorted({str((r.get("git") or {}).get("commit")) for r in rows})
    payload = {
        "_note": stamp("analysis/fig_vg.py"),
        "git": git_hash(),
        "source": str(Path(args.jsonl).resolve().relative_to(ROOT)) if Path(args.jsonl).resolve().is_relative_to(ROOT)
        else str(args.jsonl),
        "source_git_commits": gits,
        "timing": "DEV (shared CPU) unless re-run on the official machine",
        "metric": METRIC,
        "aggregation": "median over repeats per map, then median over maps per n; censored maps "
                       "(< half the repeats ok) take the time limit and censor their n; censored n excluded",
        "fit_min": args.fit_min,
        "methods": res,
    }
    sp = Path(args.slopes_out) if args.slopes_out else Path(args.jsonl).with_name("vg_slopes.json")
    sp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    for meth, r in res.items():
        f, fm = r["fit_per_n_median"], r["fit_per_map_median"]
        print(f"{meth:9s} slope {f['slope']:.3f} ± {f['se']:.3f} (per-n medians, {f['n_points']} pts, "
              f"range {f['fit_range']}, r2 {f['r2']:.4f}); per-map fit {fm['slope']:.3f} ± {fm['se']:.3f} "
              f"({fm['n_points']} pts); theory {r['theory']} slope on range {r['theory_slope_on_fit_range']:.3f}; "
              f"censored runs {r['n_runs_censored']}/{r['n_runs']}")
    print(f"wrote {args.out} and {sp}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
