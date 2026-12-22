#!/usr/bin/env python
"""E2 GCS log-log figure and slopes (W5-B2, Plan W5-B#2).

Usage::

    .venv/bin/python analysis/fig_gcs.py                       # results/e2/gcs.jsonl -> figure + slopes
    .venv/bin/python analysis/fig_gcs.py results/e2/gcs.jsonl --out report/figures/e2_gcs_loglog.pdf \
        --slopes-out results/e2/gcs_slopes.json

Input: rows of ``experiments/configs/e2_gcs.yaml`` (methods ``gcs`` and
``gcs_micp``). x = ``metrics.n_regions`` of each row. Curves (one panel per
series group, each with its own fit via :func:`analysis.plots.loglog_with_fit`):

* ``cdt`` / ``boxes`` relaxation: ``compile_time_s`` (cvxpy canonicalisation,
  ``problem.compilation_time``) and ``solve_time_s`` (Clarabel alone);
* ``micp``: the same two times of the exact MICP (SCIP/MOSEK, 1 thread).

Aggregation: one point per (map, decomposition setting) = median over the
rounding seeds (compile/solve of the relaxation do not depend on the rounding
seed; the median only removes timing noise). Censoring (Plan W5-Pit): a point
is censored (hollow, not fitted) when a run hit the runner timeout or crashed
(value = wall time, a lower bound) or the MICP stopped at its time limit
(``metrics.status == "time_limit"``, value = solver time). Runs that never
reached the solver (``status == "disconnected"``: s/t not connected in the
region graph) or whose solver raised (``status == "solver_error"``) have no
compile/solve time and are left out (counted in the slopes JSON). The MICP
slope is fitted on the box covers only (needs >= 3 uncensored points); MICP
runs on the unrefined CDT (one size, ~80 regions) are drawn but not fitted. Clarabel ``optimal_inaccurate`` rows are kept and counted.

Slopes are fitted on the larger sizes only (``--fit-min-cdt``,
``--fit-min-boxes``; MICP on every uncensored point). Besides the plotted
curves the slopes JSON also has ``build`` (= ``model_build_time_s`` +
``compile_time_s``), ``restriction`` and ``offline`` (decomposition + region
graph) fits for reference.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.plots import COLORS, FitResult, loglog_with_fit, new_figure, save_fig, stamp  # noqa: E402

DEFAULT_IN = ROOT / "results" / "e2" / "gcs.jsonl"
DEFAULT_FIG = ROOT / "report" / "figures" / "e2_gcs_loglog.pdf"
DEFAULT_SLOPES = ROOT / "results" / "e2" / "gcs_slopes.json"

#: metric name in the slopes JSON -> function(metrics) -> value
METRICS: dict[str, Any] = {
    "compile": lambda m: m.get("compile_time_s"),
    "solve": lambda m: m.get("solve_time_s"),
    "build": lambda m: (None if m.get("compile_time_s") is None
                        else float(m.get("model_build_time_s") or 0.0) + float(m["compile_time_s"])),
    "restriction": lambda m: m.get("restriction_time_s"),
    "offline": lambda m: (None if m.get("decomp_time_s") is None
                          else float(m["decomp_time_s"]) + float(m.get("graph_build_time_s") or 0.0)),
}
PLOTTED = ("compile", "solve")
METRICS_ORDER = list(METRICS)
#: Statuses without a usable compile/solve time: never reached the solver (``disconnected``) or the
#: solver raised (``solver_error``: Clarabel fails on some ~5k-region CDTs; cvxpy then reports no
#: compile/solve time). Both are left out of the timing points and counted.
NO_SOLVE_STATUSES = frozenset({"disconnected", "solver_error"})
#: Minimum number of uncensored points in the fit range for a slope (an SE needs >= 3).
MIN_FIT_POINTS = 3


def load_rows(path: str | Path) -> list[dict]:
    """JSONL rows; a torn last line is skipped; a re-run ``run_id`` keeps its last row."""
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


def series_of(row: dict) -> str | None:
    """``"cdt"``/``"boxes"``/... for relaxation rows, ``"micp"`` for MICP rows, else ``None``."""
    if row.get("method") == "gcs_micp":
        kind = str((row.get("params") or {}).get("kind", "cdt"))
        return "micp" if kind == "boxes" else f"micp_{kind}"
    if row.get("method") == "gcs":
        return str((row.get("params") or {}).get("kind", "cdt"))
    return None


def _setting_key(row: dict) -> str:
    p = dict(row.get("params") or {})
    return json.dumps({"kind": p.get("kind", "cdt"), "decomp_kw": p.get("decomp_kw") or {}}, sort_keys=True)


def aggregate(rows: list[dict]) -> dict[str, dict[str, Any]]:
    """Per series: points (one per map x setting) for every metric, plus counts.

    Returns ``{series: {"points": {metric: (x, y, censored)}, "counts": {...}, "settings": [...]}}``.
    """
    cells: dict[tuple[str, str, str], list[dict]] = defaultdict(list)
    for r in rows:
        s = series_of(r)
        if s is None:
            continue
        inst = str(r.get("instance_hash") or f"{r.get('family')}-{r.get('size')}-{r.get('instance_seed')}")
        cells[(s, _setting_key(r), inst)].append(r)

    out: dict[str, dict[str, Any]] = {}
    for (s, setting, _inst), rs in sorted(cells.items()):
        d = out.setdefault(s, {"points": {k: ([], [], []) for k in METRICS}, "n_edges": [],
                               "counts": defaultdict(int), "settings": set()})
        d["settings"].add(setting)
        c = d["counts"]
        c["runs"] += len(rs)
        ok = [r for r in rs if r.get("status") == "ok"]
        bad = [r for r in rs if r.get("status") != "ok"]
        c["runner_censored"] += len(bad)
        st = [str((r.get("metrics") or {}).get("status")) for r in ok]
        c["optimal_inaccurate"] += sum(x == "optimal_inaccurate" for x in st)
        c["time_limit"] += sum(x == "time_limit" for x in st)
        c["disconnected"] += sum(x == "disconnected" for x in st)
        c["solver_error"] += sum(x == "solver_error" for x in st)
        solved = [r for r in ok if str((r.get("metrics") or {}).get("status")) not in NO_SOLVE_STATUSES]
        nreg = [(r.get("metrics") or {}).get("n_regions") for r in solved]
        nreg = [v for v in nreg if v is not None]
        if not solved and not bad:
            c["points_without_solve"] += 1
            continue
        if not nreg:  # only crashed/timed-out runs: x unknown -> cannot plot
            c["points_unplottable"] += 1
            continue
        x = float(np.median(nreg))
        ned = [(r.get("metrics") or {}).get("n_edges") for r in solved]
        ned = [v for v in ned if v is not None]
        d["n_edges"].append(float(np.median(ned)) if ned else math.nan)
        time_limited = any(str((r.get("metrics") or {}).get("status")) == "time_limit" for r in solved)
        for name, fn in METRICS.items():
            vals = [fn(r.get("metrics") or {}) for r in solved]
            vals = [float(v) for v in vals if v is not None]
            cens = bool(bad) or (time_limited and name in ("solve",))
            if bad:  # lower bound: the wall time of the censored runs
                vals = vals + [float(r.get("wall_time_s") or math.nan) for r in bad]
            y = float(np.nanmedian(vals)) if vals and np.isfinite(vals).any() else math.nan
            xs, ys, cs = d["points"][name]
            xs.append(x)
            ys.append(y)
            cs.append(cens)
        c["points"] += 1
    for d in out.values():
        d["counts"] = dict(d["counts"])
        d["settings"] = sorted(d["settings"])
        d["n_edges"] = np.array(d["n_edges"], dtype=float)
        d["points"] = {k: (np.array(v[0]), np.array(v[1]), np.array(v[2], dtype=bool)) for k, v in d["points"].items()}
    return out


def fit_series(ax, pts: tuple[np.ndarray, np.ndarray, np.ndarray], *, fit_min: float | None, label: str | None,
               color: str | None, marker: str = "o", draw: bool = True, extend_fit: bool = True) -> FitResult | None:
    """:func:`loglog_with_fit` that returns ``None`` (and still draws the points) when a fit is impossible."""
    x, y, c = pts
    if len(x) == 0:
        return None
    ok = np.isfinite(x) & np.isfinite(y) & (x > 0) & (y > 0) & ~c
    if fit_min is not None:
        ok &= x >= fit_min
    if not draw:
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots()
    try:
        if ok.sum() < MIN_FIT_POINTS:
            raise ValueError("too few points for a slope with SE")
        return loglog_with_fit(ax, x, y, censored=c, fit_min=fit_min, label=label, color=color, marker=marker,
                               extend_fit=extend_fit)
    except ValueError:
        if draw:
            ok = np.isfinite(x) & np.isfinite(y) & (x > 0) & (y > 0)
            ax.set_xscale("log")
            ax.set_yscale("log")
            ax.plot(x[ok & ~c], y[ok & ~c], ls="none", marker=marker, color=color, label=f"{label} (no fit)")
            ax.plot(x[ok & c], y[ok & c], ls="none", marker=marker, mfc="none", mec=color)
        return None
    finally:
        if not draw:
            plt.close(fig)


PANEL_TITLES = {"cdt": "relaxation, CDT (max_area)", "boxes": "relaxation, boxes (n_cells)",
                "micp": "MICP on boxes (1 thread, 60 s limit)"}
#: Series drawn (not fitted) on another series' panel: MICP on the unrefined CDT (one size only).
OVERLAY = {"micp_cdt": "micp"}


def make_figure(agg: dict[str, dict[str, Any]], out: str | Path, fit_min: dict[str, float | None],
                script: str = "analysis/fig_gcs.py") -> dict[str, dict[str, FitResult | None]]:
    """Draw one panel per series (compile + solve) and fit every metric; returns all fits."""
    main = ("cdt", "boxes", "micp")
    order = [s for s in main if s in agg] + sorted(s for s in agg if s not in main and s not in OVERLAY)
    fig, axes = new_figure(len(order), 1, width="double", aspect=0.95, squeeze=False)
    fits: dict[str, dict[str, FitResult | None]] = {}
    markers = {"compile": "s", "solve": "o"}
    for ax, s in zip(axes[0], order):
        d = agg[s]
        fits[s] = {}
        for i, name in enumerate(METRICS):
            draw = name in PLOTTED
            fits[s][name] = fit_series(ax, d["points"][name], fit_min=fit_min.get(s), label=name if draw else None,
                                       color=COLORS[i] if draw else None, marker=markers.get(name, "o"), draw=draw,
                                       extend_fit=(s != "micp"))
        c = d["counts"]
        extra = []
        if c.get("optimal_inaccurate"):
            extra.append(f"{c['optimal_inaccurate']} inaccurate")
        if c.get("time_limit") or c.get("runner_censored"):
            extra.append(f"{c.get('time_limit', 0) + c.get('runner_censored', 0)} censored")
        if c.get("disconnected"):
            extra.append(f"{c['disconnected']} disconnected (omitted)")
        if c.get("solver_error"):
            extra.append(f"{c['solver_error']} solver errors (omitted)")
        fm = fit_min.get(s)
        ax.set_title(PANEL_TITLES.get(s, s) + (f"\nfit on $\\geq${fm:g} regions" if fm else "\nfit on all uncensored")
                     + ("\n" + ", ".join(extra) if extra else ""), fontsize=7)
        for ov, host in OVERLAY.items():
            if host != s or ov not in agg:
                continue
            fits[ov] = {name: None for name in METRICS}
            for i, name in enumerate(PLOTTED):
                x, y, cc = agg[ov]["points"][name]
                okk = np.isfinite(y) & (y > 0)
                ax.plot(x[okk & ~cc], y[okk & ~cc], ls="none", marker="^", color=COLORS[METRICS_ORDER.index(name)],
                        alpha=0.8, label=f"{name}, MICP on CDT (not fitted)")
                ax.plot(x[okk & cc], y[okk & cc], ls="none", marker="^", mfc="none", mec=COLORS[METRICS_ORDER.index(name)])
        from matplotlib.ticker import NullFormatter

        ax.xaxis.set_minor_formatter(NullFormatter())
        ax.set_xlabel("#regions")
        ax.legend(loc="upper left", fontsize=6)
    axes[0][0].set_ylabel("time [s] (DEV timings)")
    save_fig(fig, out, script=script, title="E2 GCS log-log scaling")
    return fits


def _edges_fit(d: dict[str, Any], fit_min_regions: float | None) -> dict[str, Any] | None:
    """Solve time vs #GCS edges (same points and region-count fit range as the plotted fit; not drawn)."""
    x, y, c = d["points"]["solve"]
    keep = np.ones(len(x), dtype=bool) if fit_min_regions is None else x >= fit_min_regions
    f = fit_series(None, (d["n_edges"][keep], y[keep], c[keep]), fit_min=None, label=None, color=None, draw=False)
    return None if f is None else f.as_dict()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("jsonl", nargs="?", default=str(DEFAULT_IN))
    ap.add_argument("--out", default=str(DEFAULT_FIG))
    ap.add_argument("--slopes-out", default=str(DEFAULT_SLOPES))
    ap.add_argument("--fit-min-cdt", type=float, default=250.0)
    ap.add_argument("--fit-min-boxes", type=float, default=50.0)
    ap.add_argument("--fit-min-micp", type=float, default=None)
    args = ap.parse_args(argv)

    rows = load_rows(args.jsonl)
    agg = aggregate(rows)
    if not agg:
        print(f"no gcs/gcs_micp rows in {args.jsonl}", file=sys.stderr)
        return 1
    fit_min = {"cdt": args.fit_min_cdt, "boxes": args.fit_min_boxes, "micp": args.fit_min_micp}
    fits = make_figure(agg, args.out, fit_min)
    payload = {
        "_note": stamp("analysis/fig_gcs.py"),
        "source": str(args.jsonl),
        "timing": "DEV",
        "x": "n_regions (per-map point = median over rounding seeds)",
        "fit_min": fit_min,
        "plotted": list(PLOTTED),
        "series": {s: {"counts": agg[s]["counts"], "settings": agg[s]["settings"],
                       "n_regions_range": [float(np.min(agg[s]["points"]["solve"][0])),
                                           float(np.max(agg[s]["points"]["solve"][0]))]
                       if len(agg[s]["points"]["solve"][0]) else None,
                       "fits": {k: (v.as_dict() if v is not None else None) for k, v in fits[s].items()},
                       "solve_vs_edges": _edges_fit(agg[s], fit_min.get(s))}
                   for s in fits},
    }
    Path(args.slopes_out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.slopes_out).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    for s, f in fits.items():
        for k, v in f.items():
            print(f"{s:6s} {k:12s} " + ("no fit" if v is None else
                                        f"{v.text(3)}  (n={v.n_points}, range={v.fit_range}, r2={v.r2:.3f}, "
                                        f"censored={v.n_censored})"))
    print(f"wrote {args.out} and {args.slopes_out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
