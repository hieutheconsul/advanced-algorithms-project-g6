#!/usr/bin/env python
"""E3: profile of the GCS pipeline at 3 region counts (W5-B3, Plan W5-B#3).

Usage::

    OMP_NUM_THREADS=1 .venv/bin/python analysis/profile_gcs.py            # -> results/e3/gcs_profile.json
    .venv/bin/python analysis/profile_gcs.py --plot-only                  # figure from the existing JSON
    # pre-amendment pipeline (cvxpy restriction, Clarabel default regularisation), for before/after:
    OMP_NUM_THREADS=1 .venv/bin/python analysis/profile_gcs.py --restriction-method cvxpy \
        --relax-static-reg default --out results/e3/gcs_profile_before.json --no-plot

The pipeline is the one of :func:`gcsplan.gcs.solve.solve_gcs` with the E1
rounding (``"mixed"``, N=10 paths, M=100 trials), run stage by stage here so
every stage gets its own timer:

==================  ============================================================
``decomposition``   :func:`gcsplan.decomp.decompose`
``region_graph``    :func:`gcsplan.gcs.graph.build_region_graph` (offline)
``attach``          :func:`gcsplan.gcs.graph.attach` (locate s/g, s/t edges)
``model_build``     cvxpy expression tree (``GCSResult.build_time_s``)
``compile``         cvxpy canonicalisation (``problem.compilation_time``)
``solve``           Clarabel alone (``solver_stats.solve_time``)
``cvxpy_other``     rest of the relaxation call (precheck BFS, unpacking)
``rounding``        candidate paths: greedy + flow decomposition + random DFS
``restriction_cvxpy``  restriction SOCPs: everything but the solver (wall of every
                    :func:`~gcsplan.gcs.restriction.solve_restriction` call minus
                    its solver time): cvxpy model build + canonicalisation with
                    ``--restriction-method cvxpy``, sparse assembly + Clarabel
                    set-up with the default direct method (key name kept for
                    ``analysis/numbers_tex.py``)
``restriction_solve``  restriction SOCPs: Clarabel alone (``RestrictionResult.solve_time_s``)
==================  ============================================================

``rounding`` and the two restriction stages are split by wrapping the
``solve_restriction`` name that :mod:`gcsplan.gcs.rounding` calls with a
timer (in this process only; no library code is changed). Stage times are the
median over ``--repeats`` un-profiled runs; one extra run under ``cProfile``
gives the top functions by own time and an independent per-stage split
(cumulative time of the stage entry points) as a cross-check. The cProfile
numbers carry profiler overhead, so the figure uses the un-profiled timers.

``online_s`` per size = attach + model build + compile + solve + cvxpy other
+ rounding + restriction (Plan §1.3; decomposition and region graph are
offline). ``--restriction-method`` and ``--relax-static-reg`` select the
restriction implementation and the relaxation's Clarabel regularisation, so
the pre- and post-amendment pipelines (G4 decisions 9 and 10) can be timed
with the same script.

Timings are DEV timings unless run on the official machine.
"""

from __future__ import annotations

import argparse
import cProfile
import json
import os
import pstats
import statistics
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (str(ROOT), str(ROOT / "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

STAGES: tuple[str, ...] = ("decomposition", "region_graph", "attach", "model_build", "compile", "solve",
                           "cvxpy_other", "rounding", "restriction_cvxpy", "restriction_solve")
OFFLINE_STAGES = ("decomposition", "region_graph")

#: Default sizes: CDT on random_nonconvex size 60 seed 0 (tuning seed), unrefined / max_area 20 / 5
#: (about 78 / 640 / 2500 regions, the same knobs as experiments/configs/e2_gcs.yaml).
DEFAULT_SIZES: tuple[dict[str, Any], ...] = (
    {"label": "small", "kind": "cdt", "decomp_kw": {}},
    {"label": "medium", "kind": "cdt", "decomp_kw": {"max_area": 20}},
    {"label": "large", "kind": "cdt", "decomp_kw": {"max_area": 5}},
)
DEFAULT_INSTANCE = {"family": "random_nonconvex", "size": 60, "seed": 0}

#: Stage entry points used for the cProfile cross-check: stage -> (file suffix, function name).
_PROFILE_ENTRY: dict[str, tuple[str, str]] = {
    "decomposition": ("decomp/__init__.py", "decompose"),
    "region_graph": ("gcs/graph.py", "build_region_graph"),
    "attach": ("gcs/graph.py", "attach"),
    "model_build": ("gcs/relaxation.py", "build_gcs_program"),
    "compile": ("cvxpy/problems/problem.py", "get_problem_data"),
    "solve": ("reductions/solvers/solving_chain.py", "solve_via_data"),
    "restriction": ("gcs/restriction.py", "solve_restriction"),
}


def _git_hash() -> str | None:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def run_pipeline(instance: Any, kind: str, decomp_kw: dict, *, seed: int = 0, max_paths: int = 10,
                 max_trials: int = 100, restriction_method: str = "clarabel",
                 relax_opts: dict | None = None) -> dict[str, Any]:
    """One pass of the GCS pipeline with a timer per stage; returns stage times and a few counts."""
    from gcsplan.decomp import decompose
    from gcsplan.gcs import rounding as rounding_mod
    from gcsplan.gcs.graph import attach, build_region_graph
    from gcsplan.gcs.relaxation import solve_relaxation
    from gcsplan.gcs.restriction import candidate_paths

    t: dict[str, float] = {}
    w0 = time.perf_counter()
    dec = decompose(instance, kind=kind, **decomp_kw)
    w1 = time.perf_counter()
    rg = build_region_graph(dec)
    w2 = time.perf_counter()
    g = attach(rg, instance.start, instance.goal)
    w3 = time.perf_counter()
    rel = solve_relaxation(g, solver_opts=relax_opts)
    w4 = time.perf_counter()
    t["decomposition"], t["region_graph"], t["attach"] = w1 - w0, w2 - w1, w3 - w2
    t["model_build"], t["compile"], t["solve"] = rel.build_time_s, rel.compile_time_s, rel.solve_time_s
    t["cvxpy_other"] = max(0.0, (w4 - w3) - rel.build_time_s - rel.compile_time_s - rel.solve_time_s)
    t["rounding"] = t["restriction_cvxpy"] = t["restriction_solve"] = 0.0
    n_cand = n_restr = 0
    if rel.feasible:
        orig = rounding_mod.solve_restriction
        acc = {"t": 0.0, "solve": 0.0, "n": 0}

        def _timed(*a: Any, **k: Any):
            s = time.perf_counter()
            r = orig(*a, **k)
            acc["t"] += time.perf_counter() - s
            acc["solve"] += float(getattr(r, "solve_time_s", 0.0) or 0.0)
            acc["n"] += 1
            return r

        rounding_mod.solve_restriction = _timed
        try:
            r0 = time.perf_counter()
            extra = candidate_paths(g, rel.y, max_paths=max_paths)
            rr = rounding_mod.randomized_rounding(g, rel.y, rel.LB, np.random.default_rng(seed), n_paths=max_paths,
                                                  max_trials=max_trials, extra_candidates=extra,
                                                  method=restriction_method)
            r1 = time.perf_counter()
        finally:
            rounding_mod.solve_restriction = orig
        t["restriction_solve"] = acc["solve"]
        t["restriction_cvxpy"] = max(0.0, acc["t"] - acc["solve"])
        t["rounding"] = max(0.0, (r1 - r0) - acc["t"])
        n_cand, n_restr = rr.n_candidates, acc["n"]
    wall = time.perf_counter() - w0
    return {"times": t, "wall_s": wall, "n_regions": g.n_regions, "n_edges": g.n_edges, "status": rel.status,
            "n_candidates": n_cand, "n_restrictions": n_restr, "LB": rel.LB,
            "UB": rr.UB if rel.feasible else float("inf")}


def profile_split(prof: cProfile.Profile, top: int = 15) -> tuple[dict[str, float], list[dict[str, Any]], float]:
    """Per-stage cumulative times from cProfile entry points, top functions by own time, total time."""
    st = pstats.Stats(prof)
    cum: dict[str, float] = {k: 0.0 for k in _PROFILE_ENTRY}
    rows = []
    for (fname, line, func), (cc, nc, tt, ct, _callers) in st.stats.items():  # type: ignore[attr-defined]
        fn = fname.replace(os.sep, "/")
        for stage, (suffix, name) in _PROFILE_ENTRY.items():
            if func == name and fn.endswith(suffix):
                cum[stage] += ct
        rows.append({"function": f"{Path(fname).name}:{line}({func})", "ncalls": nc, "tottime_s": tt, "cumtime_s": ct})
    rows.sort(key=lambda r: r["tottime_s"], reverse=True)
    # The restriction SOCPs also go through get_problem_data/solve_via_data, so in this
    # cross-check "compile" and "solve" cover ALL cvxpy calls (pstats cannot separate them).
    return cum, rows[:top], float(st.total_tt)  # type: ignore[attr-defined]


def profile_sizes(sizes: list[dict[str, Any]], inst_spec: dict, repeats: int = 3, seed: int = 0,
                  restriction_method: str = "clarabel", relax_opts: dict | None = None) -> dict[str, Any]:
    from gcsplan.experiments.common import build_instance

    inst = build_instance(inst_spec)
    kw = {"seed": seed, "restriction_method": restriction_method, "relax_opts": relax_opts}
    out_sizes = []
    for sz in sizes:
        runs = [run_pipeline(inst, sz["kind"], sz["decomp_kw"], **kw) for _ in range(repeats)]
        med = {k: statistics.median(r["times"][k] for r in runs) for k in STAGES}
        wall = statistics.median(r["wall_s"] for r in runs)
        prof = cProfile.Profile()
        prof.enable()
        prun = run_pipeline(inst, sz["kind"], sz["decomp_kw"], **kw)
        prof.disable()
        cum, top, total_prof = profile_split(prof)
        total = sum(med.values())
        out_sizes.append({
            "label": sz["label"], "kind": sz["kind"], "decomp_kw": sz["decomp_kw"],
            "n_regions": runs[0]["n_regions"], "n_edges": runs[0]["n_edges"],
            "relaxation_status": runs[0]["status"], "n_candidates": runs[0]["n_candidates"],
            "LB": runs[0]["LB"], "UB": runs[0]["UB"],
            "online_s": statistics.median(sum(v for k, v in r["times"].items() if k not in OFFLINE_STAGES)
                                          for r in runs),
            "n_restrictions": runs[0]["n_restrictions"],
            "stage_time_s": med, "stage_share": {k: (v / total if total > 0 else 0.0) for k, v in med.items()},
            "stage_sum_s": total, "wall_s": wall, "coverage": total / wall if wall > 0 else None,
            "repeats": repeats,
            "cprofile": {"total_s": total_prof, "wall_s": prun["wall_s"], "entry_cumtime_s": cum,
                         "note": "compile/solve here sum ALL cvxpy calls (relaxation + restriction SOCPs)",
                         "top_tottime": top},
        })
        print(f"[profile_gcs] {sz['label']}: {runs[0]['n_regions']} regions, wall {wall:.3f} s, "
              + ", ".join(f"{k} {100 * v / total:.0f}%" for k, v in med.items() if total > 0), file=sys.stderr)
    from gcsplan.envinfo import collect
    from gcsplan.gcs.solvers import clarabel_opts

    return {"generated_by": "analysis/profile_gcs.py", "git": _git_hash(), "timing": "DEV",
            "instance": inst_spec, "rounding": {"kind": "mixed", "max_paths": 10, "max_trials": 100, "seed": seed},
            "restriction_method": restriction_method,
            "relax_solver_options": relax_opts if relax_opts is not None else clarabel_opts(),
            "stages": list(STAGES), "sizes": out_sizes, "env": collect()}


STAGE_LABELS = {"decomposition": "decomposition", "region_graph": "region graph", "attach": "attach s/g",
                "model_build": "cvxpy model build", "compile": "cvxpy compile", "solve": "Clarabel solve",
                "cvxpy_other": "cvxpy other", "rounding": "rounding (paths)",
                "restriction_cvxpy": "restriction: build (excl. solver)", "restriction_solve": "restriction: Clarabel"}


def plot_profile(data: dict[str, Any], out: Path) -> None:
    """Stacked bars for the profiled sizes: absolute seconds (left) and shares (right)."""
    from analysis.plots import COLORS, new_figure, save_fig

    sizes = data["sizes"]
    stages = data["stages"]
    labels = [f"{s['label']}\n{s['n_regions']} regions" for s in sizes]
    x = np.arange(len(sizes))
    # tiny stages (attach, cvxpy other) in greys so the 8 palette colours go to the visible ones
    greys = {"attach": "#9e9e9e", "cvxpy_other": "#cfcfcf"}
    palette = iter(COLORS)
    colors = {st: greys.get(st) or next(palette) for st in stages}
    fig, axes = new_figure(2, 1, width="double", aspect=0.9)
    for ax, key, ylab in ((axes[0], "stage_time_s", "time [s]"), (axes[1], "stage_share", "share of stage-time sum")):
        bottom = np.zeros(len(sizes))
        for st in stages:
            h = np.array([s[key][st] for s in sizes])
            ax.bar(x, h, bottom=bottom, color=colors[st], edgecolor="white", linewidth=0.6, width=0.6,
                   label=STAGE_LABELS.get(st, st))
            if key == "stage_share":
                for xi, (b0, v) in enumerate(zip(bottom, h)):
                    if v >= 0.06:
                        ax.text(xi, b0 + v / 2, f"{100 * v:.0f}%", ha="center", va="center", fontsize=6,
                                color="white")
            bottom += h
        ax.set_xticks(x, labels)
        ax.set_ylabel(ylab)
        ax.grid(axis="x", visible=False)
    axes[1].set_ylim(0, 1)
    axes[1].legend(loc="center left", bbox_to_anchor=(1.02, 0.5), fontsize=6.5)
    axes[0].set_title(f"E3 GCS pipeline (CDT, mixed rounding), median of {sizes[0].get('repeats', 1)} runs",
                      fontsize=7.5)
    axes[1].set_title("shares (DEV timings)", fontsize=7.5)
    save_fig(fig, out, script="analysis/profile_gcs.py", title="E3 GCS profile")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=str(ROOT / "results" / "e3" / "gcs_profile.json"))
    ap.add_argument("--fig", default=str(ROOT / "report" / "figures" / "e3_gcs.pdf"))
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--plot-only", action="store_true", help="skip profiling; plot the existing --out JSON")
    ap.add_argument("--restriction-method", choices=("clarabel", "cvxpy"), default="clarabel",
                    help="restriction implementation (cvxpy = pre-amendment reference)")
    ap.add_argument("--relax-static-reg", default="adopted",
                    help="relaxation Clarabel static regularisation: 'adopted' (clarabel_opts default), "
                         "'default' (Clarabel's own 1e-8, pre-amendment) or a number")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)
    out = Path(args.out)
    if args.plot_only:
        data = json.loads(out.read_text())
    else:
        from gcsplan.gcs.solvers import clarabel_opts

        if args.relax_static_reg == "adopted":
            relax_opts = clarabel_opts()
        elif args.relax_static_reg == "default":
            relax_opts = clarabel_opts(static_reg=None)
        else:
            relax_opts = clarabel_opts(static_reg=float(args.relax_static_reg))
        data = profile_sizes([dict(s) for s in DEFAULT_SIZES], dict(DEFAULT_INSTANCE), repeats=args.repeats,
                             restriction_method=args.restriction_method, relax_opts=relax_opts)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(data, indent=1, default=str) + "\n")
        print(f"[profile_gcs] wrote {out}", file=sys.stderr)
    if not args.no_plot:
        plot_profile(data, Path(args.fig))
        print(f"[profile_gcs] wrote {args.fig}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
