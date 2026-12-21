#!/usr/bin/env python
"""E3: where does the rotational-sweep visibility graph spend its time? (W5-A4, Plan W5-A#4)

Usage::

    .venv/bin/python analysis/profile_vg.py                     # n = 2^9, 2^10; tuning maps 0, 1, 2
    .venv/bin/python analysis/profile_vg.py --sizes 512 --seeds 0 --repeats 1   # quick look

Writes ``results/e3/vg_profile.json`` and ``report/figures/e3_vg.pdf``.

Method (one process, ``random_nonconvex`` maps, tuning seeds only):

1. **Plain timing** (no profiler): ``optimal_length(inst, "sweep", use_cache=False)``
   ``--repeats`` times; median of the total wall time, the VG build
   (``build_time_s``) and the A* query (``query_time_s``). These are the
   denominators: profilers inflate pure-Python code, so shares are always
   rescaled to the *unprofiled* build/A* times.
2. **line_profiler** on ``build_visgraph_sweep``: every source line of the
   builder is mapped to a phase (:func:`line_phases`, from the section
   comments and the call on the line), the per-phase line time is turned
   into a fraction of the profiled builder time, and that fraction is applied
   to the plain build time. A line's time includes the functions it calls, so
   e.g. ``status.add(ob)`` carries the ``SortedList`` bisection *and* the
   ``_StatusEdge.__lt__``/``dist`` comparator calls.
3. **cProfile** of the whole ``optimal_length`` call: function-level counts
   and times (``SortedList.add/remove``, the comparator, ``_orient_xy`` by
   caller, the three visibility tests, A*). This is the cross-check for the
   line-level split and the only source for ``orient``, which is spread over
   several phases (it is reported as an overlapping sub-share, not stacked).

Shares are of the plain total wall time of ``optimal_length``; the
``residual`` is what no phase claims (oracle bookkeeping outside the builder
and A*, plus builder lines that were never hit). Acceptance (W5-A4): the
named shares sum to >= 90 %.

A* expanded nodes against |V| come from the profiled maps and, if present,
from every ``vg_sweep`` row of ``results/e2/vg.jsonl`` (E2, all sizes).

Timings are whatever machine this runs on: DEV timings unless run on the
official machine (Global rule 5).
"""

from __future__ import annotations

import argparse
import cProfile
import inspect
import json
import math
import pstats
import re
import statistics
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Any, Callable

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT / "src", ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# --------------------------------------------------------------------------- #
# Phases
# --------------------------------------------------------------------------- #

#: Fine phases of ``build_visgraph_sweep`` (line-level) -> top-level category.
PHASE_GROUP: dict[str, str] = {
    "setup": "setup (once per map)",
    "source_prep": "per-source numpy prep",
    "angular_sort": "angular sort + events",
    "event_grouping": "angular sort + events",
    "side_classification": "per-source numpy prep",
    "status_insert_delete": "status BST (SortedList)",
    "status_query": "status BST (SortedList)",
    "status_bookkeeping": "status BST (SortedList)",
    "vis_fast": "visibility tests",
    "vis_restricted": "visibility tests",
    "vis_kernel": "visibility tests",
    "vis_control": "visibility tests",
    "event_loop": "sweep loop overhead",
}

#: Stacking order of the top-level categories in the figure / JSON (residual last).
CATEGORIES: tuple[str, ...] = (
    "angular sort + events",
    "status BST (SortedList)",
    "visibility tests",
    "per-source numpy prep",
    "sweep loop overhead",
    "setup (once per map)",
    "A* query",
    "residual",
)

#: Section markers in the builder source: (substring, phase that starts at that line).
_SECTIONS: tuple[tuple[str, str], ...] = (
    ("for i in range(n - 1)", "source_prep"),
    ("# --- angular order", "angular_sort"),
    ("groups: list[list[int]]", "event_grouping"),
    ("# --- initial status", "side_classification"),
    ("# --- sweep", "event_loop"),
    ("# first up to 3 status edges", "status_query"),
    ("blocked = None", "vis_control"),
    ("# status update", "status_bookkeeping"),
    ("if prune ==", "setup"),
)

#: Per-line overrides by content (checked in order; they win over the section).
_OVERRIDES: tuple[tuple[re.Pattern, str], ...] = (
    (re.compile(r"\bstatus\.(add|remove)\(|\bdel status\["), "status_insert_delete"),
    (re.compile(r"\b_proper_cross\("), "vis_fast"),
    (re.compile(r"\brestricted\(i\b"), "vis_restricted"),
    (re.compile(r"\bkernel\(i\b"), "vis_kernel"),
)


def line_phases(func: Callable) -> dict[int, str]:
    """``{absolute line number: phase}`` for every line of ``func``'s source.

    Sections start at the marker lines of :data:`_SECTIONS` (each marker is
    used once, in order; lines before the first marker are ``setup``); the
    content rules of :data:`_OVERRIDES` win over the section. Raises
    ``ValueError`` if a marker is missing (the builder changed: update the
    markers rather than silently mis-attributing time).
    """
    lines, first = inspect.getsourcelines(func)
    out: dict[int, str] = {}
    phase = "setup"
    k = 0
    for off, text in enumerate(lines):
        if k < len(_SECTIONS) and _SECTIONS[k][0] in text:
            phase = _SECTIONS[k][1]
            k += 1
        p = phase
        for rx, ph in _OVERRIDES:
            if rx.search(text):
                p = ph
                break
        out[first + off] = p
    if k < len(_SECTIONS):
        raise ValueError(f"marker {_SECTIONS[k][0]!r} not found in {func.__qualname__}; update _SECTIONS")
    return out


def group_phases(phase_s: dict[str, float]) -> dict[str, float]:
    out: dict[str, float] = defaultdict(float)
    for ph, t in phase_s.items():
        out[PHASE_GROUP[ph]] += t
    return dict(out)


# --------------------------------------------------------------------------- #
# Measurements
# --------------------------------------------------------------------------- #


def plain_timing(inst: Any, repeats: int) -> dict[str, Any]:
    """Median over ``repeats`` unprofiled oracle calls: total, build, A*, plus the run's counters."""
    from gcsplan.visgraph.oracle import optimal_length

    tot, bld, ast = [], [], []
    st: dict = {}
    for _ in range(repeats):
        t0 = time.perf_counter()
        _, _, st = optimal_length(inst, method="sweep", use_cache=False)
        tot.append(time.perf_counter() - t0)
        bld.append(float(st["build_time_s"]))
        ast.append(float(st["query_time_s"]))
    keep = ("n_nodes", "n_edges", "expanded", "pushes", "edges_relaxed", "n_fast_blocked", "n_restricted",
            "n_kernel", "n_degenerate_sources")
    return {
        "total_s": statistics.median(tot),
        "build_s": statistics.median(bld),
        "astar_s": statistics.median(ast),
        "total_s_all": tot,
        "counters": {k: st.get(k) for k in keep},
    }


def _fkey(k: tuple) -> str:
    f, line, name = k
    return f"{Path(f).name}:{line}:{name}" if f != "~" else name


def cprofile_stats(inst: Any) -> dict[str, Any]:
    """Function-level profile of one oracle call (times in seconds, *profiled* clock)."""
    from gcsplan.visgraph.oracle import optimal_length

    pr = cProfile.Profile()
    pr.enable()
    optimal_length(inst, method="sweep", use_cache=False)
    pr.disable()
    raw = pstats.Stats(pr).stats  # {(file, line, name): (cc, nc, tt, ct, callers)}
    total = sum(v[2] for v in raw.values())

    def pick(pred) -> list[tuple[tuple, tuple]]:
        return [(k, v) for k, v in raw.items() if pred(k)]

    def agg(items, field):  # field 1 = ncalls, 2 = tottime, 3 = cumtime
        return float(sum(v[field] for _, v in items))

    in_file = lambda k, s: s in k[0].replace("\\", "/")  # noqa: E731
    sl_add = pick(lambda k: in_file(k, "sortedcontainers") and k[2] == "add")
    sl_rem = pick(lambda k: in_file(k, "sortedcontainers") and k[2] == "remove")
    sl_iter = pick(lambda k: in_file(k, "sortedcontainers") and k[2] == "__iter__")
    lt = pick(lambda k: in_file(k, "visgraph/sweep.py") and k[2] == "__lt__")
    dist = pick(lambda k: in_file(k, "visgraph/sweep.py") and k[2] == "dist")
    edge_init = pick(lambda k: in_file(k, "visgraph/sweep.py") and k[2] == "__init__")
    orient = pick(lambda k: k[2] == "_orient_xy")
    fast = pick(lambda k: k[2] == "_proper_cross")
    restr = pick(lambda k: in_file(k, "visgraph/sweep.py") and k[2] == "restricted")
    kern = pick(lambda k: in_file(k, "visgraph/sweep.py") and k[2] == "kernel")
    astar = pick(lambda k: in_file(k, "visgraph/astar.py") and k[2] == "astar")
    build = pick(lambda k: k[2] == "build_visgraph_sweep")

    orient_by_caller: dict[str, dict[str, float]] = defaultdict(lambda: {"ncalls": 0.0, "tottime_s": 0.0})
    for _, v in orient:
        for ck, cv in v[4].items():  # caller -> (cc, nc, tt, ct)
            d = orient_by_caller[ck[2]]
            d["ncalls"] += cv[1]
            d["tottime_s"] += cv[2]

    def share(x: float) -> float:
        return x / total if total > 0 else math.nan

    funcs = {
        "SortedList.add (cum)": agg(sl_add, 3),
        "SortedList.remove (cum)": agg(sl_rem, 3),
        "SortedList.__iter__ (cum)": agg(sl_iter, 3),
        "comparator __lt__ + dist (self)": agg(lt, 2) + agg(dist, 2),
        "_StatusEdge.__init__ (self)": agg(edge_init, 2),
        "_orient_xy (self, all callers)": agg(orient, 2),
        "_proper_cross (cum, fast test)": agg(fast, 3),
        "restricted (cum)": agg(restr, 3),
        "kernel (cum)": agg(kern, 3),
        "astar (cum)": agg(astar, 3),
        "build_visgraph_sweep (self)": agg(build, 2),
        "build_visgraph_sweep (cum)": agg(build, 3),
    }
    return {
        "total_profiled_s": total,
        "functions_s": funcs,
        "functions_share": {k: share(v) for k, v in funcs.items()},
        "ncalls": {
            "SortedList.add": agg(sl_add, 1),
            "SortedList.remove": agg(sl_rem, 1),
            "_StatusEdge.__lt__": agg(lt, 1),
            "_StatusEdge.dist": agg(dist, 1),
            "_orient_xy": agg(orient, 1),
            "_proper_cross": agg(fast, 1),
            "restricted": agg(restr, 1),
            "kernel": agg(kern, 1),
        },
        "orient_by_caller": {k: dict(v) for k, v in sorted(orient_by_caller.items())},
        "top_tottime": [
            {"func": _fkey(k), "ncalls": v[1], "tottime_s": v[2], "cumtime_s": v[3]}
            for k, v in sorted(raw.items(), key=lambda kv: -kv[1][2])[:15]
        ],
    }


def line_profile(inst: Any) -> dict[str, Any]:
    """Per-phase line time of ``build_visgraph_sweep`` (profiled clock) and the unmapped/unused lines."""
    from line_profiler import LineProfiler

    from gcsplan.visgraph import sweep

    func = sweep.build_visgraph_sweep
    phases = line_phases(func)
    lp = LineProfiler(func)
    lp.runcall(func, inst)
    st = lp.get_stats()
    phase_s: dict[str, float] = defaultdict(float)
    unmapped = 0.0
    total = 0.0
    for (_, _, name), entries in st.timings.items():
        if name != "build_visgraph_sweep":
            continue
        for lineno, _hits, t in entries:
            ts = t * st.unit
            total += ts
            ph = phases.get(lineno)
            if ph is None:
                unmapped += ts
            else:
                phase_s[ph] += ts
    return {"total_profiled_s": total, "phase_s": dict(phase_s), "unmapped_s": unmapped}


# --------------------------------------------------------------------------- #
# Shares
# --------------------------------------------------------------------------- #


def compute_shares(plain: dict, lprof: dict) -> dict[str, Any]:
    """Fine and top-level shares of the plain total time (fractions; residual included)."""
    T, B, A = plain["total_s"], plain["build_s"], plain["astar_s"]
    lt = lprof["total_profiled_s"]
    fine = {ph: (t / lt) * B / T for ph, t in lprof["phase_s"].items()} if lt > 0 else {}
    top = {c: 0.0 for c in CATEGORIES}
    for ph, s in fine.items():
        top[PHASE_GROUP[ph]] += s
    top["A* query"] = A / T
    named = sum(v for k, v in top.items() if k != "residual")
    top["residual"] = max(0.0, 1.0 - named)
    return {"fine": fine, "top": top, "named_sum": named}


def a_star_points(e2_path: Path | None, runs: list[dict]) -> dict[str, Any]:
    """(|V|, expanded) points: E2 ``vg_sweep`` rows (one per map; repeats are identical) + profile runs."""
    pts: dict[str, tuple[int, int, str]] = {}
    if e2_path is not None and e2_path.is_file():
        with open(e2_path, encoding="utf-8") as fh:
            for line in fh:
                try:
                    r = json.loads(line)
                except json.JSONDecodeError:
                    continue
                m = r.get("metrics") or {}
                if r.get("method") != "vg_sweep" or r.get("status") != "ok" or m.get("expanded") is None:
                    continue
                pts[str(r.get("instance_hash"))] = (int(m["n_nodes"]), int(m["expanded"]), "e2")
    for r in runs:
        c = r["plain"]["counters"]
        pts.setdefault(r["instance_hash"], (int(c["n_nodes"]), int(c["expanded"]), "e3"))
    V = np.array([p[0] for p in pts.values()], dtype=float)
    X = np.array([p[1] for p in pts.values()], dtype=float)
    out: dict[str, Any] = {"n_points": len(pts), "points": sorted([list(p) for p in pts.values()])}
    if len(pts):
        ratio = X / V
        out["expanded_over_V_median"] = float(np.median(ratio))
        out["expanded_over_V_iqr"] = [float(np.percentile(ratio, 25)), float(np.percentile(ratio, 75))]
        out["expanded_over_V_max"] = float(ratio.max())
    ok = (V > 0) & (X > 0)
    if ok.sum() >= 3 and np.ptp(np.log10(V[ok])) > 0:
        from scipy.stats import linregress

        reg = linregress(np.log10(V[ok]), np.log10(X[ok]))
        out["loglog_slope"] = float(reg.slope)
        out["loglog_slope_se"] = float(reg.stderr)
    return out


# --------------------------------------------------------------------------- #
# Figure
# --------------------------------------------------------------------------- #


def make_figure(profile: dict, out: Path, script: str = "analysis/profile_vg.py") -> Path:
    from analysis.plots import COLORS, _TEXT, _TEXT2, new_figure, save_fig

    runs = profile["runs"]
    fig, (ax, ax2) = new_figure(2, 1, width="double", aspect=0.62,
                                gridspec_kw={"width_ratios": [1.9, 1.0]})
    labels = [f"n={r['n']}, map {r['seed']}" for r in runs]
    left = np.zeros(len(runs))
    seg_colors = list(COLORS[: len(CATEGORIES) - 1]) + ["#cfcfcf"]
    for ci, cat in enumerate(CATEGORIES):
        vals = np.array([100.0 * r["shares"]["top"].get(cat, 0.0) for r in runs])
        ax.barh(labels, vals, left=left, color=seg_colors[ci], edgecolor="white", linewidth=0.8, height=0.62,
                label=cat)
        for yi, (l0, v) in enumerate(zip(left, vals)):
            if v >= 6:
                ax.text(l0 + v / 2, yi, f"{v:.0f}", ha="center", va="center", fontsize=6.2,
                        color="white" if ci < len(CATEGORIES) - 1 else _TEXT)
        left += vals
    ax.set_xlim(0, 100)
    ax.set_xlabel("share of unprofiled run time [%] (build + A*)")
    ax.invert_yaxis()
    ax.grid(axis="y", visible=False)
    ax.legend(ncol=4, loc="upper center", bbox_to_anchor=(0.62, -0.3), fontsize=6.2)
    ax.set_title("E3 sweep VG profile (line_profiler phases, rescaled to plain timing)", color=_TEXT2)

    a = profile["astar"]
    P = np.array(a["points"], dtype=object) if a["points"] else np.zeros((0, 3), dtype=object)
    if len(P):
        V = P[:, 0].astype(float)
        X = P[:, 1].astype(float)
        ax2.plot(V, X, ls="none", marker="o", color=COLORS[0], mec="white", mew=0.5, alpha=0.85,
                 label="maps (E2 + E3)")
        lo, hi = V.min() * 0.8, V.max() * 1.25
        ax2.plot([lo, hi], [lo, hi], color="#666666", lw=1.0, ls=(0, (5, 2)), label="expanded = |V|")
        ax2.set_xscale("log")
        ax2.set_yscale("log")
        sl = a.get("loglog_slope")
        txt = f"median expanded/|V| = {a['expanded_over_V_median']:.2f}"
        if sl is not None:
            txt += f", slope {sl:.2f} ± {a['loglog_slope_se']:.2f}"
        ax2.legend(loc="upper left", fontsize=6.2)
        from matplotlib.ticker import NullFormatter

        ax2.xaxis.set_minor_formatter(NullFormatter())
        ax2.yaxis.set_minor_formatter(NullFormatter())
    ax2.set_xlabel("|V| (visibility-graph nodes)")
    ax2.set_ylabel("A* expanded nodes")
    ax2.set_title("A* expanded vs |V|" + (f"\n{txt}" if len(P) else ""), color=_TEXT2, fontsize=7)
    return save_fig(fig, out, script=script, title="E3 sweep visibility-graph profile")


# --------------------------------------------------------------------------- #
# Driver
# --------------------------------------------------------------------------- #


def profile_maps(sizes: list[int], seeds: list[int], repeats: int, family: str = "random_nonconvex",
                 log: Callable[[str], None] = print) -> list[dict]:
    from gcsplan.instances import generate

    insts = [(n, s, generate(family, n, s)) for n in sizes for s in seeds]
    runs: list[dict] = []
    for n, s, inst in insts:  # 1. plain timing first (no profiler has touched the builder yet)
        runs.append({"family": family, "n": n, "seed": s, "instance_hash": inst.canonical_hash(),
                     "n_obstacles": inst.n_obstacles, "plain": plain_timing(inst, repeats)})
        log(f"plain   n={n} seed={s}: total {runs[-1]['plain']['total_s']:.3f} s")
    for r, (n, s, inst) in zip(runs, insts):  # 2. cProfile
        r["cprofile"] = cprofile_stats(inst)
        log(f"cProfile n={n} seed={s}: {r['cprofile']['total_profiled_s']:.3f} s profiled")
    for r, (n, s, inst) in zip(runs, insts):  # 3. line_profiler (instruments the builder: last)
        r["line_profile"] = line_profile(inst)
        r["shares"] = compute_shares(r["plain"], r["line_profile"])
        log(f"lineprof n={n} seed={s}: named {100 * r['shares']['named_sum']:.1f} %")
    return runs


def summarize(runs: list[dict]) -> dict[str, Any]:
    by_n: dict[int, list[dict]] = defaultdict(list)
    for r in runs:
        by_n[r["n"]].append(r)
    out: dict[str, Any] = {}
    for n, rs in sorted(by_n.items()):
        top = {c: statistics.median(r["shares"]["top"][c] for r in rs) for c in CATEGORIES}
        fine_keys = sorted({k for r in rs for k in r["shares"]["fine"]})
        fine = {k: statistics.median(r["shares"]["fine"].get(k, 0.0) for r in rs) for k in fine_keys}
        cp = {k: statistics.median(r["cprofile"]["functions_share"][k] for r in rs)
              for k in rs[0]["cprofile"]["functions_share"]}
        orient = statistics.median(r["cprofile"]["functions_share"]["_orient_xy (self, all callers)"] for r in rs)
        out[str(n)] = {
            "maps": [r["seed"] for r in rs],
            "median_total_s": statistics.median(r["plain"]["total_s"] for r in rs),
            "top_shares_median": top,
            "fine_shares_median": fine,
            "named_sum_min": min(r["shares"]["named_sum"] for r in rs),
            "residual_max": max(r["shares"]["top"]["residual"] for r in rs),
            "orient_share_cprofile_median": orient,
            "cprofile_function_shares_median": cp,
        }
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sizes", type=int, nargs="+", default=[2**9, 2**10])
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2], help="tuning instance seeds (0-99)")
    ap.add_argument("--repeats", type=int, default=3, help="plain timing repeats (median)")
    ap.add_argument("--family", default="random_nonconvex")
    ap.add_argument("--e2", default=str(ROOT / "results" / "e2" / "vg.jsonl"),
                    help="E2 JSONL for extra (|V|, expanded) points; ignored if missing")
    ap.add_argument("--out", default=str(ROOT / "results" / "e3" / "vg_profile.json"))
    ap.add_argument("--fig", default=str(ROOT / "report" / "figures" / "e3_vg.pdf"))
    args = ap.parse_args(argv)
    if any(s >= 100 or s < 0 for s in args.seeds):
        ap.error("E3 uses tuning seeds 0-99 only (Global rule 3)")

    from analysis.plots import git_hash, stamp
    from gcsplan.envinfo import collect

    runs = profile_maps(args.sizes, args.seeds, args.repeats, args.family, log=lambda s: print(s, file=sys.stderr))
    env = collect()
    profile = {
        "_note": stamp("analysis/profile_vg.py"),
        "timing": "DEV (shared CPU; not the official timing machine run)",
        "git": git_hash(),
        "env": {k: env.get(k) for k in ("timestamp", "os", "cpu", "python", "threads") if k in env},
        "config": {"family": args.family, "sizes": args.sizes, "seeds": args.seeds, "repeats": args.repeats},
        "categories": list(CATEGORIES),
        "phase_group": PHASE_GROUP,
        "method": "shares of the median unprofiled optimal_length wall time; builder phases from line_profiler "
                  "fractions x plain build time; A* = plain query time; residual = 1 - named. orient share is "
                  "cProfile self time of _orient_xy (overlaps the visibility and event-grouping phases).",
        "runs": runs,
        "summary": summarize(runs),
    }
    profile["astar"] = a_star_points(Path(args.e2) if args.e2 else None, runs)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(profile, indent=2, default=float) + "\n", encoding="utf-8")
    make_figure(profile, Path(args.fig))
    for n, s in profile["summary"].items():
        print(f"n={n}: median total {s['median_total_s']:.3f} s; named sum >= {100 * s['named_sum_min']:.1f} %, "
              f"residual <= {100 * s['residual_max']:.1f} %, orient (cProfile) {100 * s['orient_share_cprofile_median']:.1f} %")
        for c, v in s["top_shares_median"].items():
            print(f"    {c:28s} {100 * v:5.1f} %")
    a = profile["astar"]
    print(f"A*: {a['n_points']} maps, median expanded/|V| = {a.get('expanded_over_V_median')}, "
          f"slope {a.get('loglog_slope')} ± {a.get('loglog_slope_se')}")
    print(f"wrote {out} and {args.fig}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
