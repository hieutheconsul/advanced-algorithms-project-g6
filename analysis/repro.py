#!/usr/bin/env python
"""Paper reproduction (W5-B4, W5-B5, W5-B6, W5-C7): maze tightness, Euclidean
relaxation tightness, and FPP-style time vs #boxes.

Usage (from the repo root)::

    .venv/bin/python analysis/repro.py run experiments/configs/repro_maze.yaml
    .venv/bin/python analysis/repro.py run experiments/configs/repro_tightness.yaml
    .venv/bin/python analysis/repro.py run experiments/configs/repro_scaling.yaml
    .venv/bin/python analysis/repro.py figure    # -> report/figures/repro_scaling.pdf
    .venv/bin/python analysis/repro.py table     # -> report/tables/repro.tex (+ results/repro/summary.json)

``run`` is the experiment runner (:mod:`gcsplan.experiments.runner`: one fresh
subprocess per run, env block + git hash on every row, timeouts kept as
censored rows, resume) with the repo root put on ``PYTHONPATH`` so the child
processes can import this module as the plugin ``analysis.repro``. Extra
arguments after the config are passed to the runner (``--dry-run``,
``--timeout``, ``--no-resume`` ...).

Importing this module (the plugin) registers:

* the instance family ``maze_loops`` (paper-style maze, see :func:`maze_loops`);
* the method ``repro_tightness`` (relaxation with and without the two-cycle
  rows vs the MICP on one region graph);
* the method ``repro_box_scaling`` (box cover -> GCS relaxation and FPP-lite,
  both timed on the same cover).

The maze experiment uses the existing ``gcs`` (``rounding: random``, N = 10,
M = 100 as in the paper) and ``vg_sweep`` (``L*``) methods.

Gap definitions (each as in the paper it reproduces):

* maze (Marcucci et al. 2023, Sec. 4.2): ``δ_relax = (UB − LB)/LB`` and
  ``δ_opt = (UB − L*)/L*``, with ``L*`` the exact optimum of the *free space*
  (visibility graph), not of the cover;
* tightness (Marcucci et al. 2024, Sec. 9.2): ``δ = (OPT − LB)/OPT``, the gap
  between the MICP optimum and its relaxation normalised by the MICP cost.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

RESULTS = ROOT / "results" / "repro"
MAZE_JSONL = RESULTS / "maze.jsonl"
TIGHT_JSONL = RESULTS / "tightness.jsonl"
SCALING_JSONL = RESULTS / "scaling.jsonl"
TABLE_OUT = ROOT / "report" / "tables" / "repro.tex"
FIG_OUT = ROOT / "report" / "figures" / "repro_scaling.pdf"
SUMMARY_OUT = RESULTS / "summary.json"
SCRIPT = "analysis/repro.py"

#: A gap at or below this counts as "tight" (the MIP gap of the MICP is 1e-6).
TIGHT_TOL = 1e-6
#: Second, looser tolerance reported next to TIGHT_TOL (solver tolerances are ~1e-8 abs).
LOOSE_TOL = 1e-4
#: Scaling fit: only covers with at least this many boxes (Python overhead dominates below).
SCALING_FIT_MIN = 100

# --------------------------------------------------------------------------- #
# Paper values. Entered by hand from the arXiv versions; every one is marked
# "verify" until the owner (B) checks it against the published version.
# --------------------------------------------------------------------------- #
PAPER = {
    # Marcucci, Petersen, von Wrangel, Tedrake, Science Robotics 2023 (arXiv 2205.04422 v1),
    # Sec. 7.2 and Fig. 5: 50x50 maze, one safe set per cell (2500 regions), random DFS maze
    # with 100 random walls removed; "the convex relaxation returns a solution with binary
    # probabilities ... (δrelax = δopt = 0%)". Solved with MOSEK 9.2. VERIFY.
    "maze_delta_relax": 0.0,
    "maze_delta_opt": 0.0,
    "maze_n_regions": 2500,
    "maze_walls_removed": 100,
    # Marcucci, Umenberger, Parrilo, Tedrake, SIAM J. Optim. 2024 (arXiv 2101.11565 v5),
    # Sec. 9.2 and Fig. 5: random GCS instances (axis-aligned cubes in [0,1]^n, n = 4 nominal),
    # Euclidean length: "our relaxation is tight in almost all the instances". No median or
    # fraction is reported (only maxima, for the squared length); McCormick baseline median
    # (max) gap 29% (52%) for the Euclidean length. VERIFY.
    "tight_text": "tight in almost all instances",
    "tight_mccormick_median": 0.29,
    # Marcucci, Nobel, Tedrake, Boyd, IEEE T-RO 2024 (arXiv 2305.01072 v2), Sec. VII-B, Fig. 8,
    # Table I: 25 to 25,600 boxes; preprocessing time grows "almost linearly" ("unit slope in the
    # log-log plot"); online times grow even more slowly. No GCS times for that study. VERIFY
    # (numbers read from a text extraction of the HTML version).
    "fpp_offline_slope": 1.0,
    "fpp_n_boxes_range": (25, 25600),
}


# --------------------------------------------------------------------------- #
# Plugin part 1: the paper-style maze family
# --------------------------------------------------------------------------- #


def n_remove_default(size: int) -> int:
    """Walls to remove so that a ``size x size`` maze gets the paper's density of loops.

    A perfect ``r x r`` maze has ``(r - 1)^2`` interior walls; the paper removes
    100 walls from the 50 x 50 maze (2401 walls), so we remove
    ``round(100 (r - 1)^2 / 2401)`` (= 100 at r = 50)."""
    return int(round(PAPER["maze_walls_removed"] * (size - 1) ** 2 / 49**2))


def maze_loops(size: int, seed: int, n_remove: int | None = None, cell: float = 1.0,
               thickness: float = 0.1):
    """Paper-style maze: our perfect maze (random DFS, :func:`gcsplan.instances.maze.carve`)
    with ``n_remove`` interior walls removed at random (default :func:`n_remove_default`),
    so the free space has loops and several homotopy classes of paths.

    Differences from the paper's instance (documented, not tuned away): our walls
    are thin rectangles (``thickness``) unioned into polygons and there are no
    border walls; the paper's seed-4 maze and its random generator are not ours,
    so seed 4 here is a different maze; regions come from our decompositions,
    not one convex set per cell.
    """
    from gcsplan.geometry.types import Instance
    from gcsplan.instances import maze

    rows = cols = int(size)
    if not 0.0 < thickness < cell:
        raise ValueError("need 0 < thickness < cell")
    rng = np.random.default_rng(seed)
    passages = maze.carve(rows, cols, rng)
    walls = []
    for r in range(rows):
        for c in range(cols):
            for nb in ((r, c + 1), (r + 1, c)):
                if nb[0] < rows and nb[1] < cols and frozenset({(r, c), nb}) not in passages:
                    walls.append(((r, c), nb))
    k = n_remove_default(rows) if n_remove is None else int(n_remove)
    k = max(0, min(k, len(walls)))
    if k:
        for i in rng.choice(len(walls), size=k, replace=False).tolist():
            passages.add(frozenset(walls[i]))
    bounds = (0.0, 0.0, cols * float(cell), rows * float(cell))
    obstacles = maze.walls_to_obstacles(maze.wall_segments(rows, cols, passages, cell), thickness, bounds)
    return Instance(
        bounds=bounds,
        obstacles=tuple(obstacles),
        start=(0.5 * cell, 0.5 * cell),
        goal=((cols - 0.5) * cell, (rows - 0.5) * cell),
        family="maze_loops",
        seed=int(seed),
        params={"rows": rows, "cols": cols, "cell": float(cell), "thickness": float(thickness),
                "n_remove": k},
        name=f"maze_loops_{rows}x{cols}_r{k}_s{int(seed)}",
        meta={"feasible": True},
    )


# --------------------------------------------------------------------------- #
# Plugin part 2: methods
# --------------------------------------------------------------------------- #


def _gap(num_ref: float, lb: float, ref: float) -> float | None:
    """``(num_ref - lb) / ref``; ``None`` when not finite."""
    if not all(math.isfinite(v) for v in (num_ref, lb, ref)) or ref <= 0:
        return None
    return (num_ref - lb) / ref


def _finite(x: Any) -> float | None:
    if x is None:
        return None
    x = float(x)
    return x if math.isfinite(x) else None


def repro_tightness(instance: Any, params: dict, rng: Any) -> dict:
    """W5-B5: relaxation (two-cycle rows on and off) vs MICP on one region graph.

    ``params``: ``kind`` (decomposition), ``decomp_kw``, ``time_limit_s`` (MICP,
    default 120), ``mip_gap`` (default 1e-6). The MICP has the two-cycle rows
    (core model); its optimum does not depend on them, only the relaxation does.
    ``gap_on``/``gap_off`` = ``(OPT − LB)/OPT`` with ``OPT`` the MICP incumbent,
    set only when the MICP status is ``optimal``.
    """
    from gcsplan.decomp import decompose
    from gcsplan.gcs.graph import attach, build_region_graph
    from gcsplan.gcs.micp import solve_micp
    from gcsplan.gcs.relaxation import solve_relaxation

    allowed = {"kind", "decomp_kw", "time_limit_s", "mip_gap"}
    unknown = sorted(set(params) - allowed)
    if unknown:
        raise TypeError(f"repro_tightness: unknown params {unknown}; allowed: {sorted(allowed)}")
    kind = params.get("kind", "cdt")
    t0 = time.perf_counter()
    dec = decompose(instance, kind=kind, **(params.get("decomp_kw") or {}))
    g = attach(build_region_graph(dec), instance.start, instance.goal)
    t_dec = time.perf_counter() - t0
    on = solve_relaxation(g, cycle_cuts=True)
    off = solve_relaxation(g, cycle_cuts=False)
    mi = solve_micp(g, time_limit_s=float(params.get("time_limit_s", 120.0)),
                    mip_gap=float(params.get("mip_gap", 1e-6)))
    opt = mi.value if mi.status == "optimal" else math.nan
    return {
        "found": bool(mi.feasible),
        "length": _finite(mi.value) if mi.feasible else None,
        "kind": dec.kind,
        "n_regions": g.n_regions,
        "n_edges": g.n_edges,
        "lb_on": _finite(on.LB), "status_on": on.status,
        "lb_off": _finite(off.LB), "status_off": off.status,
        "opt": _finite(opt), "micp_value": _finite(mi.value), "micp_bound": _finite(mi.bound),
        "micp_status": mi.status, "micp_solver": mi.solver, "micp_solver_version": mi.solver_version,
        "micp_rel_gap": _finite(mi.rel_gap),
        "gap_on": _gap(opt, on.LB, opt), "gap_off": _gap(opt, off.LB, opt),
        "decomp_graph_time_s": t_dec,
        "relax_on_time_s": on.build_time_s + on.compile_time_s + on.solve_time_s,
        "relax_on_solve_time_s": on.solve_time_s,
        "relax_off_time_s": off.build_time_s + off.compile_time_s + off.solve_time_s,
        "relax_off_solve_time_s": off.solve_time_s,
        "micp_time_s": mi.build_time_s + mi.compile_time_s + mi.solve_time_s,
        "micp_solve_time_s": mi.solve_time_s,
        "offline_time_s": t_dec,
        "online_time_s": None,
    }


def repro_box_scaling(instance: Any, params: dict, rng: Any) -> dict:
    """W5-B6/W5-C7: box cover, then the GCS relaxation and FPP-lite on the same cover.

    ``params``: ``cells_per_unit`` (grid cells per unit length; ``n_cells =
    round(cells_per_unit * width)``, default 3: on a unit-cell maze with walls
    of thickness 0.1 the middle third of every corridor is free), ``mode``
    (box merge mode, default ``"maximal"``), ``max_iter`` (FPP-lite).
    Times: ``decomp_time_s`` (box cover), relaxation ``relax_build_time_s`` /
    ``relax_compile_time_s`` / ``relax_solve_time_s`` and ``relax_time_s`` (their
    sum), FPP-lite ``fpp_offline_time_s`` (line graph) and
    ``fpp_online_time_s`` (Dijkstra + restriction SOCPs).
    """
    from gcsplan.decomp import decompose
    from gcsplan.gcs.fpp_lite import fpp_lite, build_line_graph
    from gcsplan.gcs.graph import attach, build_region_graph
    from gcsplan.gcs.relaxation import solve_relaxation

    allowed = {"cells_per_unit", "mode", "max_iter"}
    unknown = sorted(set(params) - allowed)
    if unknown:
        raise TypeError(f"repro_box_scaling: unknown params {unknown}; allowed: {sorted(allowed)}")
    xmin, _, xmax, _ = instance.bounds
    n_cells = max(1, int(round(float(params.get("cells_per_unit", 3)) * (xmax - xmin))))
    t0 = time.perf_counter()
    dec = decompose(instance, kind="boxes", n_cells=n_cells, mode=params.get("mode", "maximal"))
    t_dec = time.perf_counter() - t0
    rg = build_region_graph(dec)
    g = attach(rg, instance.start, instance.goal)
    rel = solve_relaxation(g)
    lg = build_line_graph(g)
    fp = fpp_lite(g, line_graph=lg, max_iter=int(params.get("max_iter", 10)))
    relax_t = rel.build_time_s + rel.compile_time_s + rel.solve_time_s
    return {
        "found": fp.status == "found",
        "length": _finite(fp.length),
        "n_boxes": dec.n_regions,
        "n_cells": n_cells,
        "n_edges": g.n_edges,
        "n_line_nodes": int(len(lg.pairs)),
        "lb": _finite(rel.LB), "relax_status": rel.status,
        "fpp_length": _finite(fp.length), "fpp_status": fp.status, "fpp_iter": fp.n_iter,
        "decomp_time_s": t_dec,
        "graph_build_time_s": rg.stats["graph_build_time_s"],
        "relax_build_time_s": rel.build_time_s,
        "relax_compile_time_s": rel.compile_time_s,
        "relax_solve_time_s": rel.solve_time_s,
        "relax_time_s": relax_t,
        "fpp_offline_time_s": fp.offline_time_s,
        "fpp_online_time_s": fp.online_time_s,
        "fpp_socp_time_s": fp.socp_time_s,
        "fpp_dijkstra_time_s": fp.dijkstra_time_s,
        "offline_time_s": t_dec + rg.stats["graph_build_time_s"],
        "online_time_s": relax_t,
    }


def register() -> None:
    """Register the ``maze_loops`` family and the ``repro_*`` methods (idempotent).

    Called on import (the runner imports this module as the plugin
    ``analysis.repro`` in the parent and in every child). It adds an entry to
    :data:`gcsplan.instances.FAMILIES`; tests remove it again afterwards."""
    from gcsplan.instances import FAMILIES
    from gcsplan.methods import register_method

    FAMILIES.setdefault("maze_loops", maze_loops)
    register_method("repro_tightness")(repro_tightness)
    register_method("repro_box_scaling")(repro_box_scaling)


if __name__ != "__main__":  # imported as the plugin ``analysis.repro`` (or by tests)
    register()


# --------------------------------------------------------------------------- #
# Analysis
# --------------------------------------------------------------------------- #


def load_rows(path: str | Path) -> list[dict]:
    """JSONL rows (last row per ``run_id``); missing file -> ``[]``."""
    p = Path(path)
    if not p.exists():
        return []
    by_id: dict[Any, dict] = {}
    with open(p, encoding="utf-8") as fh:
        for i, line in enumerate(fh):
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            by_id[row.get("run_id", i)] = row
    return list(by_id.values())


def _vals(xs: Iterable[Any]) -> list[float]:
    return [float(x) for x in xs if x is not None and math.isfinite(float(x))]


def med_iqr(xs: Iterable[Any]) -> tuple[float, float, float] | None:
    v = _vals(xs)
    if not v:
        return None
    q1, m, q3 = np.percentile(v, [25.0, 50.0, 75.0])
    return float(m), float(q1), float(q3)


def cover_label(row: dict) -> str:
    """``cdt``, ``hm``, ``trapezoid``, ``boxes/3`` (boxes with ``n_cells / width = 3``)."""
    p = row.get("params") or {}
    kind = p.get("kind", "cdt")
    if kind == "boxes":
        n = (p.get("decomp_kw") or {}).get("n_cells")
        size = row.get("size") or 1
        return f"boxes/{round(n / size)}" if n else "boxes"
    return kind


COVER_ORDER = ("cdt", "hm", "trapezoid", "boxes/3", "boxes/10")
COVER_TEX = {"cdt": "CDT", "hm": "HM", "trapezoid": "Trapezoid", "boxes/3": "Boxes ($h=1/3$)",
             "boxes/10": "Boxes ($h=1/10$)"}
FAMILY_TEX = {"maze_loops": "paper-style (100 walls removed)", "maze": "perfect (ours, a tree)"}


def maze_records(rows: list[dict]) -> list[dict]:
    """One record per (family, instance seed, cover) with δ_relax, δ_opt, #regions, times."""
    lstar: dict[str, float] = {}
    for r in rows:
        if r.get("method") == "vg_sweep" and r.get("status") == "ok" and (r.get("metrics") or {}).get("found"):
            lstar[r["instance_hash"]] = float(r["metrics"]["length"])
    out = []
    for r in rows:
        if r.get("method") != "gcs":
            continue
        m = r.get("metrics") or {}
        ok = r.get("status") == "ok" and bool(m.get("feasible"))
        ls = lstar.get(r.get("instance_hash"))
        ub = m.get("length") if ok else None
        out.append({
            "family": r.get("family"), "size": r.get("size"), "seed": r.get("instance_seed"),
            "cover": cover_label(r), "status": r.get("status"), "gcs_status": m.get("status"),
            "ok": ok, "LB": m.get("lb"), "UB": ub, "L_star": ls,
            "delta_relax": m.get("gap_relax") if ok else None,
            "delta_opt": (ub - ls) / ls if ok and ls else None,
            "n_regions": m.get("n_regions"),
            "relax_time_s": sum(float(m.get(k) or 0.0) for k in
                                ("model_build_time_s", "compile_time_s", "solve_time_s")) if ok else None,
            "rounding_time_s": m.get("restriction_time_s") if ok else None,
            "decomp_time_s": m.get("decomp_time_s"),
            "vg_time_s": None,
        })
    return out


def maze_summary(rows: list[dict]) -> dict:
    recs = maze_records(rows)
    vg_t = [((r.get("metrics") or {}).get("method_wall_s")) for r in rows
            if r.get("method") == "vg_sweep" and r.get("status") == "ok"]
    out: dict[str, Any] = {"vg_sweep_time_s": med_iqr(vg_t), "groups": []}
    groups: dict[tuple, list[dict]] = defaultdict(list)
    for rec in recs:
        groups[(rec["family"], rec["cover"])].append(rec)
    fam_order = ("maze_loops", "maze")
    for (fam, cov), rs in sorted(groups.items(), key=lambda kv: (
            fam_order.index(kv[0][0]) if kv[0][0] in fam_order else 9,
            COVER_ORDER.index(kv[0][1]) if kv[0][1] in COVER_ORDER else 9)):
        dr = _vals(x["delta_relax"] for x in rs)
        do = _vals(x["delta_opt"] for x in rs)
        out["groups"].append({
            "family": fam, "cover": cov, "n": len(rs), "n_ok": sum(x["ok"] for x in rs),
            "seeds": sorted(x["seed"] for x in rs),
            "delta_relax_median": float(np.median(dr)) if dr else None,
            "delta_relax_max": max(dr) if dr else None,
            "delta_relax_min": min(dr) if dr else None,
            "n_tight": sum(d <= TIGHT_TOL for d in dr),
            "delta_opt_median": float(np.median(do)) if do else None,
            "delta_opt_max": max(do) if do else None,
            "n_regions_median": med_iqr(x["n_regions"] for x in rs),
            "relax_time_s": med_iqr(x["relax_time_s"] for x in rs),
            "rounding_time_s": med_iqr(x["rounding_time_s"] for x in rs),
            "seed4": next(({k: x[k] for k in ("delta_relax", "delta_opt", "n_regions", "LB", "UB", "L_star")}
                           for x in rs if x["seed"] == 4), None),
        })
    return out


def tightness_records(rows: list[dict]) -> list[dict]:
    out = []
    for r in rows:
        if r.get("method") != "repro_tightness":
            continue
        m = r.get("metrics") or {}
        out.append({
            "family": r.get("family"), "size": r.get("size"), "seed": r.get("instance_seed"),
            "kind": (r.get("params") or {}).get("kind", "cdt"), "status": r.get("status"),
            "micp_status": m.get("micp_status"), "n_regions": m.get("n_regions"),
            "gap_on": m.get("gap_on"), "gap_off": m.get("gap_off"),
            "micp_time_s": m.get("micp_time_s"), "relax_on_time_s": m.get("relax_on_time_s"),
        })
    return out


def _gap_stats(gaps: list[float], n_total: int) -> dict:
    g = _vals(gaps)
    mi = med_iqr(g)
    return {
        "n": len(g), "n_total": n_total,
        "median": mi[0] if mi else None, "q1": mi[1] if mi else None, "q3": mi[2] if mi else None,
        "max": max(g) if g else None, "mean": float(np.mean(g)) if g else None,
        "frac_tight": (sum(x <= TIGHT_TOL for x in g) / len(g)) if g else None,
        "frac_loose": (sum(x <= LOOSE_TOL for x in g) / len(g)) if g else None,
        "n_negative": sum(x < -TIGHT_TOL for x in g),
    }


def tightness_summary(rows: list[dict]) -> dict:
    recs = tightness_records(rows)
    ok = [x for x in recs if x["status"] == "ok" and x["micp_status"] == "optimal"]
    out: dict[str, Any] = {
        "n_graphs": len(recs), "n_censored": len(recs) - len(ok),
        "censored": [{k: x[k] for k in ("family", "size", "seed", "kind", "status", "micp_status")}
                     for x in recs if x not in ok],
        "n_regions": med_iqr(x["n_regions"] for x in ok),
        "micp_time_s": med_iqr(x["micp_time_s"] for x in ok),
        "relax_time_s": med_iqr(x["relax_on_time_s"] for x in ok),
        "families": sorted({x["family"] for x in recs}), "sizes": sorted({x["size"] for x in recs}),
        "by": {},
    }
    for label, sel in (("all", lambda x: True), ("cdt", lambda x: x["kind"] == "cdt"),
                       ("hm", lambda x: x["kind"] == "hm")):
        sub = [x for x in ok if sel(x)]
        tot = sum(1 for x in recs if sel(x))
        out["by"][label] = {"on": _gap_stats([x["gap_on"] for x in sub], tot),
                            "off": _gap_stats([x["gap_off"] for x in sub], tot)}
    return out


SCALING_CURVES = (
    ("relax_time_s", "GCS relaxation (build+compile+solve)"),
    ("relax_solve_time_s", "GCS relaxation (solver only)"),
    ("fpp_online_time_s", "FPP-lite online (Dijkstra + SOCP)"),
    ("fpp_offline_time_s", "FPP-lite offline (line graph)"),
)


def scaling_points(rows: list[dict]) -> dict[str, list[tuple[float, float, bool]]]:
    """Per curve: ``(n_boxes, median time over repeats, censored)`` per map.

    A map whose repeats did not all finish is censored at the timeout (no
    ``n_boxes`` known then, so it cannot be placed and is listed separately).
    """
    by_map: dict[tuple, list[dict]] = defaultdict(list)
    for r in rows:
        if r.get("method") == "repro_box_scaling":
            by_map[(r.get("family"), r.get("size"), r.get("instance_seed"))].append(r)
    pts: dict[str, list[tuple[float, float, bool]]] = {k: [] for k, _ in SCALING_CURVES}
    for _, rs in sorted(by_map.items(), key=lambda kv: tuple(str(v) for v in kv[0])):
        oks = [r for r in rs if r.get("status") == "ok"]
        if not oks:
            continue
        nb = float(oks[0]["metrics"]["n_boxes"])
        for key, _ in SCALING_CURVES:
            vals = _vals((r["metrics"] or {}).get(key) for r in oks)
            if vals:
                pts[key].append((nb, float(np.median(vals)), len(oks) < len(rs)))
    return pts


def scaling_fits(rows: list[dict], fit_min: float = SCALING_FIT_MIN) -> dict:
    from scipy.stats import linregress

    out: dict[str, Any] = {"fit_min_boxes": fit_min}
    for key, _ in SCALING_CURVES:
        p = [(x, y) for x, y, c in scaling_points(rows)[key] if not c and x >= fit_min and y > 0]
        if len(p) < 3:
            out[key] = None
            continue
        lx, ly = np.log10([q[0] for q in p]), np.log10([q[1] for q in p])
        lr = linregress(lx, ly)
        out[key] = {"slope": float(lr.slope), "se": float(lr.stderr), "n_points": len(p),
                    "fit_range": [float(min(q[0] for q in p)), float(max(q[0] for q in p))],
                    "r2": float(lr.rvalue**2)}
    sc = [r for r in rows if r.get("method") == "repro_box_scaling"]
    oks = [r["metrics"] for r in sc if r.get("status") == "ok"]
    out["n_boxes_range"] = [min(m["n_boxes"] for m in oks), max(m["n_boxes"] for m in oks)] if oks else None
    out["n_runs"], out["n_censored"] = len(sc), len(sc) - len(oks)
    ratio = [m["fpp_length"] / m["lb"] - 1 for m in oks if m.get("fpp_length") and m.get("lb")]
    out["fpp_gap_vs_lb"] = med_iqr(ratio)
    return out


# --------------------------------------------------------------------------- #
# Table / figure
# --------------------------------------------------------------------------- #


def git_hash() -> str:
    from analysis.plots import git_hash as _gh

    return _gh()


def _pct(x: float | None, nd: int = 2) -> str:
    if x is None or not math.isfinite(x):
        return "--"
    if abs(x) < 0.5 * 10 ** (-nd - 2):
        x = 0.0  # print solver noise (e.g. -5e-9) as 0.00
    return f"{100 * x:.{nd}f}\\%"


def _pct_mi(s: dict) -> str:
    if s.get("median") is None:
        return "--"
    return f"{_pct(s['median'])} [{_pct(s['q1'])}, {_pct(s['q3'])}]"


def _frac(s: dict) -> str:
    if s.get("frac_tight") is None:
        return "--"
    return f"{round(100 * s['frac_tight'])}\\% ({round(s['frac_tight'] * s['n'])}/{s['n']})"


def render_table(maze: dict, tight: dict, scal: dict, ghash: str) -> str:
    L = [f"% AUTO-GENERATED by {SCRIPT} @ {ghash}: do not edit",
         "% Sources: results/repro/{maze,tightness,scaling}.jsonl. Paper values: constants in",
         "% analysis/repro.py (PAPER), entered from the arXiv versions -- VERIFY before submission.",
         "\\begin{table}[t]", "\\centering",
         "\\caption{Reproduction of the papers' headline numbers. Maze: $\\delta_{\\mathrm{relax}}=(\\mathrm{UB}-\\mathrm{LB})/\\mathrm{LB}$ "
         "and $\\delta_{\\mathrm{opt}}=(\\mathrm{UB}-L^*)/L^*$ \\cite[Sec.~4.2]{marcucci2023motion}, median [min, max] over the maze seeds, "
         "randomised rounding $N=10$, $M=100$. Tightness: $\\delta=(\\mathrm{OPT}-\\mathrm{LB})/\\mathrm{OPT}$ "
         "\\cite[Sec.~9.2]{marcucci2024shortest}, median [IQR] over random region graphs, MICP by SCIP (gap $10^{-6}$). "
         "Scaling: log--log slope $\\pm$ SE of time vs.\\ number of boxes. Paper values are marked \\emph{verify}.}",
         "\\label{tab:repro}", "\\footnotesize",
         "\\begin{tabular}{@{}llll@{}}", "\\toprule",
         "Quantity & Setting & Ours & Paper \\\\", "\\midrule"]
    # maze rows
    L.append("\\multicolumn{4}{@{}l}{\\emph{Maze $50\\times50$ (Science Robotics 2023, Sec.~7.2)}} \\\\")
    for g in maze["groups"]:
        if g["delta_relax_median"] is None and not g["n"]:
            continue
        n_reg = g["n_regions_median"][0] if g["n_regions_median"] else None
        setting = f"{FAMILY_TEX.get(g['family'], g['family'])}, {COVER_TEX.get(g['cover'], g['cover'])}"
        setting += f", {int(n_reg)} regions" if n_reg else ""
        ours = (f"{_pct(g['delta_relax_median'])} [{_pct(g['delta_relax_min'])}, {_pct(g['delta_relax_max'])}]"
                if g["delta_relax_median"] is not None else "--")
        ours += f"; $\\delta_{{\\mathrm{{opt}}}}$ {_pct(g['delta_opt_median'])}"
        if g["n_ok"] < g["n"]:
            ours += f" ({g['n_ok']}/{g['n']} ok)"
        paper = (f"{_pct(PAPER['maze_delta_relax'])} ({PAPER['maze_n_regions']} cells; verify)"
                 if g["family"] == "maze_loops" else "--")
        L.append(f"$\\delta_{{\\mathrm{{relax}}}}$ & {setting} & {ours} & {paper} \\\\")
    L.append("\\midrule")
    L.append("\\multicolumn{4}{@{}l}{\\emph{Euclidean relaxation tightness (SIAM J.\\ Optim.\\ 2024, Sec.~9.2)}} \\\\")
    by = tight.get("by", {})
    for lab, txt in (("cdt", "CDT"), ("hm", "HM"), ("all", "all")):
        if lab not in by:
            continue
        for cc, cctxt in (("on", "with"), ("off", "without")):
            s = by[lab][cc]
            paper = f"{PAPER['tight_text']} (verify)" if (lab == "all" and cc == "on") else "--"
            L.append(f"$\\delta$ median [IQR] & {txt}, {cctxt} two-cycle rows, {s['n']}/{s['n_total']} graphs "
                     f"& {_pct_mi(s)} & {paper} \\\\")
            L.append(f"share $\\delta\\le 10^{{-6}}$ & {txt}, {cctxt} two-cycle rows & {_frac(s)} & -- \\\\")
    L.append("\\midrule")
    L.append("\\multicolumn{4}{@{}l}{\\emph{Scaling vs.\\ number of boxes (FPP, T-RO 2024, Sec.~VII-B)}} \\\\")
    for key, txt in (("relax_time_s", "GCS relaxation, total"), ("relax_solve_time_s", "GCS relaxation, solver only"),
                     ("fpp_online_time_s", "FPP-lite online"), ("fpp_offline_time_s", "FPP-lite offline")):
        f = scal.get(key)
        ours = "--" if not f else f"{f['slope']:.2f} $\\pm$ {f['se']:.2f}"
        rng_txt = "" if not f else f", {int(f['fit_range'][0])}--{int(f['fit_range'][1])} boxes"
        paper = {"fpp_offline_time_s": f"$\\approx${PAPER['fpp_offline_slope']:.0f} (FPP preprocessing; verify)",
                 "fpp_online_time_s": "$<1$ (FPP online; verify)"}.get(key, "-- (not reported)")
        L.append(f"slope & {txt}{rng_txt} & {ours} & {paper} \\\\")
    L += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    return "\n".join(L) + "\n"


def make_figure(rows: list[dict], out: Path, fit_min: float = SCALING_FIT_MIN) -> dict:
    from analysis.plots import loglog_with_fit, new_figure, save_fig

    pts = scaling_points(rows)
    fig, ax = new_figure()
    fits = {}
    styles = {"relax_time_s": ("o", None), "relax_solve_time_s": ("s", None),
              "fpp_online_time_s": ("^", None), "fpp_offline_time_s": ("v", None)}
    for key, label in SCALING_CURVES:
        p = pts[key]
        if len([q for q in p if not q[2] and q[0] >= fit_min]) < 2:
            continue
        fr = loglog_with_fit(ax, [q[0] for q in p], [q[1] for q in p], censored=[q[2] for q in p],
                             fit_min=fit_min, label=label, marker=styles[key][0],
                             theory=[("linear", 1.0)] if key == "relax_time_s" else None)
        fits[key] = fr.as_dict()
    ax.set_xlabel("number of boxes")
    ax.set_ylabel("time [s]")
    ax.legend(fontsize="x-small", loc="upper left")
    save_fig(fig, out, script=SCRIPT, title="Reproduction: time vs number of boxes")
    return fits


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #


def cmd_run(config: str, extra: list[str]) -> int:
    parts = [str(ROOT), os.environ.get("PYTHONPATH", "")]
    os.environ["PYTHONPATH"] = os.pathsep.join(p for p in parts if p)
    import analysis.repro  # noqa: F401  (registers the plugin in this process)
    from gcsplan.experiments.runner import main as runner_main

    return runner_main([config, *extra])


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="run a repro_*.yaml config through the experiment runner")
    r.add_argument("config")
    t = sub.add_parser("table", help="write report/tables/repro.tex and results/repro/summary.json")
    t.add_argument("--out", default=str(TABLE_OUT))
    t.add_argument("--summary", default=str(SUMMARY_OUT))
    f = sub.add_parser("figure", help="write report/figures/repro_scaling.pdf")
    f.add_argument("--out", default=str(FIG_OUT))
    for p in (t, f):
        p.add_argument("--maze", default=str(MAZE_JSONL))
        p.add_argument("--tightness", default=str(TIGHT_JSONL))
        p.add_argument("--scaling", default=str(SCALING_JSONL))
    args, extra = ap.parse_known_args(argv)
    if args.cmd == "run":
        return cmd_run(args.config, extra)
    if extra:
        ap.error(f"unrecognised arguments: {extra}")
    if args.cmd == "figure":
        fits = make_figure(load_rows(args.scaling), Path(args.out))
        print(json.dumps(fits, indent=2))
        print(f"wrote {args.out}", file=sys.stderr)
        return 0
    maze = maze_summary(load_rows(args.maze))
    tight = tightness_summary(load_rows(args.tightness))
    scal = scaling_fits(load_rows(args.scaling))
    gh = git_hash()
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(render_table(maze, tight, scal, gh), encoding="utf-8")
    summary = {"generated_by": f"{SCRIPT} @ {gh}", "paper": PAPER, "maze": maze, "tightness": tight,
               "scaling": scal, "tight_tol": TIGHT_TOL, "loose_tol": LOOSE_TOL}
    Path(args.summary).parent.mkdir(parents=True, exist_ok=True)
    Path(args.summary).write_text(json.dumps(summary, indent=2, default=str) + "\n", encoding="utf-8")
    print(f"wrote {args.out} and {args.summary}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    from analysis.repro import main as _main  # the imported module owns the registrations

    sys.exit(_main())
