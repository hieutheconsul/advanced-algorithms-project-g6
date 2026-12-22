#!/usr/bin/env python
"""Clarabel accuracy of the GCS relaxation on the E2 CDT sizes (G4 amendment decision 10).

Usage::

    OMP_NUM_THREADS=1 .venv/bin/python scripts/check_clarabel.py              # -> results/e2/clarabel_check.json
    .venv/bin/python scripts/check_clarabel.py --seeds 0 --max-areas 100 20    # quick subset
    .venv/bin/python scripts/check_clarabel.py --kind boxes --out results/e2/clarabel_check_boxes.json

For every map (``random_nonconvex`` size 60, instance seeds ``--seeds``,
default 0-2 = tuning seeds) and every CDT setting of
``experiments/configs/e2_gcs.yaml`` (unrefined + all ``max_area`` values,
read from the config; ``--kind boxes``: all ``n_cells`` values, the JSON key
stays ``max_area``) the relaxation is solved with each **variant**:

==================  ==========================================================
``before``          Clarabel defaults (static regularisation 1e-8), map frame
``normalize``       unit-frame coordinates (``normalize=True``), default reg.
``static_reg``      ``static_regularization_constant = 1e-7`` (ADOPTED:
                    :func:`gcsplan.gcs.solvers.clarabel_opts` default)
``normalize+reg``   both
==================  ==========================================================

and checked against

* ``L*`` (visibility-graph oracle): on an exact partition (CDT) a valid
  relaxation value satisfies ``LB <= L*``; on maps where the relaxation is
  tight a solver error shows up as ``LB > L*``. ``lb_excess = (LB - L*) / L*``
  is reported per run. (Boxes do not cover the free space, so their GCS
  optimum, and the LB, may exceed ``L*``: for ``--kind boxes`` only the
  comparison with ``tight`` is meaningful.) Disconnected box grids are listed
  with ``disconnected: true`` and no runs;
* ``tight``: the adopted settings at tolerance 1e-10 (all maps);
* ``scip``: the relaxation solved by SCIP (an independent algorithm, feasibility
  tolerance ~1e-6) on maps with at most ``--scip-max-regions`` regions.

Tolerances are 1e-8 (``clarabel_opts``) in every variant, one thread. Output:
one JSON with the per-run rows, status counts per variant (overall and per
``max_area``), the worst ``lb_excess`` per variant, the env block and git hash.
Timings are DEV timings.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
import warnings
from collections import Counter
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
for _p in (str(ROOT), str(ROOT / "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

VARIANTS: dict[str, dict[str, Any]] = {
    "before": {"normalize": False, "static_reg": None},
    "normalize": {"normalize": True, "static_reg": None},
    "static_reg": {"normalize": False, "static_reg": 1e-7},
    "normalize+reg": {"normalize": True, "static_reg": 1e-7},
}
ADOPTED = "static_reg"


def _git_hash() -> str | None:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


KNOB = {"cdt": "max_area", "boxes": "n_cells"}


def config_settings(config: Path, kind: str = "cdt") -> list[float | None]:
    """Values of the size knob (``max_area`` for CDT, ``n_cells`` for boxes) of every ``gcs``
    method of ``kind`` in the E2 config (``None`` = builder default, e.g. unrefined CDT)."""
    import yaml

    cfg = yaml.safe_load(config.read_text())
    out: list[float | None] = []
    for m in cfg["methods"]:
        p = m.get("params", {})
        if m["name"] == "gcs" and p.get("kind") == kind:
            a = (p.get("decomp_kw") or {}).get(KNOB[kind])
            if a not in out:
                out.append(a)
    return out


def _solve(g: Any, normalize: bool, opts: dict[str, Any], solver: str = "CLARABEL") -> dict[str, Any]:
    from gcsplan.gcs.relaxation import solve_relaxation

    t0 = time.perf_counter()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # "Solution may be inaccurate": we record the status instead
        r = solve_relaxation(g, solver=solver, solver_opts=opts, normalize=normalize)
    return {"status": r.status, "LB": r.LB if math.isfinite(r.LB) else None, "solve_time_s": r.solve_time_s,
            "wall_time_s": time.perf_counter() - t0, "reason": r.reason}


def check(seeds: list[int], areas: list[float | None], variants: list[str], scip_max_regions: int,
          tight: bool = True, kind: str = "cdt") -> dict[str, Any]:
    from gcsplan.decomp import decompose
    from gcsplan.experiments.common import build_instance
    from gcsplan.gcs.graph import attach, build_region_graph
    from gcsplan.gcs.solvers import clarabel_opts
    from gcsplan.visgraph.oracle import optimal_length

    rows: list[dict[str, Any]] = []
    for seed in seeds:
        spec = {"family": "random_nonconvex", "size": 60, "seed": seed}
        inst = build_instance(spec)
        L = float(optimal_length(inst)[0])
        for area in areas:
            dec = decompose(inst, kind=kind, **({} if area is None else {KNOB[kind]: area}))
            g = attach(build_region_graph(dec), inst.start, inst.goal)
            if not g.reachable():
                rows.append({"instance": spec, "kind": kind, "max_area": area, "n_regions": g.n_regions,
                             "L_star": L, "runs": {}, "disconnected": True})
                continue
            row: dict[str, Any] = {"instance": spec, "kind": kind, "max_area": area, "n_regions": g.n_regions,
                                   "n_edges": g.n_edges, "L_star": L, "runs": {}}
            for v in variants:
                cfg = VARIANTS[v]
                row["runs"][v] = _solve(g, cfg["normalize"], clarabel_opts(static_reg=cfg["static_reg"]))
            if tight:
                row["runs"]["tight"] = _solve(g, False, clarabel_opts(1e-10))
            if g.n_regions <= scip_max_regions:
                row["runs"]["scip"] = _solve(g, False, {"scip_params": {"limits/time": 300.0, "lp/threads": 1,
                                                                        "parallel/maxnthreads": 1}}, solver="SCIP")
            for r in row["runs"].values():
                r["lb_excess"] = None if r["LB"] is None else (r["LB"] - L) / L
            rows.append(row)
            print(f"[check_clarabel] seed {seed} {kind} {KNOB[kind]} {area}: {g.n_regions} regions | "
                  + " | ".join(f"{k} {r['status']} {r['LB'] if r['LB'] is None else round(r['LB'], 9)}"
                               for k, r in row["runs"].items()), file=sys.stderr, flush=True)
    return {"rows": rows, "summary": summarize(rows)}


def summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
    names = sorted({k for r in rows for k in r["runs"]})
    out: dict[str, Any] = {}
    for k in names:
        runs = [(r, r["runs"][k]) for r in rows if k in r["runs"]]
        exc = [x["lb_excess"] for _, x in runs if x["lb_excess"] is not None]
        per_area: dict[str, dict[str, int]] = {}
        for r, x in runs:
            per_area.setdefault(str(r["max_area"]), Counter())[x["status"]] += 1
        ref = [(x["LB"], r["runs"]["tight"]["LB"]) for r, x in runs
               if "tight" in r["runs"] and x["LB"] is not None and r["runs"]["tight"]["LB"] is not None
               and r["runs"]["tight"]["status"] == "optimal"]
        out[k] = {
            "n": len(runs),
            "status_counts": dict(Counter(x["status"] for _, x in runs)),
            "status_by_max_area": {a: dict(c) for a, c in per_area.items()},
            "max_lb_excess": max(exc) if exc else None,
            "n_lb_above_Lstar_1e-9": sum(e > 1e-9 for e in exc),
            "n_lb_above_Lstar_1e-7": sum(e > 1e-7 for e in exc),
            "max_rel_diff_vs_tight": max((abs(a - b) / abs(b) for a, b in ref), default=None),
            "total_solve_time_s": sum(x["solve_time_s"] for _, x in runs),
        }
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--config", default=str(ROOT / "experiments" / "configs" / "e2_gcs.yaml"))
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--kind", choices=list(KNOB), default="cdt")
    ap.add_argument("--max-areas", type=float, nargs="+", default=None,
                    help="subset of knob values (max_area / n_cells; default: all settings of --kind in the "
                         "config, incl. the unrefined CDT)")
    ap.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=list(VARIANTS))
    ap.add_argument("--scip-max-regions", type=int, default=120)
    ap.add_argument("--no-tight", action="store_true", help="skip the tolerance-1e-10 reference")
    ap.add_argument("--out", default=str(ROOT / "results" / "e2" / "clarabel_check.json"))
    args = ap.parse_args(argv)
    if any(s >= 1000 for s in args.seeds):
        ap.error("reporting seeds (>= 1000) must not be used before E1 (Global rule 3)")
    areas = (config_settings(Path(args.config), args.kind) if args.max_areas is None
             else [int(a) if args.kind == "boxes" else a for a in args.max_areas])
    from gcsplan.envinfo import collect
    from gcsplan.gcs.solvers import CLARABEL_STATIC_REG, CLARABEL_TOL, clarabel_opts, solver_version

    res = check(args.seeds, areas, args.variants, args.scip_max_regions, tight=not args.no_tight, kind=args.kind)
    out = {
        "generated_by": "scripts/check_clarabel.py", "git": _git_hash(), "timing": "DEV",
        "config": str(Path(args.config).relative_to(ROOT)) if Path(args.config).is_relative_to(ROOT) else args.config,
        "kind": args.kind, "knob": KNOB[args.kind], "seeds": args.seeds, "max_areas": areas, "adopted": ADOPTED,
        "variants": {k: {**VARIANTS[k], "solver_options": clarabel_opts(static_reg=VARIANTS[k]["static_reg"])}
                     for k in args.variants},
        "references": {"tight": clarabel_opts(1e-10), "scip": {"max_regions": args.scip_max_regions}},
        "constraints_on": {"edge_intersection": True, "degree_cap": True, "cycle_cuts": True,
                           "two_cycle_cut": False},
        "clarabel": {"version": solver_version("CLARABEL"), "tol": CLARABEL_TOL, "static_reg": CLARABEL_STATIC_REG},
        **res, "env": collect(),
    }
    p = Path(args.out)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(out, indent=1, default=str) + "\n")
    print(f"[check_clarabel] wrote {p}", file=sys.stderr)
    for k, s in out["summary"].items():
        print(f"  {k:14s} {s['status_counts']}  max (LB-L*)/L* = {s['max_lb_excess']}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
