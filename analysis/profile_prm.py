#!/usr/bin/env python
"""E3 for PRM* (W5-C6, Plan W5-C#6): cProfile time shares per pipeline stage.

Usage::

    OMP_NUM_THREADS=1 .venv/bin/python analysis/profile_prm.py            # -> results/e3/prm_profile.json
    .venv/bin/python analysis/plots.py e3_prm results/e3/prm_profile.json  # -> report/figures/e3_prm.pdf

Representative runs: fixed-size PRM* (radius mode, gamma = 1.1 gamma*), n = 2^12, on three maps
(random non-convex 100 vertices, random convex 100 vertices, maze 10x10; instance seed 0 = tuning
seed), 3 method seeds each (tuning seeds 0-2). Each run is profiled with ``cProfile``; the
profiles of one map are summed, and stage times are read from inclusive (cumulative) times of
the functions that implement each stage (``STAGES`` below). Stages do not nest, so the shares
add up; the rest of ``prm_star``'s time is reported as the residual.

cProfile adds a fixed cost per Python function call, which inflates stages made of many small
Python calls (the kernel segment checks, the union-find) relative to C-level stages (kd-tree,
shapely). The JSON therefore also records the un-profiled wall time of the same runs
(``wall_s_unprofiled``) next to the profiled total, so the distortion is visible.
Timings are DEV timings (shared CPU), not official-machine numbers.
"""

from __future__ import annotations

import argparse
import cProfile
import json
import pstats
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gcsplan.instances import generate  # noqa: E402
from gcsplan.prm import prm_star  # noqa: E402

MAPS = (
    ("random non-convex (100 v)", "random_nonconvex", 100, 0),
    ("random convex (100 v)", "random_convex", 100, 0),
    ("maze 10x10", "maze", 10, 0),
)

#: stage -> list of (file suffix, function name); inclusive time of each listed function is
#: summed. The STRtree and kernel entries are called only from ``_free_pairs`` in PRM*.
STAGES: dict[str, list[tuple[str, str]]] = {
    "sampling (rejection)": [("prm/prmstar.py", "take")],
    "kd-tree queries": [("prm/prmstar.py", "_candidate_pairs")],
    "STRtree prefilter": [("shapely/creation.py", "box"), ("shapely/strtree.py", "query")],
    "kernel segment checks": [("geometry/visibility.py", "_segment_free_xy")],
    "edge loop bookkeeping": [],  # _free_pairs minus the two above (lists, sort, per-pair setup)
    "adjacency build": [],        # _build self time (adjacency lists, kept edges)
    "union-find": [("prm/unionfind.py", "union"), ("prm/unionfind.py", "connected")],
    "A* search": [("visgraph/astar.py", "astar")],
    "setup (free area, obstacles)": [("prm/prmstar.py", "free_area"), ("prm/prmstar.py", "__init__")],
}
RESIDUAL = "other (residual)"


def _ct(st: dict, suffix: str, name: str) -> float:
    return sum(v[3] for (f, _l, n), v in st.items() if n == name and f.replace("\\", "/").endswith(suffix))


def _tt(st: dict, suffix: str, name: str) -> float:
    return sum(v[2] for (f, _l, n), v in st.items() if n == name and f.replace("\\", "/").endswith(suffix))


def stage_times(st: dict) -> tuple[dict[str, float], float]:
    """``({stage: seconds}, total)`` from a ``pstats.Stats.stats`` dict (see ``STAGES``)."""
    total = _ct(st, "prm/prmstar.py", "prm_star")
    out = {k: sum(_ct(st, f, n) for f, n in v) for k, v in STAGES.items()}
    # __init__ in prmstar.py: _Obstacles (STRtree build) and _FreeSampler (obstacle union); both setup.
    free_pairs = _ct(st, "prm/prmstar.py", "_free_pairs")
    out["edge loop bookkeeping"] = max(
        0.0, free_pairs - out["STRtree prefilter"] - out["kernel segment checks"])
    out["adjacency build"] = _tt(st, "prm/prmstar.py", "_build")
    return out, total


def _git_hash() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except Exception:
        return "unknown"


def profile_map(family: str, size: int, inst_seed: int, n: int, seeds: list[int]) -> dict:
    inst = generate(family, size, inst_seed)
    wall = []
    for s in seeds:  # un-profiled reference timing (after one warm-up)
        prm_star(inst, n, np.random.default_rng(s))
    for s in seeds:
        t = time.perf_counter()
        prm_star(inst, n, np.random.default_rng(s))
        wall.append(time.perf_counter() - t)
    acc = None
    checks = []
    for s in seeds:
        pr = cProfile.Profile()
        pr.enable()
        r = prm_star(inst, n, np.random.default_rng(s))
        pr.disable()
        checks.append(r.stats["collision_checks"])
        ps = pstats.Stats(pr)
        if acc is None:
            acc = ps
        else:
            acc.add(ps)
    times, total = stage_times(acc.stats)
    shares = {k: v / total for k, v in times.items()}
    named = sum(shares.values())
    shares[RESIDUAL] = max(0.0, 1.0 - named)
    return {"family": family, "size": size, "instance_seed": inst_seed, "method_seeds": seeds,
            "stage_time_s": {k: round(v, 6) for k, v in times.items()},
            "profiled_total_s": round(total, 6),
            "wall_s_unprofiled": round(float(np.sum(wall)), 6),
            "collision_checks_mean": float(np.mean(checks)),
            "shares": {k: round(v, 5) for k, v in shares.items()},
            "named_share": round(named, 5)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--n", type=int, default=2**12)
    ap.add_argument("--seeds", type=int, default=3, help="method seeds 0..k-1 per map")
    ap.add_argument("--out", default=str(ROOT / "results" / "e3" / "prm_profile.json"))
    args = ap.parse_args(argv)
    runs = []
    for label, fam, size, iseed in MAPS:
        r = profile_map(fam, size, iseed, args.n, list(range(args.seeds)))
        r["label"] = label
        runs.append(r)
        print(f"{label}: named {100 * r['named_share']:.1f}%  "
              + ", ".join(f"{k} {100 * v:.1f}%" for k, v in r["shares"].items()))
    payload = {
        "_note": f"AUTO-GENERATED by analysis/profile_prm.py @ {_git_hash()}: do not edit. DEV timings "
                 "(shared CPU, cProfile overhead inflates many-small-call Python stages).",
        "n_samples": args.n, "mode": "radius", "gamma_factor": 1.1,
        "stages": list(STAGES) + [RESIDUAL],
        "stage_functions": {k: [f"{f}:{n}" for f, n in v] for k, v in STAGES.items()},
        "runs": runs,
    }
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
