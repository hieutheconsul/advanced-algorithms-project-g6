"""Path QA for GCS and PRM* on the 30-map benchmark.

    python -m experiments.qa_gcs_prm_benchmark30             # every recorded run
    python -m experiments.qa_gcs_prm_benchmark30 --seeds 3   # quick check, prints only

The benchmark log stores path lengths but not the paths. Both methods are reproducible: GCS from its
seed, PRM* from its seed and the number of samples reached. This script therefore rebuilds the path of
each recorded run, checks that its length equals the recorded one, and validates endpoints, bounds and
collisions with the team's src/geometry.py. It does not measure time.
"""
import argparse
import gzip
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd

from gcsplan.gcs import solve_map as solve_gcs_map
from gcsplan.prm import prm_star
from gcsplan.prm.map_api import instance_from_map
from src.geometry import free_segment, length, load_map

ROOT = Path(__file__).resolve().parents[1]
LOG = ROOT / "results" / "benchmark30" / "runs.jsonl.gz"
OUT = ROOT / "results" / "benchmark30" / "path_qa.csv"
FIRST_ID = {"rect_simple": 1, "rect_cluttered": 11, "rect_narrow": 21}
REL_TOL = 1e-9


def map_file(row):
    i = FIRST_ID[row["family"]] + row["instance_seed"] - 1000
    return next((ROOT / "instances" / "benchmark30").glob(f"B{i:02d}_*.json"))


def rebuild_path(row, m):
    if row["method"] == "gcs":
        return solve_gcs_map(m, seed=row["seed"])["path"]
    p = row["params"]
    r = prm_star(instance_from_map(m), None, np.random.default_rng(row["seed"]), mode=p["mode"],
                 gamma_factor=p["gamma_factor"], budget_s=1e9, n_max=row["metrics"]["n_samples"])
    return [] if r.path is None else [[float(x), float(y)] for x, y in r.path]


def path_problem(m, path):
    """'' for a valid path, otherwise the first problem found."""
    if len(path) < 2:
        return "no_path"
    if math.dist(path[0], m["start"]) > 1e-9 or math.dist(path[-1], m["goal"]) > 1e-9:
        return "wrong_endpoints"
    for i, (a, b) in enumerate(zip(path, path[1:])):
        if not free_segment(m, a, b):  # also checks the workspace bounds
            return f"invalid_segment_{i}"
    return ""


def check(row):
    f = map_file(row)
    m = load_map(f)
    path = rebuild_path(row, m)
    recorded = row["metrics"]["length"]
    err = abs(length(path) - recorded) / recorded if path else math.inf
    return {"map": f.stem, "method": row["method"], "seed": row["seed"], "problem": path_problem(m, path),
            "reproduced": err <= REL_TOL, "length_error": err}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", type=int, help="check only the first N seeds per map; the CSV is not written")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    args = ap.parse_args()
    with gzip.open(LOG, "rt", encoding="utf-8") as fh:
        rows = [r for r in map(json.loads, fh) if r["method"] in ("gcs", "prmstar") and (r["metrics"] or {}).get("found")]
    if args.seeds:
        rows = [r for r in rows if r["seed"] < 1000 + args.seeds]
    with ProcessPoolExecutor(args.workers) as pool:
        df = pd.DataFrame(pool.map(check, rows, chunksize=4))
    df["valid"] = df.problem == ""
    bad = df[~df.valid | ~df.reproduced]
    if len(bad):
        print(bad.to_string())
    t = df.groupby(["map", "method"]).agg(runs_checked=("seed", "size"), paths_valid=("valid", "sum"),
                                          lengths_reproduced=("reproduced", "sum")).reset_index()
    print(t.groupby("method")[["runs_checked", "paths_valid", "lengths_reproduced"]].sum().to_string())
    if not args.seeds:
        t.to_csv(OUT, index=False, lineterminator="\n")
        print(f"saved {OUT.relative_to(ROOT)}")
    return int(len(bad) > 0)


if __name__ == "__main__":
    raise SystemExit(main())
