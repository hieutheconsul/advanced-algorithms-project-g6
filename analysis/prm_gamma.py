"""WP4 exploratory radius sensitivity, with fresh single-threaded children.

Run from repo root: PYTHONPATH=src:. python -m analysis.prm_gamma
The predeclared sweep is analysis/configs/prm_gamma.json.
"""
from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import math
import os
import platform
import resource
import subprocess
import sys
import time
from pathlib import Path
from statistics import median

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = ROOT / "analysis" / "configs" / "prm_gamma.json"
OUT = ROOT / "results" / "rubric"
FIGURE = ROOT / "report" / "figures" / "rubric_prm_gamma.pdf"


def read_config():
    config = json.loads(CONFIG_PATH.read_text())
    if config["gamma_factors"] != [1.0, 1.1, 1.5] or config["baseline_gamma_factor"] != 1.1:
        raise ValueError("unexpected predeclared gamma sweep")
    if config["seed_count"] != 50 or config["budget_s"] != 1.0 or config["mode"] != "radius":
        raise ValueError("unexpected paired seed or budget protocol")
    if any(name.startswith("B") for name in config["maps"]):
        raise ValueError("exploration maps must be separate from benchmark30")
    return config


def peak_rss_bytes():
    value = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return int(value if sys.platform == "darwin" else value * 1024)


def child(map_name, gamma, seed, lstar, n0, budget):
    from src.geometry import free_segment, load_map
    from gcsplan.prm.map_api import instance_from_map
    from gcsplan.prm.prmstar import prm_star

    map_data = load_map(ROOT / "instances" / f"{map_name}.json")
    t0 = time.perf_counter()
    result = prm_star(instance_from_map(map_data), n_samples=n0,
                      rng=np.random.default_rng(seed), mode="radius",
                      gamma_factor=gamma, budget_s=budget)
    wall = time.perf_counter() - t0
    path = result.path.tolist() if result.path is not None else None
    if path is not None:
        if math.dist(path[0], map_data["start"]) > 1e-8 or math.dist(path[-1], map_data["goal"]) > 1e-8:
            raise ValueError("PRM path has wrong endpoints")
        if not all(free_segment(map_data, a, b) for a, b in zip(path, path[1:])):
            raise ValueError("PRM path fails shared collision validation")
    stats = result.stats
    length = float(result.length) if path is not None else None
    row = {"status": "ok" if path is not None else "no_path",
           "success": path is not None, "path_length": length,
           "gap_to_vg_pct": 100 * (length - lstar) / lstar if length is not None else None,
           "n_samples": stats["n_samples"], "n_edges": stats["n_edges"],
           "collision_checks": stats["collision_checks"], "expanded": stats["expanded"],
           "build_time_s": stats["build_time_s"], "query_time_s": stats["query_time_s"],
           "total_time_s": stats["total_time_s"], "wall_time_s": wall,
           "peak_rss_bytes": peak_rss_bytes(), "budget_exhausted": stats["budget_exhausted"],
           "rounds": stats["rounds"]}
    print(json.dumps(row, allow_nan=False))


def ordered_gammas(values, seed, seed_start):
    k = (seed - seed_start) % len(values)
    return values[k:] + values[:k]


def exact_sign_test(differences, zero_tol=1e-12):
    """Two-sided exact sign test; positive means A > B."""
    nz = [d for d in differences if math.isfinite(d) and abs(d) > zero_tol]
    wins = sum(d > 0 for d in nz)
    losses = len(nz) - wins
    if not nz:
        return {"n_nonzero": 0, "wins": 0, "losses": 0, "p": 1.0, "effect": 0.0}
    from math import comb
    tail = sum(comb(len(nz), j) for j in range(min(wins, losses) + 1)) / 2 ** len(nz)
    return {"n_nonzero": len(nz), "wins": wins, "losses": losses,
            "p": min(1.0, 2 * tail), "effect": (wins - losses) / len(nz)}


def holm(p_values):
    """Holm adjusted p-values, in original order."""
    order = sorted(range(len(p_values)), key=lambda i: p_values[i])
    adjusted = [None] * len(p_values)
    running = 0.0
    for rank, idx in enumerate(order):
        running = max(running, min(1.0, (len(p_values) - rank) * p_values[idx]))
        adjusted[idx] = running
    return adjusted


def quartiles(values):
    finite = [float(x) for x in values if x is not None and math.isfinite(x)]
    if not finite:
        return (None, None, None)
    return tuple(float(np.percentile(finite, q)) for q in (25, 50, 75))


def summaries(rows, config):
    result = []
    for name in config["maps"]:
        for gamma in config["gamma_factors"]:
            group = [r for r in rows if r["map"] == name and r["gamma_factor"] == gamma]
            successes = [r for r in group if r["success"]]
            record = {"map": name, "gamma_factor": gamma, "runs": len(group),
                      "successes": len(successes), "timeouts": sum(r["status"] == "timeout" for r in group),
                      "errors": sum(r["status"] == "error" for r in group),
                      "success_rate": len(successes) / len(group) if group else None}
            for field in ("path_length", "gap_to_vg_pct", "n_samples", "n_edges",
                          "collision_checks", "total_time_s", "peak_rss_bytes"):
                q1, med, q3 = quartiles([r.get(field) for r in group])
                record[field + "_q1"] = q1
                record[field + "_median"] = med
                record[field + "_q3"] = q3
            result.append(record)
    return result


def comparisons(summary, config):
    result = []
    for family, field in (("map_success_rate", "success_rate"),
                          ("map_median_successful_gap_pct", "gap_to_vg_pct_median")):
        family_rows = []
        for a, b in ((1.0, 1.1), (1.5, 1.1), (1.0, 1.5)):
            deltas = []
            for name in config["maps"]:
                ra = next(r for r in summary if r["map"] == name and r["gamma_factor"] == a)
                rb = next(r for r in summary if r["map"] == name and r["gamma_factor"] == b)
                if ra[field] is not None and rb[field] is not None:
                    deltas.append(ra[field] - rb[field])
            test = exact_sign_test(deltas)
            family_rows.append({"family": family, "gamma_a": a, "gamma_b": b,
                                "n_maps": len(deltas), "median_map_delta_a_minus_b": median(deltas) if deltas else None,
                                **test})
        for row, adjusted in zip(family_rows, holm([r["p"] for r in family_rows])):
            row["p_holm"] = adjusted
        result.extend(family_rows)
    return result


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def plot(summary, config):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, len(config["maps"]), figsize=(11, 8), sharex=True)
    fields = (("success_rate", "Success rate", 100),
              ("gap_to_vg_pct_median", "Median gap to VG (%)", 1),
              ("collision_checks_median", "Median collision checks", 1))
    for col, name in enumerate(config["maps"]):
        group = [r for r in summary if r["map"] == name]
        for row_idx, (field, ylabel, factor) in enumerate(fields):
            ax = axes[row_idx, col]
            ax.plot([r["gamma_factor"] for r in group],
                    [r[field] * factor if r[field] is not None else math.nan for r in group], marker="o")
            ax.grid(alpha=0.3)
            ax.set_xticks(config["gamma_factors"])
            if col == 0:
                ax.set_ylabel(ylabel)
            if row_idx == 0:
                ax.set_title(name)
            if row_idx == 2:
                ax.set_xlabel("gamma_factor")
    fig.suptitle("Exploratory PRM* connection-radius sensitivity (50 paired seeds/map)")
    fig.tight_layout()
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE)
    plt.close(fig)


def run_parent(config):
    from src.geometry import load_map
    from src.visibility_graph import solve as solve_vg
    from gcsplan.envinfo import collect as collect_environment

    OUT.mkdir(parents=True, exist_ok=True)
    config_sha = hashlib.sha256(CONFIG_PATH.read_bytes()).hexdigest()
    source_hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
                     for name in ("src/gcsplan/prm/prmstar.py", "analysis/prm_gamma.py", "analysis/configs/prm_gamma.json")}
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    dirty = bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT, text=True).strip())
    environment = collect_environment()
    maps = {}
    for name in config["maps"]:
        path = ROOT / "instances" / f"{name}.json"
        data = load_map(path)
        reference = solve_vg(data)
        if not reference["success"]:
            raise RuntimeError(f"VG has no reference path on {name}")
        maps[name] = (path, hashlib.sha256(path.read_bytes()).hexdigest(), reference["path_length"])
    rows = []
    out_path = OUT / "prm_gamma.jsonl.gz"
    with gzip.open(out_path, "wt", encoding="utf-8") as stream:
        for name in config["maps"]:
            path, map_sha, lstar = maps[name]
            for seed in range(config["seed_start"], config["seed_start"] + config["seed_count"]):
                for gamma in ordered_gammas(config["gamma_factors"], seed, config["seed_start"]):
                    command = [sys.executable, "-m", "analysis.prm_gamma", "--child", name,
                               str(gamma), str(seed), str(lstar), str(config["n0_samples"]),
                               str(config["budget_s"])]
                    env = os.environ.copy()
                    env.update({"OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1"})
                    t0 = time.perf_counter()
                    try:
                        proc = subprocess.run(command, cwd=ROOT, env=env, text=True,
                                              capture_output=True, timeout=config["outer_timeout_s"])
                        if proc.returncode != 0:
                            outcome = {"status": "error", "success": False, "error": proc.stderr[-1000:]}
                        else:
                            outcome = json.loads(proc.stdout.strip().splitlines()[-1])
                    except subprocess.TimeoutExpired:
                        outcome = {"status": "timeout", "success": False}
                    except Exception as exc:
                        outcome = {"status": "error", "success": False, "error": repr(exc)}
                    empty_metrics = {key: None for key in ("path_length", "gap_to_vg_pct", "n_samples",
                                    "n_edges", "collision_checks", "expanded", "build_time_s",
                                    "query_time_s", "total_time_s", "wall_time_s", "peak_rss_bytes",
                                    "budget_exhausted", "rounds")}
                    row = {"map": name, "map_file": str(path.relative_to(ROOT)), "map_sha256": map_sha,
                           "gamma_factor": gamma, "seed": seed, "mode": config["mode"],
                           "budget_s": config["budget_s"], "outer_timeout_s": config["outer_timeout_s"],
                           "vg_reference_length": lstar, "parent_wall_time_s": time.perf_counter() - t0,
                           "code_commit": commit, "dirty_worktree": dirty,
                           "config_sha256": config_sha, "source_sha256": source_hashes,
                           "environment": environment, **empty_metrics, **outcome}
                    rows.append(row)
                    stream.write(json.dumps(row, sort_keys=True, allow_nan=False) + "\n")
                    stream.flush()
                    if len(rows) % 25 == 0:
                        print(f"completed {len(rows)}/{len(config['maps'])*config['seed_count']*len(config['gamma_factors'])}", flush=True)
    summary = summaries(rows, config)
    comparison = comparisons(summary, config)
    write_csv(OUT / "prm_gamma_summary.csv", summary)
    write_csv(OUT / "prm_gamma_comparisons.csv", comparison)
    plot(summary, config)
    print(f"runs={len(rows)} success={sum(r['success'] for r in rows)} "
          f"timeout={sum(r['status']=='timeout' for r in rows)} error={sum(r['status']=='error' for r in rows)}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--child", nargs=6, metavar=("MAP", "GAMMA", "SEED", "LSTAR", "N0", "BUDGET"))
    args = parser.parse_args()
    if args.child:
        name, gamma, seed, lstar, n0, budget = args.child
        child(name, float(gamma), int(seed), float(lstar), int(n0), float(budget))
    else:
        run_parent(read_config())


if __name__ == "__main__":
    main()
