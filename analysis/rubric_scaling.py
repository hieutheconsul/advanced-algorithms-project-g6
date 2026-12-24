"""Fresh WP5 scaling and profiling of the active four planning implementations.

Run: PYTHONPATH=src:. python -m analysis.rubric_scaling
Protocol: analysis/configs/rubric_scaling.json
"""
from __future__ import annotations

import cProfile
import csv
import gzip
import hashlib
import json
import math
import pstats
import signal
import subprocess
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "analysis" / "configs" / "rubric_scaling.json"
SCALE = ROOT / "results" / "rubric" / "scaling"
PROFILES = ROOT / "results" / "rubric" / "profiles"
METHODS = ("vg", "fpp", "gcs", "prm")


def make_map(obstacle_count: int, seed: int, cfg: dict) -> dict:
    """Nested, separated rectangles; exact four vertices per obstacle."""
    from src.geometry import validate_instance

    if obstacle_count not in cfg["obstacle_counts"]:
        raise ValueError("obstacle count outside predeclared sweep")
    rng = np.random.default_rng(seed)
    obstacles = []
    rows = (50.0, 30.0, 70.0, 15.0)
    for i in range(obstacle_count):
        x = 15.0 + 20.0 * (i % 4) + float(rng.uniform(-0.5, 0.5))
        y = rows[i // 4] + float(rng.uniform(-0.5, 0.5))
        w, h = cfg["rectangle_width"], cfg["rectangle_height"]
        obstacles.append([[x-w/2, y-h/2], [x+w/2, y-h/2],
                          [x+w/2, y+h/2], [x-w/2, y+h/2]])
    result = {"name": f"wp5_rect_k{obstacle_count}_s{seed}", "bounds": cfg["bounds"],
              "start": cfg["start"], "goal": cfg["goal"], "obstacles": obstacles}
    validate_instance(result)
    return result


def map_hash(map_data: dict) -> str:
    return hashlib.sha256(json.dumps(map_data, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def run_method(method: str, map_data: dict, cfg: dict, *, sample_count: int | None = None,
               method_seed: int | None = None) -> dict:
    from src.geometry import free_segment, length
    from src.visibility_graph import _astar, build_visibility_graph
    from src.fpp import FPPPolygonalPlanner, decompose_to_safe_boxes
    from gcsplan.gcs.solve import solve_gcs
    from gcsplan.prm.map_api import instance_from_map
    from gcsplan.prm.prmstar import prm_star

    t0 = time.perf_counter()
    stages = {}
    counts = {}
    if method == "vg":
        t = time.perf_counter()
        points, adj = build_visibility_graph(map_data)
        stages["graph_build_s"] = time.perf_counter() - t
        t = time.perf_counter()
        path = _astar(points, adj)
        stages["astar_s"] = time.perf_counter() - t
        counts = {"graph_vertices": len(points), "graph_edges": sum(map(len, adj)) // 2}
    elif method == "fpp":
        t = time.perf_counter()
        L, U = decompose_to_safe_boxes(map_data)
        stages["decomposition_s"] = time.perf_counter() - t
        t = time.perf_counter()
        planner = FPPPolygonalPlanner(L, U, optimize_rep_points=True)
        stages["line_graph_and_representatives_s"] = time.perf_counter() - t
        t = time.perf_counter()
        path = planner.plan(map_data["start"], map_data["goal"])
        stages["polygonal_query_s"] = time.perf_counter() - t
        counts = {"n_regions": planner.K, "graph_vertices": planner.n_V, "graph_edges": planner.n_E}
    elif method == "gcs":
        inst = instance_from_map(map_data)
        opts = cfg["gcs"]
        result = solve_gcs(inst, kind=opts["kind"], rounding=opts["rounding"],
                           max_paths=opts["max_paths"], max_trials=opts["max_trials"],
                           seed=opts["seed"] if method_seed is None else method_seed)
        path = result["path"]
        stages = {k: result[k] for k in ("decomp_time_s", "graph_build_time_s", "attach_time_s",
                                         "model_build_time_s", "compile_time_s", "solve_time_s",
                                         "restriction_time_s")}
        counts = {"n_regions": result["n_regions"], "graph_edges": result["n_edges"],
                  "n_candidates": result["n_candidates"], "solver_status": result["status"]}
    elif method == "prm":
        opts = cfg["prm"]
        inst = instance_from_map(map_data)
        n = opts["fixed_samples"] if sample_count is None else sample_count
        seed = opts["seed"] if method_seed is None else method_seed
        result = prm_star(inst, n_samples=n, rng=np.random.default_rng(seed),
                          mode=opts["mode"], gamma_factor=opts["gamma_factor"])
        path = result.path
        st = result.stats
        stages = {"roadmap_build_s": st["build_time_s"], "sample_time_s": st["sample_time_s"],
                  "astar_query_s": st["query_time_s"]}
        counts = {"samples": st["n_samples"], "graph_edges": st["n_edges"],
                  "candidate_pairs": st["n_candidates"], "collision_checks": st["collision_checks"],
                  "expanded": st["expanded"]}
    else:
        raise ValueError(method)
    path_list = path.tolist() if isinstance(path, np.ndarray) else path
    valid = bool(path_list) and math.dist(path_list[0], map_data["start"]) < 1e-7 and \
        math.dist(path_list[-1], map_data["goal"]) < 1e-7 and \
        all(free_segment(map_data, a, b) for a, b in zip(path_list, path_list[1:]))
    return {"status": "ok" if valid else "no_valid_path", "success": bool(valid),
            "path_length": length(path_list) if valid else None,
            "total_wall_s": time.perf_counter() - t0, "stages": stages, "counts": counts}


def _timeout(_signum, _frame):
    raise TimeoutError("WP5 per-run limit")


def fit_loglog(points: list[tuple[float, float]]) -> dict:
    """Descriptive OLS on positive per-size medians; no asymptotic inference."""
    valid = [(x, y) for x, y in points if x > 0 and y > 0 and math.isfinite(y)]
    if len(valid) < 3:
        return {"slope": None, "r2": None, "n_points": len(valid)}
    x, y = np.log([a for a, _ in valid]), np.log([b for _, b in valid])
    slope, intercept = np.polyfit(x, y, 1)
    predicted = slope * x + intercept
    denom = float(np.sum((y - y.mean()) ** 2))
    r2 = 1 - float(np.sum((y - predicted) ** 2)) / denom if denom else None
    return {"slope": float(slope), "intercept": float(intercept), "r2": r2,
            "n_points": len(valid), "x_range": [min(a for a, _ in valid), max(a for a, _ in valid)]}


def _median(values):
    good = [float(x) for x in values if x is not None and math.isfinite(x)]
    return float(np.median(good)) if good else None


def summarize(rows: list[dict], cfg: dict) -> tuple[list[dict], dict]:
    series = []
    fits = {}
    for method in METHODS:
        points = []
        for k in cfg["obstacle_counts"]:
            cell = [r for r in rows if r["sweep"] == "geometry" and r["method"] == method and r["obstacle_count"] == k]
            if method == "vg":
                size = 4*k+2
                runtime = _median([r.get("stages", {}).get("graph_build_s") for r in cell])
                size_name, runtime_name = "visibility_graph_vertices", "graph_build_s"
            elif method == "fpp":
                size = _median([r.get("counts", {}).get("n_regions") for r in cell])
                runtime = _median([sum(r.get("stages", {}).get(s, 0) for s in
                                       ("decomposition_s", "line_graph_and_representatives_s"))
                                   if r["status"] == "ok" else None for r in cell])
                size_name, runtime_name = "safe_boxes", "offline_s"
            elif method == "gcs":
                size = _median([r.get("counts", {}).get("n_regions") for r in cell])
                runtime = _median([r.get("total_wall_s") for r in cell if r["status"] == "ok"])
                size_name, runtime_name = "cdt_regions", "pipeline_s"
            else:
                size = 4*k
                runtime = _median([r.get("counts", {}).get("collision_checks") for r in cell])
                size_name, runtime_name = "obstacle_vertices", "collision_checks_fixed_N300"
            series.append({"method": method, "sweep": "geometry", "obstacle_count": k,
                           "size_name": size_name, "size": size, "metric": runtime_name,
                           "median": runtime, "runs": len(cell), "successful": sum(r["status"] == "ok" for r in cell)})
            if size and runtime:
                points.append((size, runtime))
        fits[method + "_geometry"] = fit_loglog(points)
    points = []
    for n in cfg["prm_sample_sweep"]["samples"]:
        cell = [r for r in rows if r["sweep"] == "prm_samples" and r["sample_count"] == n]
        runtime = _median([r.get("total_wall_s") for r in cell if r["status"] == "ok"])
        checks = _median([r.get("counts", {}).get("collision_checks") for r in cell])
        series.append({"method": "prm", "sweep": "prm_samples", "obstacle_count": cfg["prm_sample_sweep"]["obstacle_count"],
                       "size_name": "fixed_samples", "size": n, "metric": "total_wall_s",
                       "median": runtime, "runs": len(cell), "successful": sum(r["status"] == "ok" for r in cell)})
        series.append({"method": "prm", "sweep": "prm_samples", "obstacle_count": cfg["prm_sample_sweep"]["obstacle_count"],
                       "size_name": "fixed_samples", "size": n, "metric": "collision_checks",
                       "median": checks, "runs": len(cell), "successful": sum(r["status"] == "ok" for r in cell)})
        if runtime:
            points.append((n, runtime))
    fits["prm_fixed_samples_runtime"] = fit_loglog(points)
    fits["prm_fixed_samples_collision_checks"] = fit_loglog([(r["size"], r["median"]) for r in series
                                                                      if r["sweep"] == "prm_samples" and r["metric"] == "collision_checks" and r["median"]])
    return series, fits


def profile_one(method: str, map_data: dict, cfg: dict, provenance: dict):
    kwargs = {"sample_count": cfg["profile_case"]["prm_samples"]} if method == "prm" else {}
    plain = [run_method(method, map_data, cfg, **kwargs) for _ in range(2)]
    prof = cProfile.Profile()
    prof.enable()
    outcome = run_method(method, map_data, cfg, **kwargs)
    prof.disable()
    profile_path = PROFILES / f"{method}.prof"
    prof.dump_stats(str(profile_path))
    stats = pstats.Stats(prof)
    top = sorted(stats.stats.items(), key=lambda kv: kv[1][2], reverse=True)[:20]
    top_rows = [{"file": str(Path(k[0]).name), "line": k[1], "function": k[2],
                 "calls": v[1], "self_time_s_profiled": v[2], "cumulative_s_profiled": v[3]}
                for k, v in top]
    stage_names = set().union(*(r["stages"] for r in plain))
    stage_medians = {name: _median([r["stages"].get(name) for r in plain]) for name in stage_names}
    # PRM sample time is a subset of roadmap_build_s, not an additive stage.
    dominant = max((k for k in stage_medians if k != "sample_time_s"),
                   key=lambda k: stage_medians[k] or -1)
    payload = {"method": method, "map_hash": map_hash(map_data), "plain_runs": plain,
               "profiled_outcome": outcome, "profiled_total_s": stats.total_tt,
               "stage_medians_s": stage_medians, "dominant_stage": dominant,
               "top_functions": top_rows, "provenance": provenance}
    (PROFILES / f"{method}.json").write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")
    return payload


def plot(series: list[dict], fits: dict):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cases = (("vg", "geometry", "graph_build_s", "VG build / vertices"),
             ("fpp", "geometry", "offline_s", "FPP offline / safe boxes"),
             ("gcs", "geometry", "pipeline_s", "GCS pipeline / CDT regions"),
             ("prm", "prm_samples", "total_wall_s", "PRM* fixed samples / N"))
    fig, axes = plt.subplots(2, 2, figsize=(9, 7))
    for ax, (method, sweep, metric, title) in zip(axes.flat, cases):
        pts = sorted((r["size"], r["median"]) for r in series if r["method"] == method
                     and r["sweep"] == sweep and r["metric"] == metric and r["size"] and r["median"])
        if pts:
            x, y = zip(*pts)
            ax.loglog(x, y, marker="o")
            fit = fits[method + "_geometry" if sweep == "geometry" else "prm_fixed_samples_runtime"]
            if fit["slope"] is not None:
                xx = np.array([min(x), max(x)], dtype=float)
                yy = np.exp(fit["intercept"]) * xx ** fit["slope"]
                ax.loglog(xx, yy, "--", alpha=0.6, label=f"descriptive slope {fit['slope']:.2f}")
                ax.legend(fontsize=7)
        ax.set(title=title, xlabel="Problem size", ylabel="Seconds")
        ax.grid(alpha=0.3)
    fig.suptitle("WP5 current-code scaling; finite-range fits")
    fig.tight_layout()
    fig.savefig(SCALE / "runtime_loglog.pdf")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(5.5, 3.7))
    pts = sorted((r["size"], r["median"]) for r in series if r["sweep"] == "prm_samples"
                 and r["metric"] == "collision_checks" and r["median"])
    if pts:
        x, y = zip(*pts)
        ax.loglog(x, y, marker="o")
    ax.set(xlabel="Fixed sample count N", ylabel="Collision checks", title="PRM* roadmap work")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(SCALE / "prm_operations_loglog.pdf")
    plt.close(fig)


def plot_profiles(profiles: list[dict]):
    """Plot unprofiled stage medians; cProfile times are reported separately."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10, 7))
    for ax, profile in zip(axes.flat, profiles):
        stages = [(name, value) for name, value in profile["stage_medians_s"].items()
                  if name != "sample_time_s" and value is not None]
        stages.sort(key=lambda pair: pair[1])
        ax.barh([name.replace("_", " ") for name, _ in stages], [value*1000 for _, value in stages])
        ax.set(title=profile["method"].upper(), xlabel="Unprofiled median stage time (ms)")
        ax.grid(axis="x", alpha=0.3)
    fig.suptitle("WP5 stage timing on one 32-vertex map; cProfile adds overhead")
    fig.tight_layout()
    fig.savefig(PROFILES / "stage_times.pdf")
    plt.close(fig)


def main():
    from gcsplan.envinfo import collect as collect_environment

    cfg = json.loads(CONFIG.read_text())
    SCALE.mkdir(parents=True, exist_ok=True)
    PROFILES.mkdir(parents=True, exist_ok=True)
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    dirty = bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT, text=True).strip())
    provenance = {"commit": commit, "dirty": dirty, "environment": collect_environment(),
                  "config_sha256": hashlib.sha256(CONFIG.read_bytes()).hexdigest(),
                  "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    rows = []
    old_handler = signal.signal(signal.SIGALRM, _timeout)
    try:
        with gzip.open(SCALE / "runs.jsonl.gz", "wt", encoding="utf-8") as stream:
            for k in cfg["obstacle_counts"]:
                for seed in cfg["geometry_seeds"]:
                    map_data = make_map(k, seed, cfg)
                    for repeat in range(cfg["timing_repeats"]):
                        order = METHODS[(seed + repeat) % len(METHODS):] + METHODS[:(seed + repeat) % len(METHODS)]
                        for method in order:
                            signal.setitimer(signal.ITIMER_REAL, cfg["per_run_timeout_s"])
                            t = time.perf_counter()
                            try:
                                result = run_method(method, map_data, cfg)
                            except TimeoutError:
                                result = {"status": "timeout", "success": False, "path_length": None,
                                          "total_wall_s": time.perf_counter()-t, "stages": {}, "counts": {}}
                            except Exception as exc:
                                result = {"status": "error", "success": False, "path_length": None,
                                          "total_wall_s": time.perf_counter()-t, "stages": {}, "counts": {},
                                          "error": repr(exc)}
                            finally:
                                signal.setitimer(signal.ITIMER_REAL, 0)
                            row = {"sweep": "geometry", "method": method, "obstacle_count": k,
                                   "obstacle_vertices": 4*k, "geometry_seed": seed, "repeat": repeat,
                                   "sample_count": cfg["prm"]["fixed_samples"] if method == "prm" else None,
                                   "map_sha256": map_hash(map_data), "provenance": provenance, **result}
                            rows.append(row)
                            stream.write(json.dumps(row, allow_nan=False) + "\n")
                            stream.flush()
                    print(f"geometry k={k} seed={seed}: {len(rows)} runs", flush=True)
            spec = cfg["prm_sample_sweep"]
            map_data = make_map(spec["obstacle_count"], spec["geometry_seed"], cfg)
            for n in spec["samples"]:
                for seed in spec["method_seeds"]:
                    signal.setitimer(signal.ITIMER_REAL, cfg["per_run_timeout_s"])
                    t = time.perf_counter()
                    try:
                        result = run_method("prm", map_data, cfg, sample_count=n, method_seed=seed)
                    except TimeoutError:
                        result = {"status": "timeout", "success": False, "path_length": None,
                                  "total_wall_s": time.perf_counter()-t, "stages": {}, "counts": {}}
                    except Exception as exc:
                        result = {"status": "error", "success": False, "path_length": None,
                                  "total_wall_s": time.perf_counter()-t, "stages": {}, "counts": {},
                                  "error": repr(exc)}
                    finally:
                        signal.setitimer(signal.ITIMER_REAL, 0)
                    row = {"sweep": "prm_samples", "method": "prm", "obstacle_count": spec["obstacle_count"],
                           "obstacle_vertices": 4*spec["obstacle_count"], "geometry_seed": spec["geometry_seed"],
                           "repeat": None, "method_seed": seed, "sample_count": n,
                           "map_sha256": map_hash(map_data), "provenance": provenance, **result}
                    rows.append(row)
                    stream.write(json.dumps(row, allow_nan=False) + "\n")
                    stream.flush()
    finally:
        signal.signal(signal.SIGALRM, old_handler)
    series, fits = summarize(rows, cfg)
    with (SCALE / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(series[0]))
        writer.writeheader(); writer.writerows(series)
    (SCALE / "fits.json").write_text(json.dumps({"fits": fits, "provenance": provenance}, indent=2) + "\n")
    plot(series, fits)
    profile_map = make_map(cfg["profile_case"]["obstacle_count"], cfg["profile_case"]["geometry_seed"], cfg)
    profile_results = []
    for method in METHODS:
        profile = profile_one(method, profile_map, cfg, provenance)
        profile_results.append(profile)
        print(f"profile {method}: {profile['dominant_stage']}", flush=True)
    plot_profiles(profile_results)
    print(f"runs={len(rows)} ok={sum(r['status']=='ok' for r in rows)} "
          f"timeout={sum(r['status']=='timeout' for r in rows)} error={sum(r['status']=='error' for r in rows)}")


if __name__ == "__main__":
    main()
