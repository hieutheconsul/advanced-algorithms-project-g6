"""GCS on a JSON map dict (the team's map format), for single runs, demos and path checks.

``solve_map(instance_dict, seed)`` mirrors :func:`gcsplan.prm.solve_map`: it runs
:func:`gcsplan.gcs.solve_gcs` in the configuration of the 30-map benchmark (CDT cover, mixed
rounding, 10 paths, 100 walks) and returns the team's result keys (``success, path, path_length,
offline_time, online_time, n_regions, status``) plus the GCS bounds.

Times for the report come from the experiment runner (method ``gcs``), not from this function.
"""
from __future__ import annotations

import math
from typing import Any

from gcsplan.prm.map_api import instance_from_map

from .solve import solve_gcs

#: Configuration of ``experiments/configs/benchmark30.yaml``.
CONFIG = {"kind": "cdt", "rounding": "mixed", "max_paths": 10, "max_trials": 100}
_ONLINE = ("attach_time_s", "model_build_time_s", "compile_time_s", "solve_time_s", "restriction_time_s")


def solve_map(instance: dict, seed: int = 42) -> dict[str, Any]:
    """Run GCS on a team map dict; ``seed`` seeds the randomised rounding."""
    r = solve_gcs(instance_from_map(instance), seed=seed, **CONFIG)
    path: list[list[float]] = []
    if r["feasible"]:
        path = [[float(x), float(y)] for x, y in r["path"]]
        path[0] = [float(v) for v in instance["start"]]
        path[-1] = [float(v) for v in instance["goal"]]
    return {
        "success": bool(path),
        "path": path,
        "path_length": sum(math.dist(a, b) for a, b in zip(path, path[1:])) if path else None,
        "offline_time": r["decomp_time_s"] + r["graph_build_time_s"],
        "online_time": sum(r.get(k) or 0.0 for k in _ONLINE),
        "n_regions": r["n_regions"],
        "status": "ok" if path else "no_path",
        "seed": seed,
        "solver_status": r["status"],
        "lower_bound": r["LB"] if math.isfinite(r["LB"]) else None,
        "certified_gap": r["gap"] if math.isfinite(r["gap"]) else None,
        "certified_optimal": r["certified_optimal"],
    }
