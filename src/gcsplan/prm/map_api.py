"""PRM* on a JSON map dict (the team's map format), for single runs and figures.

``solve_map(instance_dict, seed)`` replaces the former team prototype ``src/prm_star.py``: it calls
:func:`gcsplan.prm.prm_star` (γ = gamma_factor·γ*, kd-tree, union-find) on the map
``{name, bounds, start, goal, obstacles}`` and returns the team's result keys
(``success, path, path_length, offline_time, online_time, n_regions, status``) plus PRM* stats.

Numbers for the report come from the experiment runner (method ``prmstar``, many seeds,
equal time budget), not from single runs of this function.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from gcsplan.geometry.types import Instance

from .prmstar import prm_star

DEFAULT_N_SAMPLES = 2000


def instance_from_map(d: dict) -> Instance:
    """The team's JSON map dict as a gcsplan :class:`Instance`."""
    return Instance(bounds=tuple(float(v) for v in d["bounds"]), obstacles=tuple(d["obstacles"]),
                    start=d["start"], goal=d["goal"], family="map", name=d.get("name", ""))


def solve_map(instance: dict, seed: int = 42, *, n_samples: int | None = None, budget_s: float | None = None,
              mode: str = "radius", gamma_factor: float = 1.1, k_prm: float | None = None) -> dict[str, Any]:
    """Run PRM* on a team map dict; ``seed`` seeds ``numpy.random.default_rng``.

    Default: ``n_samples = 2000`` samples (or ``budget_s`` seconds of incremental growth if given).
    """
    inst = instance_from_map(instance)
    if n_samples is None and budget_s is None:
        n_samples = DEFAULT_N_SAMPLES
    kw: dict[str, Any] = {"mode": mode, "gamma_factor": gamma_factor, "budget_s": budget_s}
    if k_prm is not None:
        kw["k_prm"] = k_prm
    res = prm_star(inst, n_samples, np.random.default_rng(seed), **kw)
    st = res.stats
    path: list[list[float]] = []
    if res.found and res.path is not None:
        path = [[float(x), float(y)] for x, y in res.path]
        path[0] = [float(v) for v in instance["start"]]
        path[-1] = [float(v) for v in instance["goal"]]
    length = (sum(math.dist(a, b) for a, b in zip(path, path[1:])) if path else None)
    return {
        "success": bool(path),
        "path": path,
        "path_length": length,
        "offline_time": (st.get("sample_time_s") or 0.0) + (st.get("build_time_s") or 0.0),
        "online_time": st.get("query_time_s"),
        "n_regions": None,
        "status": "ok" if path else "no_path",
        "seed": seed,
        "n_samples": st.get("n_samples"),
        "mode": st.get("mode"),
        "radius": st.get("radius"),
        "gamma": st.get("gamma"),
        "gamma_star": st.get("gamma_star"),
        "collision_checks": st.get("collision_checks"),
    }
