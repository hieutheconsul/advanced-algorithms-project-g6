"""OMPL ``PRMstar`` cross-check of our PRM* (W4-C2, Plan W4-C#2).

OMPL (``pip install ompl``, 2.x nanobind wheels; Linux/macOS/WSL2 only) is
used as an *outside reference only*; nothing in the core imports this module.

Set-up (same problem for both planners)
---------------------------------------
* State space ``RealVectorStateSpace(2)`` with the instance's bounds box.
* **State validity** = our kernel's point rule: inside the closed bounds box
  and not strictly INSIDE any obstacle (``predicates._pip_xy`` with the
  instance's relative ``eps``; touching is allowed).
* **Motion validity** = a custom ``MotionValidator`` that calls our
  :func:`~gcsplan.geometry.visibility.segment_is_free` rule
  (``_segment_free_xy`` on the obstacles whose bbox meets the segment's bbox
  grown by ``8 eps``: same answer as the full call, see ``prm/prmstar.py``).
  So OMPL does **no** discretised collision checking: one ``checkMotion`` =
  one exact kernel call, exactly like one of our ``collision_checks``.
* Objective ``PathLengthOptimizationObjective`` (Euclidean length); its cost
  threshold is left at OMPL's default, so ``solve(budget_s)`` uses the whole
  budget. The returned path is not simplified.
* **Equal time budget**: OMPL ``solve(budget_s)`` vs our
  ``prm_star(..., budget_s=budget_s)``; both run their callbacks in Python on
  one thread.

Known differences (explained in ``crosscheck/prm_summary.md``)
---------------------------------------------------------------
* OMPL ``PRMstar`` is the **k-nearest** variant with
  ``k(n) = ceil(k_PRM log n)``, ``k_PRM = e (1 + 1/d) = 1.5 e`` (the critical
  constant itself); ours offers radius ``r(n) = 1.1 gamma* (log N/N)^(1/2)``
  with ``gamma*`` from ``mu(X_free)`` (default) and k-nearest with
  ``k_PRM = 2 e``.
* OMPL grows **one** roadmap incrementally (sample, connect to the current
  ``k`` nearest, plus random-bounce ``expandRoadmap`` phases) and checks the
  query while it grows; ours rebuilds from scratch for ``n0, 2 n0, ...``
  samples and queries the last complete roadmap.
* Both add an edge to every collision-free candidate neighbour; OMPL's
  nearest-neighbour structure is GNAT, ours a scipy kd-tree (no effect on
  the result, only on speed).

Usage::

    .venv/bin/python -m gcsplan.crosscheck.prm_ompl --seeds 50 --budget 1.0 --workers 4

writes ``crosscheck/prm_runs.csv`` (one row per run), ``crosscheck/prm_table.csv``
(one row per map and method, median over seeds) and ``crosscheck/prm_summary.md``.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from gcsplan.geometry.eps import eps_for
from gcsplan.geometry.predicates import INSIDE, _pip_xy, polygon_vertices
from gcsplan.geometry.visibility import _poly_bbox, _segment_free_xy

__all__ = [
    "ompl_available",
    "OMPL_K_PRM",
    "KernelChecker",
    "ompl_prmstar",
    "ours_prmstar",
    "tuning_maps",
    "run_crosscheck",
    "summarize",
    "main",
]

#: OMPL PRMstar k-nearest constant ``e + e/d`` for ``d = 2`` (OMPL source: ``PRM.cpp``).
OMPL_K_PRM = math.e * (1.0 + 1.0 / 2.0)

METHODS = ("ompl_prmstar", "ours_radius", "ours_knn")


def ompl_available() -> bool:
    try:
        import ompl.base  # noqa: F401
        import ompl.geometric  # noqa: F401
    except Exception:  # pragma: no cover - depends on the platform
        return False
    return True


class KernelChecker:
    """Our geometry kernel's point and segment rules on one instance (plain floats)."""

    def __init__(self, instance: Any, eps: float | None = None) -> None:
        self.eps = float(eps_for(instance) if eps is None else eps)
        self.bounds = tuple(float(b) for b in instance.bounds)
        self.polys = [polygon_vertices(o) for o in instance.obstacles]
        self.bboxes = [_poly_bbox(v) for v in self.polys]
        self._bb = np.asarray(self.bboxes, dtype=float).reshape(-1, 4)
        self.point_checks = 0
        self.motion_checks = 0

    def point_valid(self, x: float, y: float) -> bool:
        """In the closed box and not strictly inside an obstacle (touching allowed)."""
        self.point_checks += 1
        xmin, ymin, xmax, ymax = self.bounds
        e = self.eps
        if not (xmin - e <= x <= xmax + e and ymin - e <= y <= ymax + e):
            return False
        for verts, (bx0, by0, bx1, by1) in zip(self.polys, self.bboxes):
            if bx0 <= x <= bx1 and by0 <= y <= by1 and _pip_xy(x, y, verts, e) == INSIDE:
                return False
        return True

    def segment_free(self, px: float, py: float, qx: float, qy: float) -> bool:
        """``segment_is_free`` on the obstacles whose bbox meets the grown segment bbox."""
        self.motion_checks += 1
        g = 8.0 * self.eps
        bb = self._bb
        if len(bb):
            m = (
                (bb[:, 0] <= max(px, qx) + g)
                & (bb[:, 2] >= min(px, qx) - g)
                & (bb[:, 1] <= max(py, qy) + g)
                & (bb[:, 3] >= min(py, qy) - g)
            )
            idx = np.flatnonzero(m).tolist()
        else:
            idx = []
        return _segment_free_xy(
            (px, py), (qx, qy), self.bounds, [self.polys[i] for i in idx], [self.bboxes[i] for i in idx], self.eps
        )


def ompl_prmstar(instance: Any, budget_s: float, seed: int, eps: float | None = None) -> dict:
    """Run OMPL ``PRMstar`` for ``budget_s`` seconds; returns a result dict.

    Keys: ``length`` (``inf`` if no exact solution), ``found``,
    ``n_milestones``, ``n_edges``, ``motion_checks``, ``point_checks``,
    ``time_s``, ``status``.

    ``seed`` goes to ``ompl.util.RNG.setSeed`` (OMPL's own generator; it only
    affects OMPL RNGs created afterwards, and a time budget makes runs
    non-reproducible anyway).
    """
    from ompl import base as ob
    from ompl import geometric as og
    from ompl import util as ou

    ou.setLogLevel(ou.LOG_NONE)
    ou.RNG.setSeed(int(seed) + 1)  # OMPL rejects seed 0
    chk = KernelChecker(instance, eps)

    space = ob.RealVectorStateSpace(2)
    bounds = ob.RealVectorBounds(2)
    xmin, ymin, xmax, ymax = chk.bounds
    bounds.setLow(0, xmin)
    bounds.setLow(1, ymin)
    bounds.setHigh(0, xmax)
    bounds.setHigh(1, ymax)
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)

    class _Validity(ob.StateValidityChecker):
        def isValid(self, s):  # noqa: N802 (OMPL API)
            return chk.point_valid(s[0], s[1])

    class _Motion(ob.MotionValidator):
        def checkMotion(self, s1, s2, *rest):  # noqa: N802 (OMPL API)
            return chk.segment_free(s1[0], s1[1], s2[0], s2[1])

    validity = _Validity(si)
    motion = _Motion(si)
    si.setStateValidityChecker(validity)
    si.setMotionValidator(motion)
    si.setup()

    start = space.allocState()
    goal = space.allocState()
    start[0], start[1] = float(instance.start[0]), float(instance.start[1])
    goal[0], goal[1] = float(instance.goal[0]), float(instance.goal[1])
    pdef = ob.ProblemDefinition(si)
    pdef.setStartAndGoalStates(start, goal)
    pdef.setOptimizationObjective(ob.PathLengthOptimizationObjective(si))

    planner = og.PRMstar(si)
    planner.setProblemDefinition(pdef)
    planner.setup()
    t0 = time.perf_counter()
    status = planner.solve(float(budget_s))
    elapsed = time.perf_counter() - t0
    found = bool(pdef.hasExactSolution())
    length = float(pdef.getSolutionPath().length()) if found else math.inf
    out = {
        "length": length,
        "found": found,
        "n_samples": int(planner.milestoneCount()),
        "n_edges": int(planner.edgeCount()),
        "collision_checks": chk.motion_checks,
        "point_checks": chk.point_checks,
        "time_s": elapsed,
        "status": str(status),
    }
    return out


def ours_prmstar(instance: Any, budget_s: float, seed: int, mode: str = "radius") -> dict:
    """Our :func:`gcsplan.prm.prm_star` in time-budget mode, ``rng = default_rng(seed)``."""
    from gcsplan.prm import prm_star

    t0 = time.perf_counter()
    res = prm_star(instance, rng=np.random.default_rng(seed), mode=mode, budget_s=float(budget_s))
    elapsed = time.perf_counter() - t0
    st = res.stats
    return {
        "length": float(res.length),
        "found": bool(res.found),
        "n_samples": int(st["n_samples"]),
        "n_edges": int(st["n_edges"]),
        "collision_checks": int(st["collision_checks_total"]),
        "point_checks": 0,
        "time_s": elapsed,
        "status": "ok" if res.found else "no_path",
    }


def tuning_maps(n_per_family: int = 10, size: int = 40) -> list[tuple[str, Any]]:
    """20 tuning maps (instance seeds 0..9 of random_convex / random_nonconvex, size 40)."""
    from gcsplan.instances import generate

    maps = []
    for fam in ("random_convex", "random_nonconvex"):
        for s in range(n_per_family):
            maps.append((f"{fam}_{size}_s{s}", generate(fam, size, s)))
    return maps


def _map_job(args: tuple) -> list[dict]:
    name, inst, l_star, seeds, budget_s, methods = args
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    rows = []
    for seed in seeds:
        for m in methods:
            if m == "ompl_prmstar":
                r = ompl_prmstar(inst, budget_s, seed)
            elif m == "ours_radius":
                r = ours_prmstar(inst, budget_s, seed, "radius")
            elif m == "ours_knn":
                r = ours_prmstar(inst, budget_s, seed, "knn")
            else:
                raise ValueError(m)
            ratio = r["length"] / l_star if r["found"] else math.inf
            rows.append({"map": name, "method": m, "seed": seed, "budget_s": budget_s, "L_star": l_star,
                         "cost_ratio": ratio, **r})
    return rows


def run_crosscheck(
    maps: Sequence[tuple[str, Any]],
    seeds: Sequence[int],
    budget_s: float,
    methods: Sequence[str] = METHODS,
    workers: int = 1,
) -> list[dict]:
    """All ``(map, seed, method)`` runs; ``cost_ratio = length / L*`` (``inf`` if no path)."""
    from gcsplan.visgraph.oracle import optimal_length

    jobs = []
    for name, inst in maps:
        l_star, _, _ = optimal_length(inst)
        jobs.append((name, inst, float(l_star), list(seeds), float(budget_s), tuple(methods)))
    rows: list[dict] = []
    if workers <= 1:
        for j in jobs:
            rows.extend(_map_job(j))
    else:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            for part in ex.map(_map_job, jobs):
                rows.extend(part)
    return rows


def summarize(rows: Sequence[dict]) -> list[dict]:
    """One row per ``(map, method)``: median [Q1, Q3] of cost/L* over seeds, success, sizes."""
    groups: dict[tuple[str, str], list[dict]] = {}
    for r in rows:
        groups.setdefault((r["map"], r["method"]), []).append(r)
    out = []
    for (name, m), rs in sorted(groups.items()):
        ratio = np.array([r["cost_ratio"] for r in rs], dtype=float)
        q1, med, q3 = np.percentile(ratio, [25, 50, 75])
        out.append({
            "map": name,
            "method": m,
            "n_seeds": len(rs),
            "L_star": rs[0]["L_star"],
            "median_cost_ratio": float(med),
            "q1_cost_ratio": float(q1),
            "q3_cost_ratio": float(q3),
            "success_rate": float(np.mean([r["found"] for r in rs])),
            "median_n_samples": float(np.median([r["n_samples"] for r in rs])),
            "median_n_edges": float(np.median([r["n_edges"] for r in rs])),
            "median_collision_checks": float(np.median([r["collision_checks"] for r in rs])),
            "median_time_s": float(np.median([r["time_s"] for r in rs])),
        })
    return out


def _write_csv(path: Path, rows: Sequence[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=50, help="method seeds 0..S-1 (tuning range)")
    ap.add_argument("--budget", type=float, default=1.0, help="time budget per run, seconds")
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--maps-per-family", type=int, default=10)
    ap.add_argument("--out-dir", default="crosscheck")
    a = ap.parse_args(argv)
    if not ompl_available():
        print("OMPL is not installed (pip install ompl; Linux/macOS/WSL2 only)")
        return 2
    t0 = time.perf_counter()
    rows = run_crosscheck(tuning_maps(a.maps_per_family), range(a.seeds), a.budget, workers=a.workers)
    out = Path(a.out_dir)
    _write_csv(out / "prm_runs.csv", rows)
    _write_csv(out / "prm_table.csv", summarize(rows))
    print(f"{len(rows)} runs in {time.perf_counter() - t0:.0f} s -> {out}/prm_runs.csv, {out}/prm_table.csv")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
