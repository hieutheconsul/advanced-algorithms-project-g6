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
* Both grow **one** roadmap incrementally (each new sample is connected to
  earlier vertices: OMPL to its current ``k`` nearest, ours to all within
  ``r(N)`` or its ``k(N)`` nearest) and keep all work done before the
  deadline. OMPL adds random-bounce ``expandRoadmap`` phases and checks the
  query while it grows; ours queries once after the deadline (union-find,
  then A*). (Until G4 our budget mode rebuilt from scratch for ``n0, 2 n0,
  ...`` samples and discarded the unfinished round.)
* Both add an edge to every collision-free candidate neighbour; OMPL's
  nearest-neighbour structure is GNAT, ours a scipy kd-tree (no effect on
  the result, only on speed).

Usage::

    .venv/bin/python -m gcsplan.crosscheck.prm_ompl --seeds 50 --budget 1.0 --workers 4

writes ``crosscheck/prm_runs.csv`` (one row per run), ``crosscheck/prm_table.csv``
(one row per map and method, median over seeds) and ``crosscheck/prm_summary.md``
(every number in its tables is computed by :func:`summary_markdown`; only
the explanatory text and the ``BASELINE_DOUBLING`` reference row are fixed).
``--summary-only`` rebuilds the table and the summary from an existing
``prm_runs.csv``.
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
    "read_runs",
    "summary_markdown",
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


#: Reference numbers of the doubling budget mode (before G4 decision 4),
#: computed by :func:`summary_markdown`'s aggregation from the ``prm_runs.csv``
#: of the commit-d3d427f run (same maps, seeds and budget) and copied here, as
#: that raw file was never tracked: medians over seeds per map, then the
#: median across maps, of cost/L*, n reached and collision checks
#: (``collision_checks_total``, abandoned round included). The old hand-typed
#: summary quoted pooled medians over all runs (OMPL n 4470, checks 131k /
#: 220k / 158k) for the last two.
BASELINE_DOUBLING = {
    "ompl_prmstar": {"ratio": 1.0081, "n": 4401.75, "checks": 130393.75},
    "ours_radius": {"ratio": 1.0110425, "n": 3200, "checks": 219310.75},
    "ours_knn": {"ratio": 1.010295, "n": 3200, "checks": 158959},
}

_LABEL = {"ompl_prmstar": "OMPL PRMstar", "ours_radius": "ours, radius", "ours_knn": "ours, knn"}

_SUMMARY_TEXT = """\
## Reading the results

(Fixed text written for the 2026-12-21 re-run; the numbers it refers to are
in the generated tables above.)

* **Budget mode (G4 decision 4).** Our budget mode now grows one roadmap
  incrementally, like OMPL: samples are added in batches, each new sample is
  connected to the earlier vertices within ``r(N)`` (radius) or to its
  ``k(N)`` nearest earlier vertices (knn), the deadline is checked between
  chunks of edge checks, and every fully checked vertex and edge is kept.
  Before, the roadmap was rebuilt for n = 100, 200, ..., the round in
  progress at the deadline (6400) was thrown away, and ours stopped at 3200
  samples, about 0.73 of OMPL's n. Now ours reaches slightly more samples
  than OMPL in the same second (column `n / OMPL`).
* **Compare n within one run.** Absolute sample counts depend on the machine
  load: OMPL's own n differs between the two runs although OMPL did not
  change (see the before/after table), because the machine was shared with
  other jobs. The ratio `n / OMPL` compares planners that ran side by side
  under the same load.
* **Why ours is now slightly better than OMPL.** With the same or a larger n,
  our roadmap is denser per sample (more edges per vertex, see `Median
  edges`): OMPL's ``PRMstar`` uses k(n) = ceil(k_PRM log n) with k_PRM =
  e(1 + 1/d) = 1.5e, the critical constant itself; our knn mode uses 2e and
  our radius mode r = 1.1 gamma* (log N / N)^(1/2) with gamma* from
  mu(X_free), and the incremental radius roadmap also keeps the longer edges
  found while r was larger. A denser graph at equal n gives a shorter path.
  Before the fix, this was outweighed by our smaller n. The gap is small in
  absolute terms (tenths of a percent of L*).
* **Radius vs knn in our code.** The two modes are now practically equal
  (see the Wilcoxon row).
* **Other differences that do not change the asymptotics.** OMPL interleaves
  ``growRoadmap`` with random-bounce ``expandRoadmap`` phases, uses a GNAT
  nearest-neighbour structure (ours: a scipy kd-tree), checks the query
  while the roadmap grows, and also runs a Python point-validity callback per
  sample.

## Notes

* OMPL's own RNG is seeded with ``RNG.setSeed(seed + 1)``. A time-budget run
  is not bit-reproducible in either library, so the comparison is about
  distributions, not single runs.
* The nanobind bindings in OMPL 2.0.3 print "leaked ..." warnings when the
  interpreter exits. They are harmless.
* The machine was shared with other jobs (5 worker processes, load average
  about 7-12 during the re-run): these are not official timings; the cost
  ratios and the relative sample counts are what matters here.
"""


def read_runs(path: str | Path) -> list[dict]:
    """Rows of a ``prm_runs.csv`` with numeric fields parsed (``found`` as bool)."""
    out = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            row: dict[str, Any] = dict(r)
            for k in ("seed", "n_samples", "n_edges", "collision_checks", "point_checks"):
                row[k] = int(float(r[k]))
            for k in ("budget_s", "L_star", "cost_ratio", "length", "time_s"):
                row[k] = float(r[k])
            row["found"] = r["found"] == "True"
            out.append(row)
    return out


def _per_map(rows: Sequence[dict], key: str) -> dict[str, dict[str, float]]:
    """``{method: {map: median over seeds of key}}``."""
    acc: dict[str, dict[str, list[float]]] = {}
    for r in rows:
        acc.setdefault(r["method"], {}).setdefault(r["map"], []).append(float(r[key]))
    return {m: {k: float(np.median(v)) for k, v in d.items()} for m, d in acc.items()}


def _fmt_k(x: float) -> str:
    return f"{x / 1000:.0f}k" if x >= 10_000 else f"{x:.0f}"


def summary_markdown(
    rows: Sequence[dict],
    elapsed_s: float | None = None,
    workers: int | None = None,
    baseline: dict | None = BASELINE_DOUBLING,
) -> str:
    """The text of ``crosscheck/prm_summary.md``; all numbers are computed from ``rows``."""
    methods = [m for m in METHODS if any(r["method"] == m for r in rows)]
    ratio = _per_map(rows, "cost_ratio")
    nsamp = _per_map(rows, "n_samples")
    checks = _per_map(rows, "collision_checks")
    edges = _per_map(rows, "n_edges")
    wall = _per_map(rows, "time_s")
    maps = sorted({r["map"] for r in rows})
    seeds = sorted({r["seed"] for r in rows})
    budgets = sorted({r["budget_s"] for r in rows})
    conv = [m for m in maps if m.startswith("random_convex")]
    nonc = [m for m in maps if m.startswith("random_nonconvex")]

    def med(m: str, d: dict, sub: Sequence[str]) -> float:
        return float(np.median([d[m][x] for x in sub]))

    L = []
    L.append("# PRM* cross-check: OMPL `PRMstar` vs ours (W4-C2, re-run after G4 decision 4)\n")
    L.append("Generated by `gcsplan.crosscheck.prm_ompl` from `crosscheck/prm_runs.csv` "
             "(the per-map table is `crosscheck/prm_table.csv`). Every number in the tables below "
             "is computed by the script; do not edit them by hand. To regenerate:\n")
    L.append("```bash")
    L.append(f"OMP_NUM_THREADS=1 .venv/bin/python -m gcsplan.crosscheck.prm_ompl --seeds {len(seeds)} "
             f"--budget {budgets[0]} --workers {workers or 5}")
    L.append("```\n")
    run_s = f" in {elapsed_s:.0f} s" if elapsed_s is not None else ""
    L.append(f"{len(rows)} runs{run_s}: {len(maps)} maps x {len(seeds)} seeds x {len(methods)} planners. "
             "Statistics: the median over seeds for each map first, then a paired Wilcoxon test across "
             "maps (`analysis/stats.py`), Holm over the tests in the table.\n")
    try:
        from importlib.metadata import version

        ompl_v = version("ompl")
    except Exception:  # pragma: no cover
        ompl_v = "?"
    L.append("## Set-up\n")
    L.append("| Item | Value |\n|---|---|")
    L.append(f"| Maps | {len(maps)} tuning maps: `random_convex` ({len(conv)}) and `random_nonconvex` "
             f"({len(nonc)}), size 40, instance seeds 0–{len(maps) // 2 - 1} |")
    L.append(f"| Seeds | Method seeds {seeds[0]}–{seeds[-1]} (tuning range); no reporting seeds |")
    L.append(f"| Budget | {budgets[0]:g} s wall-clock per run for every planner; one thread each, callbacks "
             "in Python |")
    L.append(f"| OMPL | `ompl=={ompl_v}`, `og.PRMstar` in `RealVectorStateSpace(2)` with the map's bounds box |")
    L.append("| Validity / motion (OMPL) | Our kernel's point rule; a custom `MotionValidator` calling our "
             "`segment_is_free` (one `checkMotion` = one exact kernel call, no discretisation) |")
    L.append("| Objective | `PathLengthOptimizationObjective`, default cost threshold (whole budget used), "
             "path not simplified |")
    L.append(f"| Ours | `prm_star(..., budget_s={budgets[0]:g}, rng=default_rng(seed))`, incremental budget "
             "mode; `radius` (γ = 1.1·γ\\*) and `knn` (k_PRM = 2e) |")
    L.append("| L\\* | `visgraph.oracle.optimal_length` (sweep visibility graph + A\\*) |\n")

    L.append("## Results (cost / L\\*: median over seeds per map, then median [IQR] across maps)\n")
    L.append(f"| Method | All {len(maps)} maps | convex ({len(conv)}) | non-convex ({len(nonc)}) | Success | "
             "Median n reached | n / OMPL | Median edges | Median collision checks | Median wall time (s) |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for m in methods:
        v = np.array([ratio[m][x] for x in maps])
        q1, md, q3 = np.percentile(v, [25, 50, 75])
        succ = np.mean([r["found"] for r in rows if r["method"] == m])
        rel = ""
        if "ompl_prmstar" in nsamp:
            rel = f"{np.median([nsamp[m][x] / nsamp['ompl_prmstar'][x] for x in maps]):.2f}"
        L.append(f"| {_LABEL[m]} | {md:.4f} [{q1:.4f}–{q3:.4f}] | {med(m, ratio, conv):.4f} | "
                 f"{med(m, ratio, nonc):.4f} | {100 * succ:.0f}% | {med(m, nsamp, maps):.0f} | {rel} | "
                 f"{_fmt_k(med(m, edges, maps))} | {_fmt_k(med(m, checks, maps))} | {med(m, wall, maps):.3f} |")
    L.append("\n`n / OMPL` is the median over maps of (our per-map median n) / (OMPL's per-map median n). "
             "Our collision checks equal the candidate edges of the returned roadmap (no work is discarded). "
             "Wall time: OMPL's is `solve()` only; ours is the whole `prm_star` call (set-up, growth, the "
             "last chunk after the deadline, A\\*, freeing the roadmap).\n")

    fin = [r["cost_ratio"] for r in rows if r["found"]]
    below = sum(1 for x in fin if x < 1.0 - 1e-9)
    L.append(f"Sanity: over all {len(rows)} runs the cost ratio ranges from {min(fin):.4f} to {max(fin):.3f}; "
             f"{below} run(s) are below L\\* (a run below L\\* would point to a validity error).\n")

    try:
        from analysis.stats import holm, paired_wilcoxon
    except Exception:  # pragma: no cover - analysis/ is only importable from the repo root
        paired_wilcoxon = None
    pairs = [(a, b) for a, b in (("ompl_prmstar", "ours_radius"), ("ompl_prmstar", "ours_knn"),
                                 ("ours_radius", "ours_knn")) if a in ratio and b in ratio]
    if paired_wilcoxon is not None and pairs:
        tests = [paired_wilcoxon([ratio[a][x] for x in maps], [ratio[b][x] for x in maps]) for a, b in pairs]
        _, padj = holm([t.p for t in tests])
        L.append(f"Paired Wilcoxon tests on the per-map median cost ratio (n = {len(maps)} maps, Holm over "
                 f"{len(pairs)} tests; r > 0 means the first planner has the higher cost):\n")
        L.append("| Comparison | p (Holm) | rank-biserial r | maps where the first is lower |")
        L.append("|---|---|---|---|")
        for (a, b), t, pa in zip(pairs, tests, padj):
            ps = "< 0.001" if pa < 0.001 else f"{pa:.3f}"
            lower = sum(ratio[a][x] < ratio[b][x] for x in maps)
            L.append(f"| {_LABEL[a]} vs {_LABEL[b]} | {ps} | {t.r:+.2f} | {lower}/{len(maps)} |")
        L.append("")

    if baseline:
        L.append("## Before / after the budget-mode fix\n")
        L.append("\"Before\" is the doubling budget mode (commit d3d427f run; constant `BASELINE_DOUBLING` in "
                 "the script, copied from that run). OMPL is unchanged, its row shows the run-to-run spread.\n")
        L.append("| Method | cost/L\\* before | cost/L\\* after | n reached before | n reached after | "
                 "checks before | checks after |")
        L.append("|---|---|---|---|---|---|---|")
        for m in methods:
            if m not in baseline:
                continue
            b = baseline[m]
            L.append(f"| {_LABEL[m]} | {b['ratio']:.4f} | {med(m, ratio, maps):.4f} | {b['n']:.0f} | "
                     f"{med(m, nsamp, maps):.0f} | {_fmt_k(b['checks'])} | {_fmt_k(med(m, checks, maps))} |")
        L.append("")
    L.append(_SUMMARY_TEXT)
    return "\n".join(L)


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=50, help="method seeds 0..S-1 (tuning range)")
    ap.add_argument("--budget", type=float, default=1.0, help="time budget per run, seconds")
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--maps-per-family", type=int, default=10)
    ap.add_argument("--out-dir", default="crosscheck")
    ap.add_argument("--summary-only", action="store_true",
                    help="rebuild prm_table.csv and prm_summary.md from an existing prm_runs.csv")
    ap.add_argument("--elapsed-s", type=float, default=None, help="with --summary-only: wall time of the run")
    a = ap.parse_args(argv)
    out = Path(a.out_dir)
    if a.summary_only:
        rows = read_runs(out / "prm_runs.csv")
        _write_csv(out / "prm_table.csv", summarize(rows))
        (out / "prm_summary.md").write_text(summary_markdown(rows, elapsed_s=a.elapsed_s, workers=a.workers))
        print(f"{len(rows)} runs -> {out}/prm_table.csv, {out}/prm_summary.md")
        return 0
    if not ompl_available():
        print("OMPL is not installed (pip install ompl; Linux/macOS/WSL2 only)")
        return 2
    t0 = time.perf_counter()
    rows = run_crosscheck(tuning_maps(a.maps_per_family), range(a.seeds), a.budget, workers=a.workers)
    elapsed = time.perf_counter() - t0
    _write_csv(out / "prm_runs.csv", rows)
    _write_csv(out / "prm_table.csv", summarize(rows))
    (out / "prm_summary.md").write_text(summary_markdown(rows, elapsed_s=elapsed, workers=a.workers))
    print(f"{len(rows)} runs in {elapsed:.0f} s -> {out}/prm_runs.csv, prm_table.csv, prm_summary.md")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
