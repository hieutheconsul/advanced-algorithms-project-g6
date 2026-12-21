# PRM* cross-check: OMPL `PRMstar` vs ours (W4-C2)

The numbers below come from `crosscheck/prm_runs.csv` and `crosscheck/prm_table.csv`. To regenerate them:

```bash
OMP_NUM_THREADS=1 .venv/bin/python -m gcsplan.crosscheck.prm_ompl --seeds 50 --budget 1.0 --workers 5
```

The run took 620 s for 3000 runs. The statistics were computed with `analysis/stats.py`: the median over seeds for each map first, then a paired Wilcoxon test across the 20 maps, then Holm.

## Set-up

| Item | Value |
|---|---|
| Maps | 20 tuning maps: `random_convex` and `random_nonconvex`, size 40, instance seeds 0–9 |
| Seeds | Method seeds 0–49 (tuning range), so 50 seeds per map and method. No reporting seeds were used. |
| Budget | 1.0 s wall-clock per run, the same for every planner. Each planner runs on one thread with its callbacks in Python. |
| OMPL | `ompl==2.0.3` (pip wheel, macOS arm64, Python 3.12), `og.PRMstar` in `RealVectorStateSpace(2)` with the map's bounds box |
| Validity (OMPL) | Our kernel's point rule: inside the closed box and not strictly inside any obstacle (`_pip_xy`, relative eps) |
| Motion (OMPL) | A custom `MotionValidator` that calls our `segment_is_free` rule. One `checkMotion` is one exact kernel call, with no discretisation. |
| Objective | `PathLengthOptimizationObjective`. The default cost threshold means the whole budget is used. The path is not simplified. |
| Ours | `prm_star(..., budget_s=1.0, rng=default_rng(seed))`, run in two modes: `radius` (γ = 1.1·γ\*) and `knn` (k_PRM = 2e) |
| L\* | `visgraph.oracle.optimal_length` (sweep visibility graph + A\*) |
| Machine | Developer laptop shared with other jobs; 5 worker processes. **These are not official timings.** Only the cost ratios matter here. |

## Results (cost / L\*: median over seeds per map, then median [IQR] across maps)

| Method | All 20 maps | convex (10) | non-convex (10) | Success | Median n reached | Median collision checks |
|---|---|---|---|---|---|---|
| OMPL PRMstar | 1.0081 [1.0046–1.0107] | 1.0085 | 1.0064 | 100% | 4470 | 131k |
| ours, radius | 1.0110 [1.0072–1.0141] | 1.0113 | 1.0093 | 100% | 3200 | 220k |
| ours, knn | 1.0103 [1.0067–1.0136] | 1.0106 | 1.0093 | 100% | 3200 | 158k |

The collision-check counts for our planner include the abandoned last round (`collision_checks_total`).

Paired Wilcoxon tests across maps (n = 20, Holm over 3 tests):

| Comparison | p (Holm) | rank-biserial r |
|---|---|---|
| OMPL vs ours-radius | < 0.001 | −1.00 (OMPL has a lower cost on every map) |
| OMPL vs ours-knn | < 0.001 | −1.00 |
| ours-radius vs ours-knn | 0.003 | +0.72 (knn slightly better) |

**Verdict.** All three planners reach the goal on every run. The medians are in the same range: on every map, each planner's median is within 4% of L\*. Single runs range from 1.0001 to 1.20 × L\*. OMPL has the lowest median on all 20 maps, but only by about 0.25 percentage points of L\*. The reasons are listed below. No sign of a bug: the smallest ratio of any run is 1.0001, so no run is below L\* (that would point to a validity error), and the gap between planners is the size you would expect from the difference in sample counts.

## Why OMPL is slightly better at equal time

1. **More samples in the same budget (the main cause).** OMPL grows one roadmap incrementally and keeps every sample it draws. Its median is about 4470 milestones in 1 s. Our budget mode rebuilds from scratch at n = 100, 200, …, 3200, 6400 (Plan W3-C3). The 6400 round does not finish in 1 s, so it is thrown away and the 3200 roadmap is queried. That costs about 30% of the budget. PRM\* cost falls with n, so a larger n gives a shorter path. A fix to consider: keep the round that was in progress as an incremental extension, or use a finer growth factor such as ×1.5.
2. **γ and k vs r.** OMPL's `PRMstar` is the k-nearest variant with k(n) = ⌈k_PRM log n⌉ and k_PRM = e(1 + 1/d) = 1.5e. That is exactly the critical constant from Karaman & Frazzoli. Our knn mode uses 2e and our default radius mode uses r(n) = 1.1·γ\*(log N / N)^{1/2}, with γ\* computed from μ(X_free). Both of our settings make more candidate edges per vertex, so they spend more collision checks per sample: 220k (radius) and 158k (knn) against 131k for OMPL, for fewer samples. At a fixed time budget a denser graph means fewer samples. At a fixed n a denser graph means a slightly better path. With these maps and this budget, the extra samples matter more.
3. **Radius vs knn in our code.** On these maps the radius mode gives more candidates per vertex than knn with 2e, at the same n = 3200. It costs about 40% more checks and gives a slightly worse ratio, because those checks run in the last, abandoned round and cut it short. The difference is small (r = 0.72, about 0.07 pp).
4. **Other differences that do not change the result.** OMPL interleaves `growRoadmap` with random-bounce `expandRoadmap` phases. It uses a GNAT nearest-neighbour structure where we use a scipy kd-tree. It also checks the query while the roadmap grows. These change the speed, not the asymptotic behaviour.

## Notes

* OMPL's own RNG is seeded with `RNG.setSeed(seed + 1)`. A time-budget run is not bit-reproducible in either library, so the comparison is about distributions, not single runs.
* The nanobind bindings in OMPL 2.0.3 print "leaked …" warnings when the interpreter exits. They are harmless.
* 50 seeds fit within the time available (about 10 min with 5 workers), so the seed count was not reduced.
