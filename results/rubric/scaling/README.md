# WP5 current-code empirical scaling

Run from the repository root in a complete Python 3.12 environment:

```bash
OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src:. python -m analysis.rubric_scaling
OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src:. python -m pytest -q tests/test_rubric_scaling.py
```

The fixed protocol is `analysis/configs/rubric_scaling.json`; the implementation is `analysis/rubric_scaling.py`. This is a new local measurement of the **active** `src.visibility_graph`, `src.fpp`, `gcsplan.gcs.solve_gcs`, and `gcsplan.prm.prmstar` code. Archived E2/E3 designs in `analysis/profile_vg.py`, `profile_gcs.py`, `profile_prm.py`, `fig_vg.py`, `fig_gcs.py`, and `plots.py` informed stage names and fit cautions. Their numeric outputs were **not** reused. The active VG here is the team's naive graph builder, not the archived rotational-sweep VG.

## Controlled geometry and measurements

The generator creates nested sets of disjoint axis-aligned rectangles in a fixed 100×100 workspace, with fixed start `(5, 50)` and goal `(95, 50)`. The obstacle counts are 1, 2, 4, 8 and 16, giving exactly 4, 8, 16, 32 and 64 obstacle vertices. Three geometry seeds (2100–2102) move each rectangle by at most 0.5 units without changing size or topology; the same seed's smaller map is a prefix of its larger map. Each map/method has two timing repeats (120 geometry rows). VG and FPP use their active defaults; GCS uses CDT/mixed rounding with seed 1000; PRM* uses radius mode, gamma factor 1.1, and **300 fixed samples**. Every returned path is checked with the shared geometry kernel. A 30-second per-run limit keeps timeout and error rows rather than substituting time values.

The separate PRM* sample sweep fixes the 4-obstacle, seed-2100 map and varies `N={100,200,400,800}` with method seeds 1000–1002 (12 rows). This isolates roadmap-size work from the 1-second sampling budget used by benchmark30. The geometry sweep's fixed-300-sample PRM* collision-check count is diagnostic only: changing obstacles also changes free area and candidate geometry, so its near-flat/negative fitted slope against obstacle vertices is **not** a PRM* complexity exponent.

`runs.jsonl.gz` contains 132 raw rows: input and map hashes, seeds, repetition, status, validated path length, wall time, stage times, counters, source commit, dirty-worktree flag, environment and script/config hashes. `summary.csv` reports one median for each size and method (plus the PRM* sample sweep); `fits.json` records ordinary least-squares log–log fits of those medians. `runtime_loglog.pdf` plots VG graph-build time against graph vertices, FPP offline time against safe-box count, GCS total pipeline time against CDT regions, and **fixed-sample** PRM* runtime against sample count. `prm_operations_loglog.pdf` plots collision checks against fixed sample count. There were **132/132 valid paths**, no timeouts or errors. The completed run used one BLAS/OpenMP thread and recorded that setting in its environment.

## Theory beside observed finite-range slopes

| Method | Relevant code and expected growth | Observed log–log slope here |
| --- | --- | ---: |
| VG + A* | `build_visibility_graph` tests all vertex pairs; `free_segment` scans obstacles. On this constant-vertices-per-obstacle family, worst-case graph building is O(V²m) = O(n³), with O(V²) possible graph storage. A* adds graph search work after the build. | **3.00** for build time vs 6–66 graph vertices |
| FPP | `decompose_to_safe_boxes` constructs an O(m²) coordinate grid, scans obstacles, and enumerates axis-aligned rectangle candidates with prefix-sum occupancy checks (up to O(m⁴) candidates). `FPPPolygonalPlanner` builds overlap/line-graph relationships and optimizes representative points; query cost depends on the active box sequence. There is no single tight exponent for the full SciPy-driven pipeline from these data. | **2.18** for offline time vs 4–66 safe boxes |
| GCS | CDT region/edge counts determine relaxation model size; model assembly, Clarabel solve, and restriction solves have solver- and conditioning-dependent costs. An observed pipeline slope is not a conic solver worst-case bound. | **0.68** for total time vs 8–98 CDT regions |
| PRM* | Fixed-size radius-roadmap construction uses kd-tree neighbour search plus one collision check per candidate pair. Under regular 2D assumptions, expected candidates are on the order of N log N; A* query is O((N+E) log N), and roadmap storage O(N+E). | **1.17** for runtime and **1.25** for collision checks vs N=100–800 |

These are descriptive slopes from only four or five size medians on one geometry family and one machine. Small sizes include fixed overhead; geometry, solver conditioning, cache state and sampling affect timings. A high R² on a few points does **not** prove an asymptotic bound or a general performance ranking. The one-process timing protocol also differs from the frozen benchmark's fresh-process runs. No frozen B01–B30 result is changed or reused for these fits.

The existing FPP 25/100/400-box paper reproduction is in `results/fpp_scaling.csv` and Section 10 of the authored report. It supports discussion of line-graph growth and offline/online behavior, but it is a different safe-box-grid study with one seed and is **not** pooled into this current-code controlled sweep.
