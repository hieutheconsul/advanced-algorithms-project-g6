# WP3: observed feasible incumbents

This is a **separate evaluation**, not a reconstruction of `results/benchmark30/`. It uses B01 (simple), B11 (cluttered), and B21 (narrow), with randomized seeds 1000 and 1001. VG and FPP each run once per map; GCS and PRM* each run twice per map: **18 actual runs**. The map IDs, seeds, checkpoints, and limits are constants in `analysis/rubric_anytime.py`, fixed before the run. No comparative significance or superiority claim is supported by this subset.
Runs execute sequentially in one Python process, so imports, solver initialization, and caches can affect timings differently from the fresh-process benchmark. Do not compare these runtimes directly with benchmark30.

## Reproduce

Use a complete Python 3.12 environment with the repository's `requirements.txt` installed. From the repository root:

```bash
PYTHONPATH=src:. python -m analysis.rubric_anytime
PYTHONPATH=src:. python -m pytest -q tests/test_rubric_anytime.py
```

The execution here used a temporary Python 3.12.14 environment at `/tmp/wp3venv` with the required planner and plotting packages. Each JSONL row records the actual environment and package versions, source commit, dirty-worktree flag, and SHA-256 hashes of the modified observation sources. The source commit was `d9062b48c578bd601497fef8474335787581484f`; the worktree was dirty because WP3 instrumentation and earlier report/WP1 files are uncommitted. The recorded machine is macOS arm64 (processor reported as `arm` by Python). The JSONL also records map file hashes.

## Observation rules

- `first_solution_s` is elapsed `perf_counter` wall time from entry into the method evaluation to completion of shared-geometry validation of the **first actual collision-free path**. `null` means no feasible incumbent was observed. Offline decomposition, graph construction, relaxation, connectivity and lower bounds never count as paths.
- VG: the graph is built, then A* yields one terminal path. It is not an anytime planner here.
- FPP: the direct path in a common safe box, or the first optimized polygonal curve, is observed; later box-insertion improvements can create new incumbents. It usually terminates quickly and is only incrementally improving during that short refinement phase.
- GCS: only a successful, improving convex restriction in mixed rounding is observed. The relaxation lower bound is not a feasible incumbent. Rounding may improve a candidate until its early stop or trial limit; there is no incumbent during relaxation.
- PRM*: this evaluation supplies an optional hook to its existing incremental roadmap growth. When a completed batch crosses a scheduled checkpoint, **actual A*** is run on the current graph, including disconnected graphs. A union-find connection alone is not counted. Checkpoint queries run synchronously during the 1.0-second growth deadline; their measured overhead is included in growth wall time and recorded in `checkpoint_searches` and `checkpoint_search_overhead_s`. The growth deadline can overrun by the current completed chunk/search; the ordinary terminal A* also runs after growth and its query time is recorded separately. The 5-second common cap covers both. Thus the separate protocol has more searches and usually fewer samples than the original 1.0-second benchmark protocol; the original `prm_star` behavior with no hook is unchanged.
- The common per-method wall limit is 5.0 seconds, with checkpoints at 0.05, 0.1, 0.25, 0.5, 0.75, 1.0, 2.0 and 5.0 seconds. A checkpoint is a reporting time, not a promise that a search completed at precisely that time. Observations are never assigned to earlier checkpoints. If a method terminates early, its incumbent is carried forward as *available* at later reporting checkpoints; `termination_s` remains its actual runtime. Unused budget is never added to runtime. The 5-second limit is enforced with a Unix wall timer; incomplete runs retain any observed incumbents and have `time_limit` status.

## Outputs and interpretation

- `anytime.jsonl.gz`: one record per run (18 rows), with all improving validated incumbents, actual elapsed timestamps, PRM* checkpoint searches and overhead, first-solution time, termination time, status, seed, map hash, commit, source hashes, and environment.
- `cost_time.csv`: one row per run/checkpoint (144 rows), with incumbent length in map coordinate units or `N/A`, a feasibility indicator, and actual termination time. `N/A` means no feasible incumbent was **observed by that checkpoint**, not zero cost or proof of infeasibility.
- `report/figures/rubric_cost_time.pdf`: one panel per map, showing the median observed feasible length at each checkpoint. Medians condition on feasible runs; absent values are omitted, so consult the CSV for feasibility counts. With only two randomized seeds and one map per family, the figure is descriptive.

All observed paths are rechecked against `src.geometry.free_segment` and correct start/goal endpoints before recording. A candidate that fails that check is rejected and counted. The observer and validation overhead are part of elapsed wall time. No true time to first solution can be recovered from the old benchmark logs; these values come only from this new protocol. These hooks expose genuine incumbent times without changing the search logic, but VG itself remains single-solution and cannot provide intermediate improvements without an algorithmic change.
All four methods support a genuine *first-solution* timestamp under this protocol. VG requires an algorithmic change to provide any incumbent before its terminal A* result; PRM* requires the separate checkpoint searches used here to expose paths during roadmap growth.
