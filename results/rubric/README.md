# Rubric WP1: existing benchmark postprocessing

Recreate the three CSV files from the frozen benchmark without running any planner:

```bash
python3 -m analysis.rubric_wp1
python3 -m unittest discover -s tests -p test_rubric_wp1.py -v
```

**Inputs and provenance.** The only measurement input is `results/benchmark30/runs.jsonl.gz` (2,700 distinct run IDs, 30 maps, one config hash `17b363e1094f0a67`). All rows identify clean source commit `73d9bbbb803017d950dfe1ff2394db265b1ece6f`. `results/benchmark30/env.json` records Apple M5 Max, macOS 27.3, CPython 3.12.15 and library/solver versions. The run settings are in `experiments/configs/benchmark30.yaml`: five VG and FPP repeats, 30 GCS seeds, and 50 PRM* seeds per map. M01–M04 are not in these outputs. The script applies the existing `analysis.benchmark30_report.checks` validation before writing anything.

## Output definitions

`benchmark_metrics.csv` and `benchmark_memory.csv` each have **120 method-by-map rows** and **12 method-by-group rows**. `map=ALL` identifies a group row. Each map row takes median, Q1 and Q3 over its runs; each group row first takes one median per map, then median, Q1 and Q3 over the ten map values. IQR is Q3 minus Q1, using `analysis.stats.median_iqr` (linear percentile interpolation). `successes/runs` and `success_pct` retain all attempts, including failures. Length, gap, timing and counters are summarized only where recorded; missing values are `N/A`, never zero. Offline, online and total time are milliseconds; total is **offline + online within each run**, before aggregation. Length is in map coordinate units. Gap is `100 × (length − VG L*) / (VG L*)`, where `L*` is the minimum of the five matching VG repeats, as in `analysis.benchmark30_report.load`.

The memory file reports `peak_rss_bytes` and `peak_rss_mib` (MiB = bytes / 2^20) from every run. This is the **child process's peak resident set size**: it includes interpreter, imports, method and libraries. It is not incremental algorithm memory and should not be interpreted as a machine-independent space-complexity measurement. `tracemalloc_peak_bytes` was not collected (`tracemalloc: false` in the config).

## Counter availability

| Method | Collision checks | Expanded nodes | Regions | Other context |
| --- | --- | --- | --- | --- |
| `vg_hieu` | N/A | N/A | N/A | `n_nodes`, `n_edges` recorded; active baseline has no work counters. |
| `fpp_thu` | N/A | N/A | Safe-box count | `n_nodes`, `n_edges` recorded. |
| `gcs` | N/A | N/A | CDT triangle count | `n_edges`, candidate/trial counts recorded; these are not collision checks. |
| `prmstar` | Segment-kernel calls | A* non-stale pops | N/A | Samples, candidate pairs and roadmap edges recorded. |

The PRM* counter values are summarized directly from its 1,500 runs. An absent counter for another method means **not recorded or not applicable**, not zero work. GCS rounding trials are not A* expansions. The script stops if a counter expected for PRM*, FPP or GCS is absent.

## Predeclared comparison families

`comparison_tests.csv` contains six **two-sided paired Wilcoxon** comparisons across the same 30 maps. Each map contributes one median per method; repeated runs and seeds on a map are not independent environments. Within each family, Holm step-down adjusts the three p-values. Zero paired differences are excluded from ranking; tied nonzero absolute differences receive midranks through `analysis.stats.paired_wilcoxon`. The matched-pairs rank-biserial effect size is positive when method A has a **larger** value than method B.

1. `quality_gap_vs_vg`: FPP, GCS, and PRM* each versus VG. Length gaps within the report's existing relative tolerance `1e-6` are treated as ties **for testing only**. The metrics CSV preserves the unrounded measured gaps.
2. `total_time_nonbudgeted`: FPP versus VG, GCS versus VG, and GCS versus FPP. PRM* is excluded because its 1.0-second sampling budget is a protocol setting; a speed-superiority test against early-stopping planners would be misleading.

These tests describe paired observations on this small rectangular-map set. A rejected null is not a general superiority guarantee. The three groups have different map geometry, and pooled tests can hide group-specific reversals. All methods succeeded in every recorded run, so a success-rate comparison has no variation to test.

## Data not recoverable here

No raw row contains time to first solution, incumbent cost history, path coordinates, clearance, or smoothness. Those fields are not inferred from final path length, total time, waypoints, or validity flags. This WP1 output does not amend the final report or archived E2/E3 studies.

WP3 is a separate planner evaluation; see [ANYTIME.md](ANYTIME.md). Its new observations are not part of the frozen 2,700-run benchmark.

WP4 explores PRM* connection-radius sensitivity on M01–M03; see [PRM_GAMMA.md](PRM_GAMMA.md). It is separate from the frozen reporting maps.

WP5 measures active-code scaling and profiles; see [scaling/README.md](scaling/README.md) and [profiles/README.md](profiles/README.md).
