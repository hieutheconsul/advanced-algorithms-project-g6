# WP4: exploratory PRM* connection-radius sensitivity

The predeclared protocol is `analysis/configs/prm_gamma.json`. It uses **M01_simple, M02_cluttered, and M03_narrow_passage**, which are sanity/exploration maps outside the frozen B01–B30 reporting set. Every map uses the same **50 fixed seeds (1000–1049)** at gamma factors **1.0, 1.1, and 1.5**, for 450 planned fresh-process runs. The execution order rotates gamma by seed to reduce a fixed order effect. Every run uses the active `gcsplan.prm.prmstar.prm_star` radius mode with 100 initial samples and the original **1.0-second roadmap-growth budget**; no WP3 checkpoint hook is passed. The source revision and source/config hashes are recorded in every row.

`gamma_factor` multiplies the PRM* connection-radius constant `gamma_star(free_area, 2)`. Varying it tests **connection-radius sensitivity**: larger radii may add candidate edges and collision checks but may also leave less of the fixed time budget for sampling. This is **not component-removal ablation**. If literal ablation is required, a safe interpretable next experiment would disable the union-find connectivity precheck while retaining the same roadmap and always running A*. That removes a query-time shortcut and should affect disconnected-query work, not path feasibility or quality. It is not implemented or included in this sweep. Comparing radius mode with the existing `knn` mode would be a connection-rule variant, also not literal removal.

## Reproduce

From the repository root, in a Python 3.12 environment with the repository dependencies:

```bash
PYTHONPATH=src:. python -m analysis.prm_gamma
PYTHONPATH=src:. python -m pytest -q tests/test_prm_gamma.py
```

The driver uses one fresh, single-threaded child process per run (`OMP_NUM_THREADS`, `MKL_NUM_THREADS`, and `OPENBLAS_NUM_THREADS` set to 1). An outer **15-second** process timeout retains a timeout row. It records both planner timing and parent elapsed time including child startup. `peak_rss_bytes` is the child process's peak resident set size, including interpreter and imports; it is not incremental PRM* memory. The 1.0-second budget governs roadmap growth, and the final A* query occurs after growth, just as in the frozen benchmark protocol.

## Outputs and analysis rules

- `prm_gamma.jsonl.gz`: one row per attempted map/seed/gamma run, including success, path length, gap to same-map VG length, samples, edges, collision checks, expanded nodes, build/query/total time, wall time, peak RSS, status, revision, config/source/map hashes, and environment. Failed and timed-out rows have explicit `null` metrics, never fabricated zeros.
- `prm_gamma_summary.csv`: method-by-map success counts/rates and Q1/median/Q3 of available measurements. Gap and length summaries condition on successful paths; success rates retain every attempt in the denominator.
- `prm_gamma_comparisons.csv`: predeclared two-sided exact sign tests of paired **map-level** success rates and median successful gaps, with ties excluded, Holm adjustment within each three-comparison family, and a signed win-loss effect `(wins−losses)/nonzero_maps`. Positive deltas mean gamma A is larger than gamma B. The same 50 seeds are paired within each map, but seeds on one map are not treated as independent environments. With only three maps, these tests are very low-powered and descriptive; no claim of superiority follows.
- `report/figures/rubric_prm_gamma.pdf`: per-map success, median successful gap, and median collision-check panels. This is exploratory sensitivity evidence, not an independent frozen test.

`gap_to_vg_pct = 100 × (PRM path length − VG path length) / VG path length`. VG is solved once per map using the active `src.visibility_graph` implementation. A failed PRM query has no path length or gap (`null`), rather than a zero gap. This exploration does not choose a best gamma for, or alter, the original B01–B30 benchmark and does not edit the final report.

## Completed run

The run produced **450/450 rows**, exactly 50 for each of the nine map–gamma cells. All 450 returned a validated path; there were no timeouts or errors. The nine summary rows and six comparison rows were generated from these attempts. All six Holm-adjusted map-level comparison p-values are **1.0**; the three-map dataset supports no superiority claim. The median successful gap to VG ranges from approximately **0.186% to 0.437%** across cells, while the number of samples generally decreases at gamma 1.5 because more radius-edge work consumes the fixed growth budget. These are observations on M01–M03 only, not an independent benchmark result.

The run recorded source commit `d9062b48c578bd601497fef8474335787581484f` with a dirty worktree; exact modified-source hashes, macOS arm64 hardware, Python and dependency versions are in every JSONL row. The temporary execution environment used Python 3.12.14. The source hashes were checked against the local files after the run.
