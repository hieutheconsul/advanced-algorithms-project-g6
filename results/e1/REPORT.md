# E1: main comparison of VG, GCS and PRM\* on 273 maps

Owner: Toàn. Run 22–23/12/2026 (19:43–06:28), commit `7205ce8` (clean tree), config `experiments/configs/e1.yaml`.

> **Scope note.** On 23/12 the team scope on `main` changed to a 30-map benchmark with four methods, and E1 is not part of the final report under that scope. This file records the finished run; whether any of it goes into the report is still a team decision.

## Setup

| Item | Value |
|---|---|
| Maps | 270 generated (random convex and random non-convex with 50/100/200 obstacle vertices; maze with 6/10/14 cells per side; 30 maps per cell, seeds 1000–1029) + 3 hand-made traps |
| (a) Visibility graph + A\* | `vg_sweep`, reference length L\*, 5 timing repeats |
| (b) GCS | relaxation (LB) + mixed rounding (UB) on 4 covers: CDT, HM, trapezoid, boxes (`n_cells = 64`); 30 rounding seeds per map |
| (c) PRM\* | radius mode, 1.0 s build budget, 50 seeds per map |
| Machine | Apple M5 Max, macOS, one thread per run, a fresh process per run; versions in `env.json` |

Gap = (L − L\*)/L\*. *Correct* = path found on a feasible map, or no path on the infeasible one. *Offline* does not depend on the query (for PRM\* it is the fixed budget); *online* includes connecting start and goal, except for VG, whose graph build includes them. FPP is not in E1.

## Main findings

1. **All 47,775 runs finished** without errors or timeouts, and no returned path is shorter than L\*.
2. **GCS on exact covers usually finds the optimum.** CDT reaches L\* on 265 of the 270 generated maps and is the most reliable cover. Its worst gap is 9.83 % (random convex, size 100). HM uses about half the regions and is faster, but its worst gap is 18.30 %. All three exact covers reach L\* on every maze.
3. **The cover limits GCS quality.** Axis-aligned boxes do not cover all free space, so this variant never reaches L\* on a generated map (median gap up to 24.03 %). It also reports no path on 4 feasible maps, including `narrow_gap`.
4. **PRM\* is close to optimal in open space and weak in mazes.** The median gap is 0.40–0.62 % on random maps, but 21.67 % on size-14 mazes, where only 70.2 % of runs find a path within the budget.
5. **Time: no single winner.** VG has by far the fastest query (at most 0.13 ms median) once its graph is built. In total time, CDT is slower than VG at size 50, and faster at random size 200 and on mazes of size 10 and 14. Over all sizes together, the difference is significant only on mazes (Table 3).
6. **Infeasibility.** On `enclosed_goal` every method returns no path. This is a proof for VG and for GCS on exact covers. For boxes it holds only relative to the cover, and PRM\* cannot prove infeasibility at all.

## Results

<!-- GENERATED:BEGIN analysis/e1_report.py -->
Runs: 47775; not ok: 0; maps: 273; runs with length < L\* (rel. tol 1e-6): 0; paths returned on the infeasible map: 0.

### Table 1. Path quality and time

| Family | Size | Method | Correct (%) | Maps at L\* | Gap median [IQR] (%) | Gap max (%) | Regions | Offline (ms) | Online (ms) | Total (ms) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| random_convex | 50 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 15.0 | 0.025 | 15.1 |
| random_convex | 50 | gcs_cdt | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 70 | 3.7 | 26.8 | 30.6 |
| random_convex | 50 | gcs_hm | 100.0 | 29/30 | 0.00 [0.00, 0.00] | 1.27 | 38 | 3.2 | 21.9 | 25.2 |
| random_convex | 50 | gcs_trapezoid | 100.0 | 29/30 | 0.00 [0.00, 0.00] | 8.19 | 60 | 4.0 | 28.3 | 32.4 |
| random_convex | 50 | gcs_boxes | 96.7 | 0/30 | 5.25 [3.23, 11.86] | 46.76 | 114 | 91.5 | 1978 | 2067 |
| random_convex | 50 | prmstar | 100.0 | 0/30 | 0.52 [0.26, 0.81] | 3.63 | – | 1002 | 6.0 | 1008 |
| random_convex | 100 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 49.9 | 0.039 | 50.0 |
| random_convex | 100 | gcs_cdt | 100.0 | 29/30 | 0.00 [0.00, 0.00] | 9.83 | 136 | 6.8 | 51.2 | 57.9 |
| random_convex | 100 | gcs_hm | 100.0 | 28/30 | 0.00 [0.00, 0.00] | 18.30 | 69 | 5.6 | 42.2 | 47.9 |
| random_convex | 100 | gcs_trapezoid | 100.0 | 26/30 | 0.00 [0.00, 0.00] | 27.77 | 118 | 7.6 | 57.8 | 65.5 |
| random_convex | 100 | gcs_boxes | 100.0 | 0/30 | 9.90 [4.87, 22.46] | 69.49 | 157 | 106.7 | 2346 | 2459 |
| random_convex | 100 | prmstar | 100.0 | 0/30 | 0.57 [0.31, 0.83] | 11.15 | – | 1002 | 5.4 | 1008 |
| random_convex | 200 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 175.7 | 0.072 | 175.8 |
| random_convex | 200 | gcs_cdt | 100.0 | 29/30 | 0.00 [0.00, 0.00] | 1.74 | 274 | 13.1 | 111.3 | 124.5 |
| random_convex | 200 | gcs_hm | 100.0 | 29/30 | 0.00 [0.00, 0.00] | 5.76 | 131 | 10.3 | 96.1 | 106.4 |
| random_convex | 200 | gcs_trapezoid | 100.0 | 22/30 | 0.00 [0.00, 0.08] | 18.84 | 237 | 15.0 | 120.7 | 135.6 |
| random_convex | 200 | gcs_boxes | 100.0 | 0/30 | 24.03 [12.55, 34.81] | 75.10 | 214 | 124.2 | 2153 | 2270 |
| random_convex | 200 | prmstar | 100.0 | 0/30 | 0.62 [0.37, 1.02] | 3.01 | – | 1002 | 4.2 | 1007 |
| random_nonconvex | 50 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 15.9 | 0.024 | 16.0 |
| random_nonconvex | 50 | gcs_cdt | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 66 | 3.5 | 25.1 | 28.7 |
| random_nonconvex | 50 | gcs_hm | 100.0 | 27/30 | 0.00 [0.00, 0.00] | 2.35 | 32 | 2.9 | 20.1 | 22.9 |
| random_nonconvex | 50 | gcs_trapezoid | 100.0 | 28/30 | 0.00 [0.00, 0.00] | 14.82 | 58 | 3.9 | 26.9 | 30.7 |
| random_nonconvex | 50 | gcs_boxes | 96.7 | 0/30 | 5.20 [2.35, 14.13] | 40.60 | 102 | 82.6 | 1838 | 1926 |
| random_nonconvex | 50 | prmstar | 100.0 | 1/30 | 0.45 [0.27, 0.64] | 2.49 | – | 1003 | 5.9 | 1008 |
| random_nonconvex | 100 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 52.9 | 0.038 | 52.9 |
| random_nonconvex | 100 | gcs_cdt | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 128 | 6.4 | 46.1 | 52.5 |
| random_nonconvex | 100 | gcs_hm | 100.0 | 28/30 | 0.00 [0.00, 0.00] | 0.69 | 59 | 5.0 | 34.1 | 39.1 |
| random_nonconvex | 100 | gcs_trapezoid | 100.0 | 27/30 | 0.00 [0.00, 0.00] | 15.47 | 114 | 7.3 | 50.8 | 58.2 |
| random_nonconvex | 100 | gcs_boxes | 96.7 | 0/30 | 12.75 [5.65, 18.28] | 38.20 | 128 | 94.1 | 1816 | 1913 |
| random_nonconvex | 100 | prmstar | 100.0 | 1/30 | 0.40 [0.29, 0.64] | 2.36 | – | 1002 | 4.2 | 1007 |
| random_nonconvex | 200 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 184.3 | 0.076 | 184.4 |
| random_nonconvex | 200 | gcs_cdt | 100.0 | 27/30 | 0.00 [0.00, 0.00] | 2.37 | 254 | 12.2 | 94.7 | 106.9 |
| random_nonconvex | 200 | gcs_hm | 100.0 | 26/30 | 0.00 [0.00, 0.00] | 2.37 | 106 | 9.1 | 72.0 | 81.1 |
| random_nonconvex | 200 | gcs_trapezoid | 100.0 | 20/30 | 0.00 [0.00, 2.32] | 18.13 | 227 | 14.3 | 110.5 | 124.9 |
| random_nonconvex | 200 | gcs_boxes | 100.0 | 0/30 | 11.55 [6.06, 22.70] | 43.39 | 180 | 118.7 | 2430 | 2543 |
| random_nonconvex | 200 | prmstar | 100.0 | 0/30 | 0.48 [0.25, 0.72] | 3.40 | – | 1003 | 3.5 | 1006 |
| maze | 6 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 14.8 | 0.029 | 14.9 |
| maze | 6 | gcs_cdt | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 46 | 2.7 | 14.2 | 16.9 |
| maze | 6 | gcs_hm | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 22 | 2.3 | 10.2 | 12.5 |
| maze | 6 | gcs_trapezoid | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 22 | 1.7 | 9.7 | 11.4 |
| maze | 6 | gcs_boxes | 100.0 | 0/30 | 1.66 [1.15, 2.32] | 5.48 | 20 | 7.8 | 9.7 | 17.6 |
| maze | 6 | prmstar | 100.0 | 0/30 | 2.67 [1.50, 4.04] | 9.92 | – | 1008 | 4.6 | 1013 |
| maze | 10 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 116.6 | 0.063 | 116.7 |
| maze | 10 | gcs_cdt | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 136 | 7.0 | 31.4 | 38.6 |
| maze | 10 | gcs_hm | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 62 | 5.5 | 17.5 | 23.0 |
| maze | 10 | gcs_trapezoid | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 63 | 4.2 | 16.6 | 20.9 |
| maze | 10 | gcs_boxes | 100.0 | 0/30 | 3.23 [2.13, 4.30] | 5.98 | 58 | 17.9 | 15.6 | 33.8 |
| maze | 10 | prmstar | 100.0 | 0/30 | 7.97 [6.56, 10.48] | 19.14 | – | 1022 | 1.2 | 1023 |
| maze | 14 | vg_sweep | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | – | 460.1 | 0.128 | 460.2 |
| maze | 14 | gcs_cdt | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 268 | 13.3 | 62.3 | 75.0 |
| maze | 14 | gcs_hm | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 123 | 10.4 | 30.0 | 40.3 |
| maze | 14 | gcs_trapezoid | 100.0 | 30/30 | 0.00 [0.00, 0.00] | 0.00 | 124 | 7.9 | 28.9 | 37.1 |
| maze | 14 | gcs_boxes | 100.0 | 0/30 | 6.48 [5.69, 7.16] | 8.83 | 114 | 33.3 | 26.0 | 59.4 |
| maze | 14 | prmstar | 70.2 | 0/30 | 21.67 [20.06, 25.44] | 40.57 | – | 1040 | 0.396 | 1040 |
| trap | enclosed_goal | vg_sweep | 100.0 | – | – | – | – | 2.4 | 0.017 | 2.4 |
| trap | enclosed_goal | gcs_cdt | 100.0 | – | – | – | 14 | 1.2 | 0.050 | 1.2 |
| trap | enclosed_goal | gcs_hm | 100.0 | – | – | – | 5 | 1.0 | 0.040 | 1.1 |
| trap | enclosed_goal | gcs_trapezoid | 100.0 | – | – | – | 5 | 0.659 | 0.041 | 0.698 |
| trap | enclosed_goal | gcs_boxes | 100.0 | – | – | – | 5 | 3.5 | 0.027 | 3.5 |
| trap | enclosed_goal | prmstar | 100.0 | – | – | – | – | 1003 | 0.002 | 1003 |
| trap | narrow_gap | vg_sweep | 100.0 | 1/1 | 0.00 | 0.00 | – | 1.1 | 0.013 | 1.1 |
| trap | narrow_gap | gcs_cdt | 100.0 | 1/1 | 0.00 | 0.00 | 10 | 0.955 | 8.1 | 9.0 |
| trap | narrow_gap | gcs_hm | 100.0 | 1/1 | 0.00 | 0.00 | 3 | 0.810 | 7.4 | 8.2 |
| trap | narrow_gap | gcs_trapezoid | 100.0 | 1/1 | 0.00 | 0.00 | 3 | 0.497 | 7.4 | 7.9 |
| trap | narrow_gap | gcs_boxes | 0.0 | 0/1 | no path | – | 2 | 2.1 | 0.025 | 2.1 |
| trap | narrow_gap | prmstar | 100.0 | 0/1 | 0.37 | 0.84 | – | 1003 | 8.3 | 1011 |
| trap | spiral | vg_sweep | 100.0 | 1/1 | 0.00 | 0.00 | – | 8.6 | 0.025 | 8.6 |
| trap | spiral | gcs_cdt | 100.0 | 1/1 | 0.00 | 0.00 | 30 | 2.0 | 11.6 | 13.6 |
| trap | spiral | gcs_hm | 100.0 | 1/1 | 0.00 | 0.00 | 16 | 1.7 | 9.6 | 11.3 |
| trap | spiral | gcs_trapezoid | 100.0 | 1/1 | 0.00 | 0.00 | 15 | 1.3 | 9.2 | 10.5 |
| trap | spiral | gcs_boxes | 100.0 | 0/1 | 6.68 | 6.68 | 15 | 6.7 | 9.9 | 16.6 |
| trap | spiral | prmstar | 100.0 | 0/1 | 4.48 | 6.61 | – | 1004 | 4.0 | 1008 |

### Table 2. GCS relaxation: certified gap (UB − LB)/LB, median over maps (%)

| Family | Size | CDT | HM | Trapezoid | Boxes | Box runs with LB > L\* |
|---|---|---:|---:|---:|---:|---:|
| random_convex | 50 | 1.16 | 2.08 | 2.48 | 10.67 | 0/900 |
| random_convex | 100 | 1.40 | 2.27 | 2.19 | 15.27 | 0/900 |
| random_convex | 200 | 0.82 | 1.10 | 1.66 | 26.94 | 90/900 |
| random_nonconvex | 50 | 1.00 | 1.41 | 1.59 | 9.26 | 0/900 |
| random_nonconvex | 100 | 1.53 | 1.73 | 1.97 | 16.65 | 0/900 |
| random_nonconvex | 200 | 1.04 | 1.38 | 2.19 | 13.52 | 0/900 |
| maze | 6 | 0.00 | 0.00 | 0.00 | 0.00 | 900/900 |
| maze | 10 | 0.00 | 0.00 | 0.00 | 0.00 | 900/900 |
| maze | 14 | 0.00 | 0.00 | 0.00 | 0.00 | 900/900 |

Runs with LB > L\* on the exact covers (CDT, HM, trapezoid): 0.

### Table 3. Paired Wilcoxon tests across maps (Holm over all rows)

| Metric | Family | a | b | Maps | Non-zero pairs | Median a | Median b | p (Holm) | r |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| gap | random_convex | prmstar | gcs_cdt | 90 | 90 | 0.56 % | 0.00 % | p<0.001 | +0.94 |
| gap | random_convex | gcs_hm | gcs_cdt | 90 | 4 | 0.00 % | 0.00 % | p=0.500 | +1.00 |
| gap | random_convex | gcs_trapezoid | gcs_cdt | 90 | 14 | 0.00 % | 0.00 % | p=0.006 | +0.92 |
| gap | random_convex | gcs_boxes | gcs_cdt | 90 | 90 | 11.65 % | 0.00 % | p<0.001 | +1.00 |
| gap | random_nonconvex | prmstar | gcs_cdt | 90 | 88 | 0.44 % | 0.00 % | p<0.001 | +0.94 |
| gap | random_nonconvex | gcs_hm | gcs_cdt | 90 | 6 | 0.00 % | 0.00 % | p=0.188 | +1.00 |
| gap | random_nonconvex | gcs_trapezoid | gcs_cdt | 90 | 16 | 0.00 % | 0.00 % | p=0.003 | +0.91 |
| gap | random_nonconvex | gcs_boxes | gcs_cdt | 90 | 90 | 9.04 % | 0.00 % | p<0.001 | +1.00 |
| gap | maze | prmstar | gcs_cdt | 90 | 90 | 7.97 % | 0.00 % | p<0.001 | +1.00 |
| gap | maze | gcs_hm | gcs_cdt | 90 | 0 | 0.00 % | 0.00 % | p=1.000 | +0.00 |
| gap | maze | gcs_trapezoid | gcs_cdt | 90 | 0 | 0.00 % | 0.00 % | p=1.000 | +0.00 |
| gap | maze | gcs_boxes | gcs_cdt | 90 | 90 | 3.44 % | 0.00 % | p<0.001 | +1.00 |
| total | random_convex | gcs_cdt | vg_sweep | 90 | 90 | 57.9 ms | 50.0 ms | p=1.000 | -0.11 |
| total | random_nonconvex | gcs_cdt | vg_sweep | 90 | 90 | 52.5 ms | 52.9 ms | p=0.231 | -0.24 |
| total | maze | gcs_cdt | vg_sweep | 90 | 90 | 38.6 ms | 116.7 ms | p<0.001 | -0.83 |
<!-- GENERATED:END -->

r is the matched-pairs rank-biserial correlation; r > 0 means a is larger (worse) than b. The three sizes of a family are pooled, giving 90 maps.

## Limits of these results

- **Box lower bounds are not bounds on L\*.** They bound the best path *inside the box cover*, which can be longer than L\*: LB exceeds L\* by up to 29.8 %. Only the exact covers give a certified gap against L\*.
- **The mazes are perfect mazes.** Their region graph is a tree, so the zero relaxation gap there is expected and is not evidence of a tight relaxation in general.
- **PRM\* depends on the budget.** Its total time is about 1 s by design, so it should not be ranked by time against the other methods. Its maze results are for 1 s of this Python implementation.
- **Table 1 gaps** use one median per map. "No path" would appear if the median run failed; "Gap max" covers only the runs that found a path.
- **Tests.** The 15 comparisons were chosen after the run was configured and were not preregistered. HM and CDT differ on few maps (10 of 270), so a non-significant result does not show that they are equal.
- **Timing.** Runs were sequential, but it was not verified that the machine was idle throughout; a few light commands ran during the first hour.
- `vg_sweep` is the reference, so its zero gap is by definition. Its correctness rests on the separate checks against the naive graph and pyvisgraph.

## Reproduce

```bash
.venv/bin/python experiments/run.py experiments/configs/e1.yaml > /dev/null   # about 11 h, resumable
.venv/bin/python analysis/e1_report.py                                       # tables in this file, summary.csv, tests.csv
```

Raw data: `runs.jsonl.gz` (one JSON row per run). The script reads it directly when `runs.jsonl` is absent.
