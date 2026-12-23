# E1: proposed material for the Results section

Status: proposal by Toàn, not yet agreed by the team. The scope on `main` (23/12) leaves E1 out of the final report, so this text may be used only if the team agrees. Full tables, tests and limits: `REPORT.md`.

## What to use

| Priority | Item | Why |
|---|---|---|
| 1 | Table A and the text below | The three methods on general polygons, with 30 maps per setting |
| 2 | Table B | Supports the choice of one fixed GCS cover (CDT) for the 30-map benchmark |
| 3 | The PRM\* and time tests (Table 3 of `REPORT.md`) | Statistical support for findings 2 and 3 |
| Leave out | Box-cover lower bounds; maze relaxation gap | The first do not bound L\*; the second is zero because the mazes are trees |

E1 does not contain FPP, so it adds to the common 30-map comparison and cannot replace it.

## Tables

<!-- GENERATED:BEGIN analysis/e1_report.py -->
**Table A.** VG, GCS (CDT cover) and PRM\*, 30 maps per row. Times are medians of offline + online.

| Family | Size | VG time (ms) | GCS maps at L\* | GCS worst gap (%) | GCS time (ms) | PRM\* runs with a path (%) | PRM\* gap, median [IQR] (%) |
|---|---:|---:|---:|---:|---:|---:|---:|
| random_convex | 50 | 15.1 | 30/30 | 0.00 | 30.6 | 100.0 | 0.52 [0.26, 0.81] |
| random_convex | 100 | 50.0 | 29/30 | 9.83 | 57.9 | 100.0 | 0.57 [0.31, 0.83] |
| random_convex | 200 | 175.8 | 29/30 | 1.74 | 124.5 | 100.0 | 0.62 [0.37, 1.02] |
| random_nonconvex | 50 | 16.0 | 30/30 | 0.00 | 28.7 | 100.0 | 0.45 [0.27, 0.64] |
| random_nonconvex | 100 | 52.9 | 30/30 | 0.00 | 52.5 | 100.0 | 0.40 [0.29, 0.64] |
| random_nonconvex | 200 | 184.4 | 27/30 | 2.37 | 106.9 | 100.0 | 0.48 [0.25, 0.72] |
| maze | 6 | 14.9 | 30/30 | 0.00 | 16.9 | 100.0 | 2.67 [1.50, 4.04] |
| maze | 10 | 116.7 | 30/30 | 0.00 | 38.6 | 100.0 | 7.97 [6.56, 10.48] |
| maze | 14 | 460.2 | 30/30 | 0.00 | 75.0 | 70.2 | 21.67 [20.06, 25.44] |

**Table B.** GCS covers over the 270 generated maps.

| Cover | Maps at L\* | Worst gap (%) | Maps with no path found |
|---|---:|---:|---:|
| cdt | 265/270 | 9.83 | 0 |
| hm | 257/270 | 18.30 | 0 |
| trapezoid | 242/270 | 27.77 | 0 |
| boxes | 0/270 | 75.10 | 3 |
<!-- GENERATED:END -->

## Draft text (Markdown, ready to edit)

> **General polygonal maps.** We also compared the visibility graph (VG), GCS and PRM\* on 270 generated maps with random convex obstacles, random non-convex obstacles and mazes, using 30 maps per setting. GCS used 30 rounding seeds per map, and PRM\* used 50 seeds per map with a build budget of 1 s. All values are medians over maps, after taking the median over seeds on each map. The VG length is the reference optimum L\*. All 47,775 runs finished, including the runs on three hand-made trap maps, and no returned path was shorter than L\*.
>
> **Path quality.** GCS with a constrained Delaunay cover reached L\* on 265 of 270 maps, with a worst gap of 9.83 %. PRM\* had a median gap of 0.40–0.62 % on the random maps. On mazes its gap grew with size, from 2.67 % to 21.67 %, and on the largest mazes only 70.2 % of the runs found a path. The gap of PRM\* was larger than that of GCS in all three map families (paired Wilcoxon tests, Holm-corrected p < 0.001, 90 maps per family).
>
> **Time.** VG was faster than GCS on the smallest maps (15.1 ms against 30.6 ms on random convex maps of size 50), and GCS was faster on the largest (75.0 ms against 460.2 ms on size-14 mazes). With all sizes pooled, the difference was significant only for mazes (Holm-corrected p < 0.001). These times include building the graph. Once it is built, a VG query takes at most 0.13 ms (median). PRM\* used its full 1 s budget by design, so its time is not compared.
>
> **Choice of cover.** The cover determines the quality of GCS. Among the exact covers, CDT reached L\* most often. Axis-aligned boxes leave part of the free space uncovered: they never reached L\* and found no path on 3 feasible maps.

## Before using this text

- Agree with Hiếu and Thư that E1 enters the report.
- State that `vg_sweep` is Toàn's implementation. The 30-map benchmark uses Hiếu's `src/visibility_graph.py` as its baseline, so the VG times of the two experiments are not comparable.
- E1 uses the slit rule of `gcsplan` (no path between touching obstacles); the team kernel allows it.
- Keep the limits listed in `REPORT.md`, in particular the PRM\* budget and the unverified idle state of the machine.
