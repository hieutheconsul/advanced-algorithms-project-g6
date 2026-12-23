# 9. Benchmark Results on 30 Maps

M01–M04 are sanity checks and illustrations, **not** part of the following aggregates. The generated B01–B30 maps are the exclusive experimental comparison set. This section compares the four implementations on the same 30 maps: VG + A\*, partial FPP, GCS and PRM\*. The visibility graph gives the reference length $L^*$, and every gap is measured against it.

---

## 9.1 Setup

**Maps.** The maps are in `instances/benchmark30/`. All obstacles are axis-aligned rectangles, the workspace is $20\times 20$, and the straight-line distance from start to goal is 18. Obstacles never touch each other or the workspace boundary.

| Group | Maps | Obstacles per map | Purpose |
| :--- | :--- | ---: | :--- |
| Simple | B01–B10 | 1 | One obstacle blocks the straight line |
| Cluttered | B11–B20 | 4 | Several possible routes |
| Narrow | B21–B30 | 3 | Long slabs with narrow passages |

**Methods.** Each method has one fixed configuration, chosen before the runs.

| Method | Configuration | Runs per map |
| :--- | :--- | ---: |
| VG + A\* | Default (deterministic) | 5 timing repeats |
| FPP | Default (deterministic) | 5 timing repeats |
| GCS | CDT cover, mixed rounding (`06_gcs.md`) | 30 seeds |
| PRM\* | $\gamma=1.1\,\gamma^*$, 1.0 s roadmap budget (`07_prm_star.md`) | 50 seeds |

**Protocol.** There are 2,700 runs. Each run starts in a new process, uses one numerical thread, and has a limit of 180 s. Errors, timeouts and runs without a path are kept in the data and count against the success rate. All runs were made on one Apple M5 Max computer (macOS, Python 3.12) from one unmodified version of the code.

**Statistics.** For each method and map we first take the median over seeds or repeats, so every map has the same weight. The tables report the median of these values over the 10 maps of a group. Quartiles are also taken over the maps. The largest gap is taken over single runs.

## 9.2 Success Rate and Path Length

All 2,700 runs finished without an error or a timeout, and all of them found a path. Every path was also checked against the team's collision rules in `src/geometry.py`. VG and FPP paths were checked during the runs. The log does not store GCS and PRM\* paths, so we rebuilt all 2,400 of them from their seeds (and, for PRM\*, the recorded number of samples). Every rebuilt path is valid and has the recorded length (`python -m experiments.qa_gcs_prm_benchmark30`).

<!-- BEGIN quality -->

| Group | Method | Paths found | Median length | Median gap (%) | Largest gap (%) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| Simple | VG + A\* | 50 / 50 | 18.958 | 0.00 | 0.00 |
| Simple | FPP | 50 / 50 | 18.958 | 0.00 | 0.00 |
| Simple | GCS | 300 / 300 | 18.958 | 0.00 | 0.00 |
| Simple | PRM\* | 500 / 500 | 19.012 | 0.26 | 0.69 |
| Cluttered | VG + A\* | 50 / 50 | 22.544 | 0.00 | 0.00 |
| Cluttered | FPP | 50 / 50 | 22.544 | 0.00 | 0.00 |
| Cluttered | GCS | 300 / 300 | 22.544 | 0.00 | 0.00 |
| Cluttered | PRM\* | 500 / 500 | 22.692 | 0.68 | 1.47 |
| Narrow | VG + A\* | 50 / 50 | 18.008 | 0.00 | 0.00 |
| Narrow | FPP | 50 / 50 | 18.008 | 0.00 | 0.00 |
| Narrow | GCS | 300 / 300 | 18.008 | 0.00 | 0.00 |
| Narrow | PRM\* | 500 / 500 | 18.016 | 0.05 | 0.13 |

<!-- END quality -->

*Table 9.1. Success and path length. A gap of 0.00 for VG, FPP and GCS means equal to $L^*$ within a relative tolerance of $10^{-6}$, in every run.*

- **FPP and GCS reach $L^*$ on all 30 maps.** This is an observation on these maps, not a guarantee. FPP is a heuristic, and on M04 its path is 2.36 % longer than $L^*$ (Section 5). The rounding step of GCS can also miss the best route.
- **PRM\* always finds a path, but never exactly the shortest one.** Its path passes through random points and not through the exact obstacle corners. The largest gap, 1.47 %, occurs in the cluttered group, where the shortest path makes the largest detour.
- **The narrow group is not the hardest one for PRM\*.** Its gap is the smallest of the three groups. The shortest paths there are almost straight (median length 18.008, against a straight-line distance of 18), and about 10,000 samples are enough to connect the passages. These maps therefore do not show the known weakness of PRM\* in very thin passages.

## 9.3 Running Time

<!-- BEGIN time -->

| Group | Method | Offline (ms) | Online (ms) | Total (ms) | Total, Q1–Q3 (ms) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| Simple | VG + A\* | 0.46 | 0.01 | 0.47 | 0.46–0.48 |
| Simple | FPP | 0.60 | 0.42 | 1.0 | 1.0–1.0 |
| Simple | GCS | 0.87 | 9.5 | 10.4 | 10.3–10.4 |
| Simple | PRM\* | 1,003 | 16.2 | 1,019 | 1,017–1,020 |
| Cluttered | VG + A\* | 9.1 | 0.02 | 9.1 | 9.1–9.2 |
| Cluttered | FPP | 2.4 | 0.60 | 3.1 | 3.0–3.2 |
| Cluttered | GCS | 1.7 | 13.7 | 15.4 | 15.1–15.6 |
| Cluttered | PRM\* | 1,003 | 58.7 | 1,062 | 1,056–1,064 |
| Narrow | VG + A\* | 4.5 | 0.01 | 4.5 | 4.5–4.6 |
| Narrow | FPP | 1.5 | 0.54 | 2.2 | 2.1–2.3 |
| Narrow | GCS | 1.5 | 13.3 | 14.9 | 14.7–14.9 |
| Narrow | PRM\* | 1,003 | 3.5 | 1,006 | 1,006–1,007 |

<!-- END time -->

*Table 9.2. Running time. Each column is a separate median, so offline and online need not add up exactly to the total.*

The **total** is the fairest number for a single query, because the methods divide their work differently. The VG offline time already includes the start and the goal. The FPP, GCS and PRM\* columns split differently: FPP and GCS can reuse their offline part for another query on the same map, and the PRM\* roadmap is built with the start and goal in it.

- **VG and FPP are the fastest.** VG is faster on the maps with one obstacle, and FPP is faster on all 20 maps with three or four obstacles.
- **GCS needs 10–15 ms in total**, and most of it is online, where it solves the relaxation and the restrictions for the query.
- **The PRM\* time is a setting.** It uses its 1.0 s budget on every map by design. It must not be read as a speed ranking.

The maps have at most four obstacles, so these times say nothing about how the methods scale to large maps.

## 9.4 Lower Bounds from GCS

GCS is the only one of the four methods that returns a lower bound $\mathrm{LB}$ together with its path. The certified gap is $(\mathrm{UB}-\mathrm{LB})/\mathrm{LB}$.

<!-- BEGIN bounds -->

| Group | Runs certified optimal | Median certified gap (%) | Largest certified gap (%) |
| :--- | ---: | ---: | ---: |
| Simple | 0 / 300 | 5.32 | 9.11 |
| Cluttered | 0 / 300 | 25.24 | 27.34 |
| Narrow | 0 / 300 | 0.04 | 0.10 |

<!-- END bounds -->

*Table 9.3. Certified gap of GCS over all runs.*

The lower bound is valid in every run, that is, never above $L^*$. However, it is **weak**: on every map it is equal to the straight-line distance of 18 up to solver tolerance. GCS therefore finds the shortest path on all maps, but cannot prove this by itself. We know that the paths are optimal only because the visibility graph confirms it.

## 9.5 Summary and Limitations

On these maps, VG + A\* is exact and fast, FPP and GCS match its path length, and PRM\* stays within 1.5 % of it.

- **The maps are small and regular.** They have one to four rectangles, so equal path lengths here do not imply equal quality on complex maps.
- **Rectangles are required for a fair comparison with our FPP**, which replaces each obstacle with its bounding box. VG, GCS and PRM\* also accept general polygons.
- **Times depend on the machine and the implementation.** For PRM\*, the path length depends on the machine too, because a faster computer draws more samples in the same second.

**Data.** The raw log is `results/benchmark30/runs.jsonl.gz`. Results for each map are in `per_map.csv`, and the tables above are generated from the raw log with `python -m analysis.benchmark30_report`.
