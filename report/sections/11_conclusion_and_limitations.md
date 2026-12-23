# 11. Conclusion and Limitations

## 11.1 Summary of Findings

We implemented four algorithms for shortest-path planning in static 2D point-robot environments: **Visibility Graph + A\*** (VG), **partial Fast Path Planning** (FPP), **Graphs of Convex Sets** (GCS), and **Probabilistic Roadmap\*** (PRM*). Original maps **M01–M04** were used for sanity checks and visual diagnosis; the **30 fixed maps B01–B30** with axis-aligned rectangular obstacles provided the comparative experiment.

The final benchmark produced **2,700 completed runs**: 150 VG, 150 FPP, 900 GCS and 1,500 PRM*. All reported paths were successful in the recorded data. The team separately reconstructed and checked all **2,400 GCS/PRM*** paths for collision validity and length consistency, and FPP passed its separate 30-map validity/false-infeasibility QA.

On the 30-map benchmark, **FPP and GCS matched the VG path length** within numerical tolerance, but this does not imply global optimality guarantees for either method. PRM* succeeded across all 1,500 runs; its median length gap was approximately **0.26%** on Simple, **0.68%** on Cluttered and **0.05%** on Narrow Passage maps, with a maximum observed gap of about **1.47%**.

VG was fastest for Simple maps (median total **0.47 ms**, versus FPP **1.0 ms**). FPP was faster than VG for Cluttered (**3.1 vs. 9.1 ms**) and Narrow (**2.2 vs. 4.5 ms**) maps. GCS median total times were around **10–15 ms**. PRM* used a **deliberately fixed one-second roadmap budget**; its approximately one-second total is therefore not evidence that it is intrinsically slower under equivalent work. The GCS relaxation generated lower bounds, but they were too weak to certify the paths as optimal; agreement with the VG baseline established their observed path-length optimality on these maps.

The **only paper reproduction** is the selected FPP offline/online polygonal workflow and its **25/100/400 safe-box comparison**. That same implementation was applied to B01–B30, rather than introducing a second GCS reproduction. On the distinct M04 sanity-check map, FPP produced a valid path approximately **2.36% longer than VG**, showing how its selected box corridor can be suboptimal.

## 11.2 Limitations and Threats to Validity

1. **Map difficulty and generalization.** B01–B30 have only 1–4 separated, axis-aligned rectangular obstacles and fixed start/goal positions. Even the Narrow Passage maps yield nearly straight optimal routes. These results should not be generalized to complex mazes, more crowded geometry, irregular polygons or physical robots.
2. **Geometric model.** The robot is a point in a known static environment; obstacle interiors are forbidden and boundary contact is permitted. Although all reported paths are checked using `src/geometry.py`, some algorithms use separate internal geometric predicates, including an extra zero-width slit rule. The benchmark avoids touching obstacles; it does not prove the internal kernels are identical for all maps.
3. **Partial FPP reproduction.** The code uses axis-aligned bounding boxes for obstacles and may conservatively exclude valid corridors for rotated or concave polygons. The FPP box sequence can also lock into a longer homotopy class. No Bézier smoothing, 3D flight experiments or other excluded components of the source paper were implemented.
4. **GCS and PRM* guarantees.** GCS relaxation bounds are valid but weak in these runs; rounded feasible paths do not always have a certificate of global optimality. PRM* has asymptotic theoretical guarantees under assumptions, not finite-budget optimality or an infeasibility certificate.
5. **Runtime fairness.** The benchmark was executed on one documented machine/software environment. Offline and online stages have different reuse semantics, and PRM* is constrained by an imposed time budget. Timings should be interpreted for the exact stated protocol only, not as machine-independent speed rankings.
6. **Breadth of evaluation.** Thirty small generated maps do not establish a general scaling trend or performance on hard narrow passages. The removed E1–E6, ablation and standalone profiling work are **not** part of the submitted evidence.

## 11.3 Future Work

Future work could test denser and non-axis-aligned maps, truly narrow passages, varying start/goal queries and non-point robot footprints. Safe-region coverage for FPP, tighter GCS relaxations and PRM* sampling budgets are possible further research topics. **These are proposals, not completed experiments.**

## 11.4 Reproducibility and Submission

The exact input maps and generator are in `instances/benchmark30/` and `src/gcsplan/instances/axis_rectangles.py`. The common run configuration is `experiments/configs/benchmark30.yaml`, with raw and aggregated evidence under `results/benchmark30/`, including `runs.jsonl.gz`, `summary.csv`, `per_map.csv`, `path_qa.csv` and `env.json`. Partial FPP reproduction data are in `results/paper_repro.csv`; instructions are in `docs/REPRODUCE.md`. Before submission, include complete citations, member contributions, AI-use disclosure, the final PDF and presentation video.
