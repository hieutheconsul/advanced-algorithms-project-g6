# 1. Introduction and Goals

## 1.1 Background and Research Question

This project studies Euclidean shortest-path planning for a **point robot** in a fully known, static 2D polygonal workspace. The goal is a collision-free path between fixed start and goal positions, with path length, computational cost, success and path validity as evaluation criteria. This is **simulation**, not deployment on a physical robot.

Four methods are implemented and compared:

1. **Visibility Graph + A\*** (VG), our exact-length baseline for the stated geometric model.
2. **Partial Fast Path Planning** (FPP), based on overlapping axis-aligned safe boxes, graph search and continuous waypoint optimization.
3. **Graphs of Convex Sets** (GCS), using a fixed constrained Delaunay triangulation (CDT), convex relaxation and mixed rounding.
4. **Probabilistic Roadmap\*** (PRM*), using a randomized geometric roadmap with a fixed construction budget.

The paper-reproduction component concerns **FPP only**, based on Marcucci et al., *Fast Path Planning Through Large Collections of Safe Boxes*. We reproduce selected offline and polygonal online components and compare box collections of **25, 100 and 400 boxes**. Bézier smoothing, 3D planning and the paper's other advanced experiments are not reproduced. GCS is a separate implemented algorithm, **not a second paper reproduction**.

## 1.2 Maps: Sanity Checks Versus Comparative Experiments

**M01–M04 (sanity checks and illustrations).** The four original hand-specified maps are kept to verify implementations and illustrate routes and graphs; they are **not included in the statistical aggregates of the 30-map benchmark**.

| Map | Type | Number of obstacles | Purpose |
| --- | --- | ---: | --- |
| M01 | Simple | 1 | Analytic shortest-path sanity check |
| M02 | Cluttered | 3 | Alternative feasible routes |
| M03 | Narrow passage | 2 | Connectivity through a constrained corridor |
| M04 | Complex maze | 7 | More complex geometry and diagnostic suboptimality |

![VG + A* visibility graph and path on M04](../figures/M04_full_graph.png)

*Figure 1. M04 sanity-check example. The other existing M01–M03 figures appear in the algorithm sections.* In particular, the M04 test reveals a **2.36% FPP path-length gap** relative to VG, illustrating the heuristic nature of FPP.

**B01–B30 (experiments and comparisons).** The common generated benchmark uses **30 fixed maps with axis-aligned rectangular obstacles** from `instances/benchmark30/`: B01–B10 Simple (one rectangle), B11–B20 Cluttered (four rectangles), and B21–B30 Narrow Passage (three rectangles). All use the workspace `[0,0,20,20]`, start `(1,10)`, goal `(19,10)`, fixed map seeds and positive clearance between obstacles. No zero-width slits or touching obstacles are present. All four methods run on **the same 30 map geometries**.

## 1.3 Goals and Completed Experiments

The project aims to (i) implement and explain each method's design, correctness assumptions and computational complexity; (ii) perform a **partial FPP-only paper reproduction**; (iii) apply that FPP implementation to the common robot-planning benchmark; and (iv) compare success, path validity, Euclidean path length, relative gap versus the VG optimum, offline/online/total runtime and GCS lower-bound quality.

The shared experiment **has been completed**: 30 maps × (5 VG repeats + 5 FPP repeats + 30 GCS seeds + 50 PRM* seeds) = **2,700 runs**. In the committed results, all runs found paths. The results include **150 runs of Hiếu's VG + A\***, so that method was **already run by Toàn's common benchmark**; a separate 30-map VG run is unnecessary. All successful paths were checked under the team's original collision-validity rules, including a separate reconstruction-based QA for GCS and PRM*.

FPP and GCS matched the VG reference path length within the reported tolerance on these 30 maps; PRM* found slightly longer routes. These are **empirical findings for small, rectangular maps**, not universal guarantees. For example, the Narrow Passage group did not exhibit PRM* failures with the chosen one-second sampling budget.

## 1.4 Report Organization

Section 2 reviews related work and the FPP-only reproduction scope; Section 3 formulates the planning problem and the shared final validation policy. Sections **4–7** present the four algorithms in order: **VG + A\***, **FPP**, **GCS**, **PRM\***. Section 8 covers algorithmic analysis and theoretical guarantees without standalone profiling or ablation. Section 9 evaluates B01–B30. Section 10 discusses partial FPP paper reproduction and its application to those 30 maps. Section 11 provides the conclusion, limitations and future work. The final consolidated report must also carry references, author contributions, AI-use disclosure and reproducibility details.
