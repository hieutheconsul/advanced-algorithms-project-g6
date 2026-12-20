# Introduction and Goals

## Background

Motion planning is a central problem in robotics: given a start and a goal in an environment containing obstacles, a planner must find a collision-free route. This project studies **shortest-path planning for a point robot in a known, static, two-dimensional polygonal workspace**. The primary objective is minimum Euclidean path length, with computation time and reliability considered as additional evaluation criteria.

We compare three different planning approaches:

- **Visibility Graph (VG) + A\***: builds a graph of mutually visible obstacle vertices and uses A* for an optimal-length geometric baseline.
- **Fast Path Planning (FPP)**: represents free space through overlapping safe convex boxes and plans using their connectivity together with continuous waypoint optimization.
- **PRM\***: constructs a random geometric roadmap and searches for a path through sampled collision-free points.

VG + A* is deterministic and can recover a shortest path for the point-robot polygonal model. FPP emphasizes efficient planning through safe regions, while PRM* explores free space through randomized sampling. Comparing them highlights trade-offs among geometric precision, construction cost, solution quality, and reliability.

## Reproduction Scope

The principal reference is *Fast Path Planning Through Large Collections of Safe Boxes* (arXiv:2305.01072). Our target is a **partial reproduction**, not an implementation of every component of the published method. The intended scope covers overlapping safe-box representation, a box-connectivity graph, and polygonal-path/waypoint optimization; the Bézier smoothing stage is excluded. A reduced scaling study inspired by the paper's Section VII-B is planned. The exact components reproduced and achieved box counts must be confirmed against the final FPP implementation and experiment logs.

The paper-reproduction study and the three-method comparison are separate experiments: the first varies the safe-box collection, while the second evaluates the methods on identical maps.

## Goals and Evaluation Criteria

The project aims to:

1. Implement VG + A*, partial FPP, and PRM* using a shared map format and collision policy.
2. Evaluate the methods on four fixed environments, M01–M04, with identical start/goal coordinates per map.
3. Compare **path length**, **success rate**, **build/search/total runtime**, and **optimality gap** relative to VG.
4. Explain the algorithms' correctness properties, computational complexity, scalability, and limitations.

| Map | Environment | Obstacles | Purpose |
|---|---|---:|---|
| M01 | Simple | 1 | Basic obstacle avoidance and analytical shortest-path check |
| M02 | Cluttered | 3 | Multiple obstacles and alternative routes |
| M03 | Narrow passage | 2 | Connectivity through a restricted corridor |
| M04 | Complex maze | 7 | Denser geometry and increased visibility-checking workload |

![Benchmark environments M01–M04](../figures/maps_overview.png)

*Figure 1. Shared polygonal planning environments. Replace this panel with the four original map images; maintain equal scales where possible.*

The present VG implementation and its 30-run per-map benchmark have been completed. Results for FPP, PRM*, cross-method gaps, and controlled scaling should only be filled in after those experiments are executed.
