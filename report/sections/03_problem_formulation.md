# Problem Formulation

## Workspace and Configuration Space

Let the bounded workspace be

$$
W=[x_{\min},x_{\max}]\times[y_{\min},y_{\max}]\subset\mathbb{R}^{2}.
$$

Let $\mathcal{O}=\{O_1,\ldots,O_k\}$ denote polygonal obstacles, and let $q_s,q_g\in W$ denote the start and goal. The robot is modeled as a **point**. We define the free space as

$$
C_{\mathrm{free}}=W\setminus\bigcup_{i=1}^{k}\operatorname{int}(O_i).
$$

Thus, obstacle interiors are forbidden but contact with polygon boundaries is allowed. The environment is static and fully known; dynamic obstacles, robot thickness, turning-radius constraints, and acceleration limits are outside the current model.

## Input, Feasibility, and Objective

An input instance is $I=(W,\mathcal{O},q_s,q_g)$, stored as JSON in `instances/`. A candidate piecewise-linear path is

$$
P=(p_0,p_1,\ldots,p_m),\qquad p_0=q_s,\quad p_m=q_g.
$$

Its length is

$$
L(P)=\sum_{j=0}^{m-1}\|p_{j+1}-p_j\|_2,
$$

and the planning problem is

$$
\begin{aligned}
\min_P\quad & L(P)\\
\text{subject to}\quad & p_0=q_s,\quad p_m=q_g,\\
& [p_j,p_{j+1}]\subseteq C_{\mathrm{free}}\quad (j=0,\ldots,m-1).
\end{aligned}
$$

The output is either a feasible waypoint sequence or a failure status. Because obstacle-boundary contact is allowed, mathematically shortest paths may touch obstacle vertices or follow obstacle edges.

## Shared Collision Checking and Data Interface

All final reported paths are validated under the team's original collision rules from `src/geometry.py`. Individual planners can use distinct internal geometric predicates, so this does not claim their internal kernels are identical on every input. The 30-map benchmark avoids touching rectangles and zero-width slits. `validate_instance` checks workspace bounds, obstacle polygons, and valid start/goal locations. `free_segment` tests whether a straight segment stays within the workspace and avoids all obstacle interiors; obstacle-edge contact is permitted. `length` sums Euclidean distances between consecutive waypoints.

Common output fields include `success`, `path`, `path_length`, `offline_time`, `online_time`, and `status`. The VG implementation also reports `total_time`, `n_nodes`, and `n_edges`; `n_regions` is reserved for region-based methods. Current VG `offline_time` is **graph-build time including start and goal**, so it should not be interpreted as query-independent preprocessing. For fair runtime comparison, report total wall-clock planning time as well as method-specific stage times.

## Comparison Metrics

The unit of analysis is a planner run on a specified map. A run **succeeds** only if it returns a start-to-goal path whose every continuous segment passes the shared collision rule. For a set of $R$ attempted runs, including errors and timeouts, the success rate is $100S/R$ percent, where $S$ is the number of successes. Path length $L(P)$, defined above in map coordinate units, is undefined for a run without a valid path.

For a valid polyline $P$, define **minimum continuous-segment obstacle clearance** as

$$
c(P)=\min_{0\le j<m}\min_{1\le i\le k}\operatorname{dist}([p_j,p_{j+1}],O_i).
$$

The minimum is over entire segments, not sampled waypoints. Boundary contact is permitted, so a valid path may have measured clearance **zero**. If there are no obstacles, the mathematical minimum over obstacles is $+\infty$ and requires a separate reporting convention. Clearance is undefined for a failed path. The frozen 2,700-run log does not store paths or clearance; no benchmark clearance values are reported here.

For nonzero consecutive segment vectors $v_j=p_j-p_{j-1}$, define **polyline smoothness** as total absolute turning angle

$$
\Theta(P)=\sum_{j=1}^{m-1}\arccos\!\left(\operatorname{clip}\!\left(
\frac{v_j\cdot v_{j+1}}{\|v_j\|_2\|v_{j+1}\|_2},-1,1\right)\right).
$$

Consecutive duplicate waypoints should be removed before this calculation. A valid straight or single-segment path has measured $\Theta=0$ radians; a failed path has no defined angle. The frozen log contains no smoothness values, and reconstructed-path QA was a validity/length check rather than a verified WP2 metric dataset.

**Timing** is elapsed wall-clock seconds from the documented run protocol, reported in milliseconds in Section 9. Offline and online labels follow each method's implementation; total time is their sum within each run before aggregation. VG construction includes the query endpoints; PRM* spends its specified 1.0-second roadmap budget before its terminal search. Neither total time nor final path length is a time-to-first-solution or cost–time curve.

**Work and memory** are recorded only where the implementation exposes them. PRM* `collision_checks` counts segment-kernel calls on candidate edges, and `expanded` counts non-stale A* node pops. `n_regions` is the number of FPP safe boxes or GCS CDT regions, not a common operation counter. VG's graph nodes/edges and FPP/GCS graph or candidate counts have different meanings. Peak RSS is the child process's maximum resident set size in bytes (MiB = bytes/$2^{20}$); it includes interpreter, imports and libraries, so it is not incremental algorithm memory.

For a successful path $P_A$ from method $A$, the length gap relative to the VG optimum is

$$
\operatorname{Gap}_A(\%)=100\frac{L(P_A)-L(P_{\mathrm{VG}})}{L(P_{\mathrm{VG}})}.
$$

The gap is meaningful only when both paths use the same geometric model and the VG reference is valid. It is undefined for a failed run. Within a map, medians, first quartiles $Q_1$, third quartiles $Q_3$, and $\operatorname{IQR}=Q_3-Q_1$ summarize available measurements across seeds or repeats. Group summaries first take one median per map, then summarize the ten map medians; seeds on one map are not independent environments. Statistical comparisons use paired map-level values and state their tie and multiple-testing rules. **Undefined** means a mathematical quantity has no value for that run (for example, length after failure); **unavailable** or `N/A` means a valid quantity was not recorded by that method/protocol (for example, VG collision-check count); a measured **zero** is retained as zero, never substituted for either case.

## Algorithmic Landscape

VG + A* can give an exact Euclidean shortest path under ideal point-robot polygonal assumptions, but naive graph construction is expensive as the number of vertices grows. FPP represents free space by safe convex boxes and uses a connectivity/optimization structure whose behavior depends on the box decomposition. GCS uses convex relaxation and rounding to propose feasible paths with a relaxation-based lower bound. PRM* produces feasible paths via random sampling; its asymptotic-optimality result concerns increasing samples under suitable assumptions, not guaranteed finite-sample optimality. These distinctions motivate evaluating both solution quality and cost on the same maps.
