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

For a successful path $P_A$ from method $A$, the length gap relative to the VG optimum is

$$
\operatorname{Gap}_A(\%)=100\frac{L(P_A)-L(P_{\mathrm{VG}})}{L(P_{\mathrm{VG}})}.
$$

The gap is meaningful only when both paths use the same geometric model and the VG reference is valid. No gap is assigned to an unsuccessful run. For randomized planners, report the success fraction and the distribution of successful-path lengths, while making failed attempts visible rather than silently excluding them. Runtime summaries should use medians and quartiles over repeated trials.

## Algorithmic Landscape

VG + A* can give an exact Euclidean shortest path under ideal point-robot polygonal assumptions, but naive graph construction is expensive as the number of vertices grows. FPP represents free space by safe convex boxes and uses a connectivity/optimization structure whose behavior depends on the box decomposition. GCS uses convex relaxation and rounding to propose feasible paths with a relaxation-based lower bound. PRM* produces feasible paths via random sampling; its asymptotic-optimality result concerns increasing samples under suitable assumptions, not guaranteed finite-sample optimality. These distinctions motivate evaluating both solution quality and cost on the same maps.
