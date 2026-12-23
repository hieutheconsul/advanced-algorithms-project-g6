---
lang: en-US
documentclass: article
papersize: a4
fontsize: 10pt
geometry:
  - top=24mm
  - bottom=24mm
  - left=22mm
  - right=22mm
colorlinks: true
linkcolor: black
urlcolor: blue
numbersections: false
---


\begin{titlepage}
\thispagestyle{empty}
\centering
\vspace*{1.8cm}
{\large\bfseries ADVANCED ALGORITHMS\par}
\vspace{0.6cm}
{\large GROUP PROJECT REPORT\par}
\vspace{2.0cm}
{\Huge\bfseries Geometry-Guided Planning\\[0.4em] in 2D Polygonal\\[0.4em] Environments\par}
\vspace{0.7cm}
\rule{0.73\textwidth}{0.6pt}\par
\vspace{0.7cm}
{\Large Implementation and Experimental Comparison of\\ Visibility Graph + A*, FPP, GCS, and PRM*\par}
\vfill
{\Large\bfseries Group 6\par}
\vspace{0.6cm}
\begin{tabular}{ll}
\textbf{Team member} & \textbf{Student ID}\\[0.2cm]
Nguyen Minh Hieu & 2670812\\[0.15cm]
Tran Le Minh Thu & 2670813\\[0.15cm]
Duong Hua Toan & 2670380\\
\end{tabular}\par
\vspace{1.5cm}
{\large December 2026\par}
\end{titlepage}

\pagenumbering{roman}
\setcounter{page}{1}
\tableofcontents
\clearpage
\pagenumbering{arabic}
\setcounter{page}{1}



# 1. Introduction

## 1.1 Background and Research Question

We study shortest paths for a point robot moving through a known, static 2D workspace with polygonal obstacles. Our implementations return paths as waypoint sequences, which we evaluate by feasibility, length and runtime. The study is based on simulation rather than a physical robot.

Four methods are implemented and compared:

1. **Visibility Graph + A\*** (VG), our exact-length baseline for the stated geometric model.
2. **Partial Fast Path Planning** (FPP), based on overlapping axis-aligned safe boxes, graph search and continuous waypoint optimization.
3. **Graphs of Convex Sets** (GCS), using a fixed constrained Delaunay triangulation (CDT), convex relaxation and mixed rounding.
4. **Probabilistic Roadmap\*** (PRM*), using a randomized geometric roadmap with a fixed construction budget.

For the paper-reproduction requirement, we selected Marcucci et al., *Fast Path Planning Through Large Collections of Safe Boxes*. We implemented the offline and polygonal online parts of FPP and tested **25, 100 and 400 boxes**. We did not reproduce Bézier smoothing or the 3D experiments. GCS is included as a separate algorithm, not as another paper reproduction.

## 1.2 Maps: Sanity Checks Versus Comparative Experiments

**M01–M04 (sanity checks and illustrations).** The four original hand-specified maps are kept to verify implementations and illustrate routes and graphs; they are **not included in the statistical aggregates of the 30-map benchmark**.

| Map | Type | Number of obstacles | Purpose |
| --- | --- | ---: | --- |
| M01 | Simple | 1 | Analytic shortest-path sanity check |
| M02 | Cluttered | 3 | Alternative feasible routes |
| M03 | Narrow passage | 2 | Connectivity through a constrained corridor |
| M04 | Complex maze | 7 | More complex geometry and diagnostic suboptimality |

*Table 1.1. Original M01–M04 sanity-check maps; these are not part of the B01–B30 aggregate.*

![VG + A* visibility graph and path on M04](figures/M04_full_graph.png)

*Figure 1.1. M04 sanity-check example. The other M01–M03 figures appear in the algorithm sections.* In particular, the M04 test reveals a **2.36% FPP path-length gap** relative to VG, illustrating the heuristic nature of FPP.

**B01–B30 (experiments and comparisons).** The common generated benchmark uses **30 fixed maps with axis-aligned rectangular obstacles** from `instances/benchmark30/`: B01–B10 Simple (one rectangle), B11–B20 Cluttered (four rectangles), and B21–B30 Narrow Passage (three rectangles). All use the workspace `[0,0,20,20]`, start `(1,10)`, goal `(19,10)`, fixed map seeds and positive clearance between obstacles. No zero-width slits or touching obstacles are present. All four methods run on **the same 30 map geometries**.

## 1.3 Goals and Completed Experiments

We set three goals: implement and analyze the four planners; reproduce the selected FPP components; and compare all methods using the same 30 maps. We focus on path validity, length, runtime and optimality gaps, and report GCS relaxation bounds separately.

The common benchmark contains **2,700 runs**: 30 maps with five repeats each for VG and FPP, 30 seeds for GCS, and 50 seeds for PRM*. All recorded runs returned a path. The original paths were validated by the planners, and an additional reconstruction-based check was performed for the 2,400 GCS and PRM* paths. The raw data and validation procedures are described in Section 9.

FPP and GCS matched the VG reference path length within the reported tolerance on these 30 maps; PRM* found slightly longer routes. We interpret these as results for our particular rectangular maps, not general guarantees. For example, the Narrow Passage group did not exhibit PRM* failures with the chosen one-second sampling budget.

## 1.4 Report Organization

Section 2 reviews related work and the FPP-only reproduction scope; Section 3 formulates the planning problem and metrics. Sections **4–7** present **VG + A\***, **FPP**, **GCS**, and **PRM\***. Section 8 covers guarantees, current-code scaling/profiling, and a separate exploratory PRM* radius-sensitivity study. Section 9 evaluates B01–B30. Section 10 discusses partial FPP paper reproduction. Section 11 gives limitations and reproducibility details. Section 12 consolidates references, contributions, and AI-use disclosure.

# 2. Related Work and FPP Reproduction Scope

## 2.1 Problem Formulation & Context

Consider a static, fully known 2D polygonal workspace $\mathcal{W} \subset \mathbb{R}^2$ populated by a finite set of closed polygonal obstacles $\mathcal{O} = \{O_1, O_2, \dots, O_m\}$. The collision-free configuration space is defined as:

$$\mathcal{C}_{\text{free}} = \mathcal{W} \setminus \bigcup_{i=1}^{m} \operatorname{int}(O_i)$$

Given an initial position $p^{\text{init}} \in \mathcal{C}_{\text{free}}$ and a terminal position $p^{\text{term}} \in \mathcal{C}_{\text{free}}$, the **2D Collision-Free Euclidean Shortest Path Problem** seeks a continuous, piecewise-smooth curve $p: [0, 1] \to \mathcal{C}_{\text{free}}$ satisfying $p(0) = p^{\text{init}}$ and $p(1) = p^{\text{term}}$ that minimizes the Euclidean arc length:

$$L(p) = \int_{0}^{1} \|\dot{p}(t)\|_2 \, dt$$

or, if $p^{\text{init}}$ and $p^{\text{term}}$ lie in disconnected components of $\mathcal{C}_{\text{free}}$, returns an **infeasibility certificate** proving that no collision-free path exists.

The 2D Euclidean shortest-path problem among polygonal obstacles admits polynomial-time geometric algorithms [1]. Some related shortest-path problems in 3D polyhedral environments are NP-hard [6]. We compare three approaches to the 2D setting: explicit geometry, convex-region planning and randomized sampling.

---

## 2.2 Three Algorithm Families

This project implements from scratch and benchmarks **four algorithms from three representative families** on a shared suite of 2D polygonal environments. FPP and GCS both belong to the convex-decomposition family:

### 2.2.1 Family 1: Exact Geometry-Guided Roadmap — Visibility Graph + A\* [1]
- **Underlying Paradigm:** Computational geometry and an explicit visibility roadmap.
- **Geometric Foundation:** A shortest path can be represented as straight segments with bends at suitable obstacle vertices, similar to a taut string around obstacles.
- **Algorithmic Pipeline:**
  1. *Offline Construction:* Build the undirected Visibility Graph $G_{\text{vis}} = (V_{\text{vis}}, E_{\text{vis}})$, where $V_{\text{vis}}$ comprises all obstacle vertices (augmented online with $p^{\text{init}}$ and $p^{\text{term}}$). An edge $(u, v) \in E_{\text{vis}}$ exists if and only if the closed line segment $\overline{uv}$ does not intersect the open interior of any obstacle $O_i \in \mathcal{O}$. Each edge is weighted by $\|u - v\|_2$.
  2. *Online Query:* Execute A\* search on $G_{\text{vis}}$ using the Euclidean distance to $p^{\text{term}}$ as the heuristic $h(v) = \|v - p^{\text{term}}\|_2$, which is both **admissible** and **consistent**.
- **Role in Evaluation:** Under our point-robot polygonal model and exact geometric predicates, VG + A\* provides the shortest-path reference $L^*$ used to calculate the other methods' gaps.

### 2.2.2 Family 2: Convex Decomposition & Convex Optimization — Fast Path Planning (FPP, Polygonal Phase) [2]
- **Underlying Paradigm:** Free-Space Convex Decomposition + Graph Search + Second-Order Cone Programming (SOCP).
- **Geometric Foundation:** Instead of reasoning over nonconvex obstacle boundaries, the free space is conservatively approximated as a union of $K$ overlapping axis-aligned safe boxes:
  $$\mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}, \quad \mathcal{B}_k = \{x \in \mathbb{R}^2 \mid l_k \le x \le u_k\}$$
  Because every $\mathcal{B}_k$ is convex, any line segment whose endpoints lie in $\mathcal{B}_k$ is **continuously guaranteed to be collision-free**—eliminating dense discretization checks.
- **Algorithmic Pipeline:** Following Marcucci et al. [2], FPP decouples the NP-hard combinatorial choice of convex regions from continuous trajectory shaping:
  1. *Offline Preprocessing (§III):* Compute pairwise box intersections to build a *line graph* $G = (\mathcal{V}, \mathcal{E})$, and solve an SOCP to optimize *representative points* inside each intersection so that graph edge weights tightly approximate true traversal distances.
  2. *Online Polygonal Phase (§IV):* Connect $p^{\text{init}}$ and $p^{\text{term}}$ to $G$, run Dijkstra's algorithm to extract an initial feasible box sequence (or certify infeasibility within $\mathcal{S}$), and iteratively shorten the polygonal path by alternating between a banded SOCP and a closed-form dual box-insertion check.
- **Role in Evaluation:** The paper-reproduction method. Its safe-box representation makes each accepted straight segment collision-free under the modeled geometry.

### 2.2.3 Family 3: Sampling-Based Planning — PRM\* (Probabilistic Roadmap\*) [3]
- **Underlying Paradigm:** Randomized Sampling + Asymptotically Optimal Roadmap.
- **Geometric Foundation:** Bypasses explicit geometric decomposition by uniformly sampling $n$ collision-free states in $\mathcal{C}_{\text{free}}$ and connecting nearby samples into a multi-query graph.
- **Algorithmic Pipeline:**
  1. *Offline Construction:* Draw $n$ i.i.d. uniform samples in $\mathcal{C}_{\text{free}}$. For each sample $x$, query all neighbors within a shrinking ball of radius:
     $$r_n = \gamma_{\text{PRM}} \left(\frac{\log n}{n}\right)^{1/d} \quad (d = 2)$$
     accelerated by a $k$-d tree. Add edge $(x, x')$ with weight $\|x - x'\|_2$ if the straight-line segment $\overline{xx'}$ passes the collision checker.
  2. *Online Query:* Connect $p^{\text{init}}$ and $p^{\text{term}}$ to their visible neighbors within $r_n$ and run Dijkstra / A\* on the roadmap.
- **Role in Evaluation:** Sampling-based baseline used to measure the effect of randomized roadmaps on path length and runtime. The chosen narrow maps did not produce failures at our one-second budget (Section 9).

### 2.2.4 Second Convex-Decomposition Method: Graphs of Convex Sets (GCS) [4], [5]
- **Formulation:** Shortest Paths in Graphs of Convex Sets (GCS) [4] formulates convex-region planning as a **Mixed-Integer Convex Program (MICP)** whose perspective convex relaxation yields a provable **global lower-bound certificate**.
- **Our Implementation:** GCS is one of the four benchmarked algorithms. We implement it on a triangulation of $\mathcal{C}_{\text{free}}$: the relaxation gives a lower bound and the rounding step produces a feasible path (Section 6).
- **Scope Boundary:** We do **not** reproduce the experiments of the GCS papers [4], [5]; the only paper reproduced in this project is FPP [2].
- **Role in Evaluation:** GCS adds a relaxation lower bound to our comparison; FPP does not calculate one.

---

## 2.3 Comparison of the Four Algorithms

| Evaluation Criterion | Visibility Graph + A\* [1] | FPP (Box Graph + Polygonal Phase) [2] | GCS (Relaxation + Rounding) [4], [5] | PRM\* [3] |
| :--- | :--- | :--- | :--- | :--- |
| **Algorithm Family** | Exact Geometry-Guided Roadmap | Convex decomposition + smoothed bound-constrained optimization in our implementation | Convex decomposition + convex optimization (SOCP) | Randomized sampling-based roadmap |
| **Space Representation** | Exact obstacle vertices & visibility edges | Axis-aligned safe boxes $\mathcal{S} = \bigcup_{k=1}^K \mathcal{B}_k$ & intersection line graph | Exact triangulation of $\mathcal{C}_{\text{free}}$ (CDT) & region adjacency graph | Uniform random samples in $\mathcal{C}_{\text{free}}$ & local straight-line edges |
| **Completeness** | **Complete** (exact for 2D polygons) | **Complete** with respect to $\mathcal{S}$ *(up to conservatism of box decomposition)* | **Complete** when obstacles are separated from each other and from the workspace boundary (exact cover) | **Probabilistically complete** ($\mathbb{P}(\text{fail}) \to 0$ as $n \to \infty$) |
| **Optimality Guarantee** | **Globally optimal** (exact 2D Euclidean shortest path $L^*$) | **Heuristic** (no global optimality or bounded-suboptimality guarantee) | **No a-priori guarantee** (rounding is heuristic); each run reports a certified gap | **Asymptotically optimal** (converges to $L^*$ a.s. as $n \to \infty$) |
| **Infeasibility Certificate** | **Yes** — disconnected $G_{\text{vis}} \implies$ provably infeasible | **Yes** — disconnected augmented line graph $\implies$ provably infeasible in $\mathcal{S}$ | **Yes** — goal unreachable in the region graph $\implies$ provably infeasible, under the same separation condition | **No** — cannot distinguish infeasibility from insufficient sampling |
| **Lower-Bound Certificate** | N/A (directly computes exact global optimum $L^*$) | **None** *(FPP is heuristic; lower-bound certificates belong to GCS [4], not FPP)* | **Yes** — optimal value of the convex relaxation (can be weak; see Section 9.4) | **None** |
| **Offline Complexity** | $O(n^2 \log n)$ rotational sweep; $O(n^3)$ naive ($n = \|\text{vertices}\|$) | Pairwise box intersections + SOCP (6) over $G = (\mathcal{V}, \mathcal{E})$ | Triangulation $O(n \log n)$ with standard algorithms; region graph with $O(n)$ edges | $O(n \log n)$ $k$-d tree queries + collision checks on $O(n \log n)$ edges |
| **Online Complexity** | A\* search: $O(\|E_{\text{vis}}\| \log \|V_{\text{vis}}\|)$ | Stabbing query + Dijkstra + banded SOCP (7), linear in path boxes $N$ (typically $1$–$5$ iters) | One SOCP of size $O(n)$ + at most 21 small restriction SOCPs | Connect $p^{\text{init}}, p^{\text{term}}$ + Dijkstra / A\* on roadmap |
| **Collision Safety** | Continuous (exact segment-polygon intersection) | **Continuous** (convexity of $\mathcal{B}_k$ guarantees entire segments stay in $\mathcal{S}$) | **Continuous** (each segment lies in one convex triangle) | Relies on line-segment collision checker along discrete roadmap edges |
| **Determinism** | Deterministic | Deterministic (given fixed box decomposition) | Randomized rounding (30 seeds per map); deterministic for a fixed seed | Stochastic (50 seeds per benchmark map) |
| **Primary Strengths** | Exact shortest path; zero optimality gap; ideal 2D ground truth | Fast online queries on tested maps; continuous safety; certifies infeasibility within its cover | Provides a lower bound; exact cover for general polygons, not only axis-aligned ones | Handles arbitrary 2D obstacle polygons with sampled collision-free edges |
| **Primary Limitations** | Does not scale to 3D (3D Euclidean SPP is NP-hard); sensitive to high vertex counts | Path quality depends on box-cover conservatism; freezing box sequence can be suboptimal | Solves an optimization problem per query; rounding can miss the best region sequence; relaxation can be loose | High variance at small $n$; can struggle in very narrow passages; jagged paths without smoothing |

*Table 2.1. Scope and theoretical distinctions among the four active 2D implementations; Section 8 qualifies the complexity and numerical guarantees.*

---

## 2.4 Scope of Reproduction — FPP Paper [2]

Our primary reproduction target is **T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, *"Fast Path Planning Through Large Collections of Safe Boxes"*, arXiv:2305.01072v2 (Jan. 2024) [2]**.

We implemented the planning logic in Python. We use external libraries for geometric predicates, optimization and data structures, but did not use the FPP authors' companion library (`fastpathplanning`) as our solver.

### 2.4.1 Components Reproduced from FPP [2]

1. **Offline Preprocessing — Box Graph & Representative Points (§III of [2]):**
   - **Line Graph Construction (§III-A):** Given $K$ axis-aligned safe boxes $\mathcal{B}_1, \dots, \mathcal{B}_K$, compute all nonempty pairwise intersections to form the undirected line graph $G = (\mathcal{V}, \mathcal{E})$:
     $$\mathcal{V} = \bigl\{\{k, l\} \subseteq \{1, \dots, K\} \mid \mathcal{B}_k \cap \mathcal{B}_l \neq \emptyset,\; k \neq l\bigr\}, \quad \mathcal{E} = \bigl\{\{v, w\} \subseteq \mathcal{V} \mid v \cap w \neq \emptyset,\; v \neq w\bigr\}$$
   - **Representative Point Optimization (§III-B, Eq. (6)):** Position one representative point $x_v \in \mathcal{B}_k \cap \mathcal{B}_l$ per vertex $v = \{k, l\} \in \mathcal{V}$ by solving the convex optimization problem:
     $$\min_{\{x_v\}} \sum_{\{v, w\} \in \mathcal{E}} \|x_v - x_w\|_2 \quad \text{subject to} \quad x_v \in \mathcal{B}_k \cap \mathcal{B}_l, \;\; \forall v = \{k, l\} \in \mathcal{V}$$
     and assign each edge $\{v, w\} \in \mathcal{E}$ the Euclidean weight $\|x_v - x_w\|_2$. In our code, representative-point optimization uses a smoothed objective and `L-BFGS-B` rather than an exact conic solve.

2. **Online Polygonal Phase — Shortest Path & Iterative Shortening (§IV of [2]):**
   - **Augmented Line Graph & Dijkstra (§IV-A):** Perform stabbing queries to find all boxes containing $p^{\text{init}}$ and $p^{\text{term}}$, connect them to incident vertices in $G$ with Euclidean edge weights, and run Dijkstra's algorithm. If no path exists, immediately return an **infeasibility certificate**; otherwise extract the initial safe box sequence $s_1, \dots, s_N$.
   - **Polygonal Curve Optimization (§IV-B, Eq. (7)):** For a fixed box sequence $s_1, \dots, s_N$, minimize the Euclidean length of the polygonal curve with nodes $y_0 = p^{\text{init}}, y_1, \dots, y_{N-1}, y_N = p^{\text{term}}$:
     $$\min_{y_1, \dots, y_{N-1}} \sum_{j=1}^{N} \|y_j - y_{j-1}\|_2 \quad \text{subject to} \quad y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}, \;\; j = 1, \dots, N-1$$
   - **Dual-Based Box Sequence Improvement (§IV-B, Eqs. (8)–(9) & Appendix A):** At each interior node $y_j$, query all boxes $\mathcal{B}_k$ containing $y_j$ and evaluate the closed-form minimum-norm dual multiplier $\lambda^* = \min\{c_2, \max\{c_1, 0\}\}$ derived from KKT complementary slackness. Under the exact KKT assumptions in [2], a multiplier norm above 1 identifies a potential improvement by inserting the box. Our implementation applies this test to approximately optimized waypoints and re-optimizes after insertion; it does not independently certify a strict decrease at every numerical step.

3. **Small-Scale Scaling Study (§VII-B of [2]):**
   - Reproduce the 2D randomized box-grid generator from §VII-B (boxes centered on integer grid $\{1, \dots, P\}^2$ with random horizontal/vertical elongation) at a reduced scale—$P \in \{5, 10, 20\}$ corresponding to $K \in \{25, 100, 400\}$ boxes—to measure offline preprocessing time, online polygonal time, and graph size ($|\mathcal{V}|, |\mathcal{E}|$) on log–log plots, comparing empirical growth rates against Table I and Fig. 8 of [2].

### 2.4.2 Components Explicitly NOT Reproduced from FPP [2]

1. **Smooth Phase (§V of [2]):**
   - We **do not** reproduce piecewise Bézier curve parameterization, the nonconvex optimal-control problem (23) minimizing squared $L_2$ norms of higher-order derivatives (velocity/acceleration/jerk/snap), the alternating *Projection QP / Tangent SOCP* solver (§V-C), the geometric trust-region update ($\kappa$), or traversal-time ($T_j$) optimization.
   - *Rationale:* Our benchmark evaluates 2D geometric shortest-path planning (Euclidean length) across Visibility Graph + A\*, FPP, GCS, and PRM\*. Excluding the Smooth Phase ensures a fair, apples-to-apples comparison on identical geometric objectives.
2. **Large-Scale 3D Quadrotor Experiment (§VII-C of [2]):**
   - We do not reproduce the 3D village environment ($K = 10{,}150$ boxes, differential flatness, minimum-snap $D = 4, M = 9$).
3. **Commercial MIQP Comparison (§VII-D) & Extensions (§VIII of [2]):**
   - We do not reproduce the MIQP benchmark against CPLEX/Gurobi/MOSEK, nor the extensions in §VIII (boundary derivative constraints, unspecified final time $T$, derivative bounds, multiple waypoints, and general non-box convex sets).

> **FPP and GCS use different optimality evidence.**
> FPP [2] is a heuristic for path quality. It can find a path or establish disconnection within its safe-box cover $\mathcal{S}$, but it does not calculate a lower bound for the optimal length. Our separate GCS implementation computes a lower bound from a convex relaxation [4].
>
> For the 2D maps, we report the path-length gap against the VG + A\* reference, rather than treating an FPP path as certified optimal:
> $$\text{Optimality Gap (\%)} = \frac{L_{\text{algo}} - L^*_{\text{VisGraph}}}{L^*_{\text{VisGraph}}} \times 100\%$$

# 3. Problem Formulation

## 3.1 Workspace and Configuration Space

Let the bounded workspace be

$$
W=[x_{\min},x_{\max}]\times[y_{\min},y_{\max}]\subset\mathbb{R}^{2}.
$$

Let $\mathcal{O}=\{O_1,\ldots,O_k\}$ denote polygonal obstacles, and let $q_s,q_g\in W$ denote the start and goal. The robot is modeled as a **point**. We define the free space as

$$
C_{\mathrm{free}}=W\setminus\bigcup_{i=1}^{k}\operatorname{int}(O_i).
$$

Thus, obstacle interiors are forbidden but contact with polygon boundaries is allowed. The environment is static and fully known; dynamic obstacles, robot thickness, turning-radius constraints, and acceleration limits are outside the current model.

## 3.2 Input, Feasibility, and Objective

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

## 3.3 Shared Collision Checking and Data Interface

All final reported paths are validated under the team's original collision rules from `src/geometry.py`. Individual planners can use distinct internal geometric predicates, so this does not claim their internal kernels are identical on every input. The 30-map benchmark avoids touching rectangles and zero-width slits. `validate_instance` checks workspace bounds, obstacle polygons, and valid start/goal locations. `free_segment` tests whether a straight segment stays within the workspace and avoids all obstacle interiors; obstacle-edge contact is permitted. `length` sums Euclidean distances between consecutive waypoints.

Common output fields include `success`, `path`, `path_length`, `offline_time`, `online_time`, and `status`. The VG implementation also reports `total_time`, `n_nodes`, and `n_edges`; `n_regions` is reserved for region-based methods. Current VG `offline_time` is **graph-build time including start and goal**, so it should not be interpreted as query-independent preprocessing. For fair runtime comparison, report total wall-clock planning time as well as method-specific stage times.

## 3.4 Comparison Metrics

The unit of analysis is a planner run on a specified map. A run **succeeds** only if it returns a start-to-goal path whose every continuous segment passes the shared collision rule. For a set of $R$ attempted runs, including errors and timeouts, the success rate is $100S/R$ percent, where $S$ is the number of successes. Path length $L(P)$, defined above in map coordinate units, is undefined for a run without a valid path.

For a valid polyline $P$, define **minimum continuous-segment obstacle clearance** as

$$
c(P)=\min_{0\le j<m}\min_{1\le i\le k}\operatorname{dist}([p_j,p_{j+1}],O_i).
$$

Clearance is computed over the entire polyline, not just its waypoints. Since touching an obstacle boundary is allowed, a feasible path can have zero clearance. For an obstacle-free map the value is formally $+\infty$; for an unsuccessful run it is undefined. We define this metric for completeness, but do not report clearance measurements: the available path-reconstruction records were not sufficient to establish a verified clearance dataset.

For nonzero consecutive segment vectors $v_j=p_j-p_{j-1}$, define **polyline smoothness** as total absolute turning angle

$$
\Theta(P)=\sum_{j=1}^{m-1}\arccos\!\left(\operatorname{clip}\!\left(
\frac{v_j\cdot v_{j+1}}{\|v_j\|_2\|v_{j+1}\|_2},-1,1\right)\right).
$$

Repeated consecutive waypoints must be removed before calculating turning angles. A straight path has $\Theta=0$ radians; a failed run has no defined value. As with clearance, this metric was not measured in the verified benchmark results.

**Timing** is elapsed wall-clock seconds from the documented run protocol, reported in milliseconds in Section 9. Offline and online labels follow each method's implementation; total time is their sum within each run before aggregation. VG construction includes the query endpoints; PRM* spends its specified 1.0-second roadmap budget before its terminal search. Neither total time nor final path length is a time-to-first-solution or cost–time curve.

**Work and memory** are recorded only where the implementation exposes them. PRM* `collision_checks` counts segment-kernel calls on candidate edges, and `expanded` counts non-stale A* node pops. `n_regions` is the number of FPP safe boxes or GCS CDT regions, not a common operation counter. VG's graph nodes/edges and FPP/GCS graph or candidate counts have different meanings. Peak RSS is the child process's maximum resident set size in bytes (MiB = bytes/$2^{20}$); it includes interpreter, imports and libraries, so it is not incremental algorithm memory.

For a successful path $P_A$ from method $A$, the length gap relative to the VG optimum is

$$
\operatorname{Gap}_A(\%)=100\frac{L(P_A)-L(P_{\mathrm{VG}})}{L(P_{\mathrm{VG}})}.
$$

The gap is meaningful only when both paths use the same geometric model and the VG reference is valid. It is undefined for a failed run. Within a map, medians, first quartiles $Q_1$, third quartiles $Q_3$, and $\operatorname{IQR}=Q_3-Q_1$ summarize available measurements across seeds or repeats. Group summaries first take one median per map, then summarize the ten map medians; seeds on one map are not independent environments. Statistical comparisons use paired map-level values and state their tie and multiple-testing rules. **Undefined** means a mathematical quantity has no value for that run (for example, length after failure); **unavailable** or `N/A` means a valid quantity was not recorded by that method/protocol (for example, VG collision-check count); a measured **zero** is retained as zero, never substituted for either case.

## 3.5 Algorithmic Landscape

VG + A* can give an exact Euclidean shortest path under ideal point-robot polygonal assumptions, but naive graph construction is expensive as the number of vertices grows. FPP represents free space by safe convex boxes and uses a connectivity/optimization structure whose behavior depends on the box decomposition. GCS uses convex relaxation and rounding to propose feasible paths with a relaxation-based lower bound. PRM* produces feasible paths via random sampling; its asymptotic-optimality result concerns increasing samples under suitable assumptions, not guaranteed finite-sample optimality. These distinctions motivate evaluating both solution quality and cost on the same maps.

# 4. Visibility Graph + A*

## 4.1 Overview

The Visibility Graph (VG) converts planar geometric path planning into a shortest-path problem on a finite weighted graph. For a point robot among polygonal obstacles, a shortest route can be represented by straight segments between the start, goal, and selected obstacle vertices. Our implementation uses **pairwise visibility checks** followed by **A\*** search; it does not implement rotational sweep.

![Visibility graph and A* route on M01](figures/M01_full_graph.png)

*Figure 4.1. M01: light-blue lines are valid visibility edges and the highlighted route is the A* shortest path.*

## 4.2 Visibility Graph Construction

Define $G=(V,E)$ with

$$
V=\{q_s,q_g\}\cup\bigcup_{i=1}^{k}\operatorname{vertices}(O_i).
$$

A pair of vertices $(u,v)$ forms an edge exactly when the segment between their coordinates lies in $C_{\mathrm{free}}$. Its weight is $w(u,v)=\|u-v\|_2$. Since the point robot can travel in either direction, edges are undirected.

**Pseudocode 1 — BuildVisibilityGraph**

```text
Input: validated instance I
V = [start, goal] + all polygon vertices
adj = empty adjacency list for every node
for i = 0 to |V| - 1:
    for j = i + 1 to |V| - 1:
        if free_segment(I, V[i], V[j]):
            w = EuclideanDistance(V[i], V[j])
            add (j, w) to adj[i]
            add (i, w) to adj[j]
return V, adj
```

The algorithm tests $|V|(|V|-1)/2$ unordered pairs. Its adjacency lists store each undirected edge twice; consequently, the number of graph edges is half the sum of adjacency-list lengths.

## 4.3 A* Shortest-Path Search

A* chooses a node according to $f(v)=g(v)+h(v)$, where $g(v)$ is the best discovered start-to-$v$ cost and the heuristic is the straight-line distance to the goal:

$$
h(v)=\|v-q_g\|_2.
$$

The triangle inequality gives $h(u)\leq w(u,v)+h(v)$, so this heuristic is **consistent** (and therefore admissible) on the weighted visibility graph. The implementation uses `heapq`, a `dist` dictionary of best discovered costs, and `parent` pointers for route reconstruction. Outdated heap entries are skipped.

**Pseudocode 2 — AStar**

```text
Input: graph G, start s, goal t
dist[s] = 0; parent = empty map
push (h(s), 0, s) into min-heap Q
while Q is not empty:
    (f, g, u) = pop minimum from Q
    if g is worse than dist[u]: continue
    if u == t: return reconstructed parent path
    for each (v, w) in adj[u]:
        ng = g + w
        if ng improves dist[v]:
            dist[v] = ng
            parent[v] = u
            push (ng + h(v), ng, v) into Q
return empty path
```

## 4.4 Correctness and Optimality

First, every inserted visibility edge passes the shared collision test, so concatenating graph edges gives a feasible path. Second, for a point robot among polygonal obstacles, one globally shortest Euclidean path bends only at obstacle vertices (or is the direct start–goal segment); hence the full visibility graph contains such a path. Third, A* with nonnegative edge weights and a consistent heuristic returns a graph-shortest route. Together, these properties imply that VG + A* recovers a globally shortest path **under the stated geometric model and exact-predicate assumptions**.

The number of graph vertices is finite, so the search terminates. Floating-point geometry and a specific computational collision checker introduce practical numerical considerations; the theoretical guarantee should not be extended to a finite-size robot or to motion with curvature/dynamic constraints.

## 4.5 Complexity

Let $n$ be the total number of polygon vertices and $V=n+2$. The naive builder tests $O(V^2)=O(n^2)$ candidate pairs. Under a standard computational-geometry model in which a segment is tested against all $O(n)$ obstacle edges, this costs $O(n)$ per candidate and yields **$O(n^3)$ graph-construction time**. Shapely's concrete implementation may have different constant factors and internal costs, so $O(n^3)$ describes the algorithmic model rather than a formally measured library bound.

A* takes $O((V+E)\log V)$ with a binary heap under the usual graph-search accounting. As a visibility graph can be dense ($E=O(V^2)$), the search is at most $O(n^2\log n)$ under this bound. The graph uses $O(V+E)=O(n^2)$ space in the worst case.

The theoretical **rotational-sweep** visibility-graph construction processes obstacle vertices by angle around each source while maintaining visibility information. Under standard assumptions, it can construct the full graph in $O(n^2\log n)$ time. **Rotational sweep is discussed for comparison only and was not implemented in this project.**

## 4.6 M01–M04 Sanity-Check Results

VG + A* was run 30 times on each fixed map. Path lengths are deterministic; reported timing values below are medians with the first and third quartiles. The build and search medians are computed independently, so their sum need not equal the median total time.

| Map | Nodes | Edges | Path length | Build (ms) | A* search (ms) | Total (ms) |
|---|---:|---:|---:|---:|---:|---:|
| M01 | 6 | 8 | 17.4164 | 1.405 (1.288–1.624) | 0.0125 (0.0110–0.0150) | 1.419 (1.299–1.638) |
| M02 | 14 | 41 | 26.5251 | 18.122 (17.957–18.217) | 0.0243 (0.0207–0.0286) | 18.147 (17.978–18.246) |
| M03 | 10 | 26 | 20.0926 | 6.477 (6.446–6.560) | 0.0169 (0.0151–0.0190) | 6.497 (6.464–6.578) |
| M04 | 30 | 103 | 30.0725 | 172.251 (170.116–173.884) | 0.0805 (0.0748–0.0890) | 172.333 (170.206–173.962) |

*Table 4.1. Times over 30 runs per sanity-check map: median (Q1–Q3), from `results/visibility_summary.csv`.*

For M01, the route follows $(2,10)\to(8,7)\to(12,7)\to(18,10)$, with analytically verified length

$$
L^*=\sqrt{6^2+3^2}+4+\sqrt{6^2+3^2}=4+2\sqrt{45}\approx17.4164.
$$

All four sanity-check maps yielded feasible paths. Graph construction dominates total measured runtime, especially for M04 (about $99.95\%$ of its median total time). These four maps differ in vertex count and arrangement, so they alone do not establish a scaling law; the separate controlled current-code sweep is in Section 8.5.

![Visibility graph and route in the narrow passage](figures/M03_full_graph.png)

*Figure 4.2. M03 demonstrates feasible routing through a narrow corridor.*

![Visibility graph and route in the complex environment](figures/M04_full_graph.png)

*Figure 4.3. M04 has the largest number of visibility nodes and edges among the four sanity-check maps.*

## 4.7 Limitations and Role as Baseline

The planner assumes perfect knowledge of static obstacles, point-robot geometry, and allowed boundary contact. The naive visibility builder may become costly on large maps. Its reported graph-build time is not pure query-independent preprocessing because the start and goal are included in graph construction. Nevertheless, for the defined model it provides a useful **optimal-length reference** for FPP and PRM*; gaps should only be calculated for successful collision-free paths under matching conditions.

# 5. Partial FPP

We implemented the offline preprocessing and online polygonal phases of FPP [2] using Python (Section 5.2). We first checked its paths on M01–M04 and then applied the same implementation to B01–B30. The separate 25/100/400-box paper-reproduction results are in Section 10.

---

## 5.1 Problem Formulation & Safe-Box Decomposition

Let $\mathcal{W} = [x_{\min}, x_{\max}] \times [y_{\min}, y_{\max}] \subset \mathbb{R}^2$ be a bounded 2D workspace with polygonal obstacles $\mathcal{O}_1, \dots, \mathcal{O}_m$. The free space is covered by a collection of $K$ axis-aligned convex safe boxes:
$$\mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}, \quad \mathcal{B}_k = \{x \in \mathbb{R}^d \mid l_k \le x \le u_k\}.$$

For the shared 2D axis-aligned benchmarks (`M01`–`M04` and `instances/benchmark30`), we construct an **exact maximal safe-box cover** (`decompose_to_safe_boxes` in `src/fpp.py`) by partitioning $\mathcal{W}$ along all obstacle boundary coordinates and enumerating all maximal empty rectangles via 2D prefix sums. This guarantees zero conservatism loss ($\mathcal{S} = \mathcal{C}_{\text{free}}$) while preserving the pairwise box overlaps required by FPP.

---

## 5.2 Algorithm Design & Convex Formulations

FPP decouples planning into an **offline preprocessing phase** (query-independent) and an **online polygonal phase** (per start–goal query $(p^{\text{init}}, p^{\text{term}})$).

### 5.2.1 Phase 1: Offline Preprocessing (§III)

1. **Overlap Line Graph Construction:** Construct an undirected graph $G = (\mathcal{V}, \mathcal{E})$ where:
   - Each vertex $v = \{k, l\} \in \mathcal{V}$ corresponds to a nonempty pairwise box intersection $\mathcal{I}_v = \mathcal{B}_k \cap \mathcal{B}_l \neq \emptyset$ ($k < l$).
   - Two vertices $u, v \in \mathcal{V}$ are connected by an edge $\{u, v\} \in \mathcal{E}$ if their corresponding intersections share a common box ($u \cap v \neq \emptyset$).
2. **Representative Point Optimization (Eq. 6):** Instead of fixing edge weights at intersection centroids, FPP assigns each vertex $v \in \mathcal{V}$ a representative point $x_v \in \mathcal{I}_v$ by solving the convex program:
   $$\min_{\{x_v\}_{v \in \mathcal{V}}} \sum_{\{u, v\} \in \mathcal{E}} \Vert{}x_u - x_v\Vert{}_2 \quad \text{subject to} \quad l_v \le x_v \le u_v, \; \forall v \in \mathcal{V}.$$
   Edge weights are set to $w_{uv} = \Vert{}x_u^* - x_v^*\Vert{}_2$. In `src/fpp.py`, we solve a smoothed Euclidean objective ($\sqrt{\Vert{}x_u - x_v\Vert{}_2^2 + \varepsilon}$) using bound-constrained `L-BFGS-B`.

### 5.2.2 Phase 2: Online Polygonal Phase (§IV)

1. **Augmented Dijkstra & Infeasibility Certificate:** Identify stabbing boxes $\mathcal{K}_{\text{init}} = \{k \mid p^{\text{init}} \in \mathcal{B}_k\}$ and $\mathcal{K}_{\text{term}} = \{k \mid p^{\text{term}} \in \mathcal{B}_k\}$.
   - If $\mathcal{K}_{\text{init}} \cap \mathcal{K}_{\text{term}} \neq \emptyset$, return the direct straight-line segment $[p^{\text{init}}, p^{\text{term}}]$.
   - Otherwise, augment $G$ with temporary source/sink nodes connected to all vertices $v \in \mathcal{V}$ incident to $\mathcal{K}_{\text{init}}$ and $\mathcal{K}_{\text{term}}$ with Euclidean weights $\Vert{}x_v^* - p^{\text{init}}\Vert{}_2$ and $\Vert{}x_v^* - p^{\text{term}}\Vert{}_2$, and run Dijkstra's algorithm.
   - If no path exists in the augmented graph, **certify infeasibility** and return `no_path`.
   - Otherwise, extract the initial sequence of $N$ overlapping boxes $s = (s_1, \dots, s_N)$.
2. **Continuous Waypoint Optimization (Eq. 7):** Given a box sequence $s = (s_1, \dots, s_N)$, optimize $N - 1$ continuous waypoints $y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}$ (with $y_0 = p^{\text{init}}$ and $y_N = p^{\text{term}}$) to minimize Euclidean polyline length:
   $$\min_{y_1, \dots, y_{N-1}} \sum_{j=0}^{N-1} \Vert{}y_{j+1} - y_j\Vert{}_2 \quad \text{subject to} \quad \max(l_{s_j}, l_{s_{j+1}}) \le y_j \le \min(u_{s_j}, u_{s_{j+1}}).$$
3. **Dual Optimality Check & Iterative Box Insertion (Eqs. 8–9):** At each optimized waypoint $y_j^*\in\mathcal B_{s_j}\cap\mathcal B_{s_{j+1}}$ for $1\le j<N$, inspect candidate boxes $k \notin s$ containing $y_j^*$. Using adjacent segment directions, compute the minimum-norm dual multiplier $\nu_k^*$ for inserting $k$ between $s_j$ and $s_{j+1}$. In the exact KKT analysis of [2], $\Vert{}\nu_k^*\Vert{}_2>1$ indicates a descent direction. Our finite-iteration smoothed `L-BFGS-B` implementation uses this test heuristically; it does not certify a strict numerical length decrease. A `used_boxes` set prevents box repetitions, and Eq. (7) is re-solved after insertion.

---

## 5.3 Pseudocode

```text
Algorithm 1: FPP Offline Preprocessing (§III)
Input:  Safe boxes B_1, ..., B_K (with bounds l_k, u_k)
Output: Weighted overlap line graph G = (V, E, w), representative points {x_v*}

1: V <- empty, E <- empty
2: for k = 1 to K do
3:     for l = k + 1 to K do
4:         if max(l_k, l_l) <= min(u_k, u_l) then
5:             Add vertex v = {k, l} to V with intersection box I_v = B_k ∩ B_l
6: for each box k = 1 to K do
7:     Connect all pairs of vertices u, v in V incident to box k with edge {u, v} in E
8: Approximately optimize smoothed Eq. 6 via L-BFGS-B for representative points
9: Set edge weights w_{uv} <- ||x_u* - x_v*||_2 for all {u, v} in E
10: return G = (V, E, w), {x_v*}
```

```text
Algorithm 2: FPP Online Polygonal Phase (§IV)
Input:  Preprocessed G = (V, E, w), {x_v*}, start p_init, goal p_term
Output: Collision-free polygonal path P = (p_init, y_1*, ..., y_{N-1}*, p_term) or INFEASIBLE

1: K_init <- {k | p_init in B_k};  K_term <- {k | p_term in B_k}
2: if K_init == empty or K_term == empty then return INFEASIBLE
3: if K_init ∩ K_term != empty then return [p_init, p_term]
4: Augment G with source s_0 (to K_init) and sink s_T (to K_term); run Dijkstra(G_aug, s_0, s_T)
5: if dist[s_T] == inf then return INFEASIBLE
6: Extract initial box sequence s = (s_1, ..., s_N) from shortest vertex path
7: Approximately optimize smoothed Eq. 7 for P = (y_0, y_1, ..., y_N)
8: used <- set(s)
9: repeat
10:    inserted <- False
11:    for j = 1 to N - 1 do
12:        Find k in stabbing_boxes(y_j*) \ used maximizing dual norm ||nu_k*||_2 (Eqs. 8-9)
13:        if ||nu_k*||_2 > 1 + tol then
14:            Insert k between s_j and s_{j+1} in s; add k to used; inserted <- True
15:    if inserted then re-solve Eq. (7) to update P
16: until not inserted or max_iters reached
17: Validate every segment of P via shared collision checker (free_segment)
18: return P
```

---

## 5.4 Complexity, Guarantees, and Limitations

### 5.4.1 Complexity & Guarantees
- **Offline Preprocessing:** Pairwise box intersection takes $O(K^2 d)$; line graph edges scale as $\vert{}\mathcal{E}\vert{} = O\big(\sum_{k=1}^K \deg(k)^2\big)$ (linear $O(K)$ for local covers); each `L-BFGS-B` step for Eq. (6) costs $O(\vert{}\mathcal{E}\vert{}d)$.
- **Online Polygonal Phase:** Augmented Dijkstra searches the line graph; waypoint optimization (Eq. 7) has $O(Nd)$ gradient work per iteration for $N$ active path boxes, which can be much smaller than $K$; dual checks cost $O(N\Delta d)$ per iteration. These per-step expressions do not bound the number of numerical optimizer iterations.
- **Soundness & Infeasibility Certificate:** For box-sequence index $1\le j\le N$, both $y_{j-1}$ and $y_j$ lie in $\mathcal B_{s_j}$. Convexity therefore keeps the entire segment $\overline{y_{j-1}y_j}$ in the safe box. Disconnection in $G_{\text{aug}}$ provides a deterministic **infeasibility certificate** on $\mathcal{S}$.

### 5.4.2 Limitations
1. **No Smooth / Bézier Trajectory Phase (§V Excluded):** Per `docs/fpp_scope.md`, our implementation outputs piecewise-linear polygonal paths minimizing Euclidean length. Smooth Bézier curves, higher-order derivative costs (velocity/acceleration/jerk/snap), and traversal-time optimization are excluded to maintain a fair geometric comparison against Visibility Graph and PRM\*.
2. **Axis-Aligned Obstacle Assumption & AABB Conservatism:** `decompose_to_safe_boxes` is exact ($\mathcal{S} = \mathcal{C}_{\text{free}}$) on axis-aligned rectangular obstacles (such as `M01`–`M04` and all 30 maps in `benchmark30`). On general **non-axis-aligned (rotated) or concave polygons**, bounding-box approximation inflates obstacles ($\mathcal{S} \subsetneq \mathcal{C}_{\text{free}}$), which can swallow `start`/`goal` or block narrow diagonal corridors—causing **false infeasibility** or detours.
3. **Homotopy-Class Lock-In (Heuristic Suboptimality):** Unlike GCS MICP [4], FPP is a heuristic with **no lower-bound certificate**. Fixing the box sequence via Dijkstra can lock the path into a longer corridor when multiple routes exist (observed on `M04_complex_maze`; see Section 8.3 for the GCS/FPP distinction).

---

## 5.5 QA & Test Results (`M01`–`M04` and 30-Map Benchmark)

All outputs were verified using the shared collision validator (`src/geometry.py:free_segment`) and `pytest tests/test_fpp.py` (`28 passed`). Optimality gap is measured against the exact Visibility Graph shortest path $L^*$:
$$\text{Gap (\%)} = 100 \times \frac{L_{\text{FPP}} - L^*}{L^*}.$$

### 5.5.1 Shared Maps (`M01`–`M04`)

| Map | Safe Boxes ($K$) | Line Graph ($\Vert{}V\Vert{}, \Vert{}E\Vert{}$) | VisGraph $L^*$ | FPP Length ($L$) | Optimality Gap (%) | Offline (ms) | Online (ms) | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `M01_simple` | 4 | (4, 4) | 17.416 | 17.416 | **0.00%** | 6.20 | 5.34 | `ok` |
| `M02_cluttered` | 9 | (17, 52) | 26.525 | 26.525 | **0.00%** | 24.78 | 9.19 | `ok` |
| `M03_narrow_passage` | 3 | (2, 1) | 20.093 | 20.093 | **0.00%** | 9.08 | 10.98 | `ok` |
| `M04_complex_maze` | 23 | (84, 589) | 30.073 | 30.783 | **+2.36%** | 162.96 | 10.87 | `ok` |

*Table 5.1. Authored FPP sanity-check results on M01–M04; these maps are excluded from the B01–B30 benchmark aggregates.*

![FPP Safe Boxes and Paths on M01–M04](figures/fpp_M01_M04_paths.png)

*Figure 5.1. Safe boxes and paths on the four sanity-check maps.*

### 5.5.2 Extended 30-Map QA (`instances/benchmark30`)

Executed via `experiments/qa_fpp_benchmark30.py` (raw log in `results/fpp_benchmark30_qa.csv`), validating endpoint matching, workspace bounds, continuous segment safety, false `no_path`, optimality gap, and runtime:

| Category | Maps ($n$) | Axis-Aligned | Success | Valid Paths | False `no_path` | Safe Boxes ($K$) | Gap Median / Max | Offline Med (ms) | Online Med (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Simple (`B01`–`B10`)** | 10 | 10 / 10 | 10 / 10 | 10 / 10 | 0 | 4 | 0.00% / 0.00% | 1.4 | 2.2 |
| **Cluttered (`B11`–`B20`)** | 10 | 10 / 10 | 10 / 10 | 10 / 10 | 0 | 13 | 0.00% / 0.00% | 24.5 | 6.6 |
| **Narrow (`B21`–`B30`)** | 10 | 10 / 10 | 10 / 10 | 10 / 10 | 0 | 9–10 | 0.00% / 0.00% | 12.8 | 4.0 |
| **All 30 Maps** | **30** | **30 / 30** | **30 / 30** | **30 / 30** | **0** | **4–13** | **0.00% / 0.00%** | **12.8** | **3.9** |

*Table 5.2. Separate FPP QA run on B01–B30; source: `results/fpp_benchmark30_qa.csv`.*

> **Timing note:** the times in this table come from FPP's separate QA run (`results/fpp_benchmark30_qa.csv`). They must not be compared with the times of the other algorithms. The four-algorithm comparison in Section 9 uses a common run on one machine (`results/benchmark30/`).

- **Summary:** FPP achieves **30/30** valid paths, **0** false `no_path`, and **0.00%** optimality gap across all 30 axis-aligned maps, with median online runtime of **3.9 ms** (4.0 ms on narrow passages). For the reduced-scale paper scaling study ($K \in \{25, 100, 400\}$), see **Section 10**.

# 6. Graphs of Convex Sets (GCS)

GCS [4] splits the free space into convex regions and searches for a sequence of regions and a path through them at the same time. We solve one convex relaxation of this problem, which gives a lower bound on the path length, and then round it to a collision-free path, which gives an upper bound. The gap between the two bounds is a certificate of quality that FPP and PRM\* do not provide.

This is an independent implementation in `src/gcsplan/gcs/`, not a reproduction of a GCS paper. The triangulation (`triangle`) and the convex solver (Clarabel, through `cvxpy`) are external libraries; the graph, the optimisation model, the rounding and the path extraction are our own code. The report uses **one fixed configuration** (see *Configuration and Limitations* below).

---

## 6.1 Convex Decomposition

We compute a **constrained Delaunay triangulation (CDT)** of $C_{\mathrm{free}}$. Every obstacle edge and workspace edge is kept as a triangle edge, no extra points are inserted, and triangles inside obstacles are removed. The result is a set of closed triangles

$$
X_v=\{x\in\mathbb{R}^2 : A_v x\le b_v\},\quad v\in V,\qquad \bigcup_{v\in V}X_v=C_{\mathrm{free}} .
$$

For the valid polygonal inputs considered here, the constrained triangulation covers the modeled free space without intentional approximation. If the $k$ obstacles are disjoint and do not touch the workspace boundary, and have $n$ vertices in total, the triangulation has exactly

$$
K=(n+4)+2k-2
$$

triangles. For example, M04 has $n=28$ and $k=7$, which gives $K=44$. Hence $K=O(n)$, and the number of adjacent pairs is also $O(n)$.

Two regions are adjacent when they share an edge. Each adjacent pair gives two directed edges $u\to v$ and $v\to u$. For a query, we add a source $s$ with an edge to every region that contains $q_s$, and a target $t$ with an edge from every region that contains $q_g$. We write $E$ for the set of all directed edges.

![Triangulation and GCS path on M04](figures/M04_gcs.png)

*Figure 6.1. GCS on M04. The free space is divided into 44 triangles. The blue triangles form the chosen region sequence, and the red line is the shortest path through them. Its length, 30.07, equals the visibility-graph optimum.*

## 6.2 Optimisation Model

Each region $v$ on the path gets a point $x_v$, the point where the path **enters** $v$. The path is the polyline through these points, and its cost is its Euclidean length. For every used edge $u\to v$ between two regions we require

$$
x_v\in X_u\cap X_v .
$$

Then $x_u$ and $x_v$ both lie in the convex set $X_u$, so the whole segment between them is collision-free. Without this condition, a segment between two neighbouring triangles could cut through an obstacle corner.

For each edge $e=(u,v)$, let $y_e$ be the flow on the edge, and let $z_e=y_e x_u$ and $z'_e=y_e x_v$ be scaled copies of its end points. (Section 8.3 uses the letters $y$ and $z$ the other way round.) The program is

$$
\min\ \sum_{e\in E}\lVert z'_e-z_e\rVert_2
$$

subject to:

1. **Flow.** One unit leaves $s$ and one unit enters $t$. At every region, inflow equals outflow and is at most 1.
2. **Point conservation.** At every region $v$, $\sum_{e\ \text{into}\ v}z'_e=\sum_{e\ \text{out of}\ v}z_e$, so the path leaves from the point at which it entered.
3. **Regions.** $A_u z_e\le b_u y_e$ and $A_v z'_e\le b_v y_e$. If $y_e=0$, these force $z_e=z'_e=0$, because the regions are bounded.
4. **Entry points.** $A_u z'_e\le b_u y_e$ on every edge between two regions, which is the condition $x_v\in X_u$ above.
5. **Start and goal.** $z_e=y_e q_s$ on source edges and $z'_e=y_e q_g$ on target edges.
6. **Two-cycle elimination.** Extra linear constraints that stop flow from going $u\to v\to u$. They hold for every simple path, so they do not change the exact optimum, but they tighten the relaxation.

With $y_e\in\{0,1\}$ this is a mixed-integer convex program whose optimum we call $\mathrm{OPT}$. With $y_e\in[0,1]$ it is a single second-order cone program (SOCP), the **relaxation**, whose optimum is the lower bound $\mathrm{LB}$. Our method solves only the relaxation; it does not solve the mixed-integer program.

## 6.3 Rounding

The relaxation may spread the flow over several region sequences. Following the rounding approach of Marcucci et al. [5], we sample candidate sequences from the flow and solve a convex problem for each one. We add deterministic candidates, which are tried first. The candidates come from three sources:

- **Greedy:** a depth-first search that always tries the edge with the largest flow first.
- **Flow decomposition:** repeatedly take the path with the largest bottleneck flow and subtract it, up to 10 paths.
- **Random walks:** a depth-first walk that picks the next edge with probability proportional to its flow, up to 10 new sequences in at most 100 walks.

For a fixed sequence $P=(v_1,\dots,v_m)$, the best path is a small convex problem, the **restriction**:

$$
R(P)=\min\ \sum_{i=1}^{m}\lVert x_i-x_{i-1}\rVert_2
\quad\text{s.t.}\quad x_0=q_s,\ x_m=q_g,\ x_i\in X_{v_i}\cap X_{v_{i+1}} .
$$

The shortest restriction found is returned as the path, and its length is the upper bound $\mathrm{UB}$.

**Pseudocode 3 — GCS**

```text
Input: map I, start q_s, goal q_g, random generator rng
# offline: independent of the query
regions = ConstrainedDelaunayTriangulation(free space of I)
graph   = one node per region, two directed edges per shared triangle edge
# online
attach s to every region containing q_s, and every region containing q_g to t
if t is not reachable from s: return "no path"
LB, y = solve the relaxation (one SOCP)
UB = infinity
for P in [greedy path] + [up to 10 flow-decomposition paths]:
    UB, path = keep the better of (UB, path) and Restriction(P)
    if (UB - LB) / LB < 1e-6: return path, LB, UB      # certified optimal
repeat at most 100 times, until 10 new sequences have been tried:
    P = random walk from s to t guided by y, using rng
    if P is new:
        UB, path = keep the better of (UB, path) and Restriction(P)
        if (UB - LB) / LB < 1e-6: return path, LB, UB
return path, LB, UB
```

## 6.4 Correctness

**Every returned path is collision-free.** Consecutive points $x_{i-1}$ and $x_i$ both lie in the convex region $X_{v_i}\subseteq C_{\mathrm{free}}$, so the segment between them does too.

**Bounds.** $\mathrm{LB}\le\mathrm{OPT}\le\mathrm{UB}$. The relaxation minimises the same objective over a larger set, which gives the first inequality. Every restriction value is the length of a feasible path, which gives the second. For $q_s\ne q_g$ it follows that

$$
\frac{\mathrm{UB}-\mathrm{OPT}}{\mathrm{OPT}}\ \le\ \frac{\mathrm{UB}-\mathrm{LB}}{\mathrm{LB}} .
$$

The right-hand side is computed in every run. It is a guarantee **after** the run, up to solver tolerance; there is no bound on it in advance.

**An exact cover loses nothing.** *Claim:* if obstacles do not touch each other or the workspace boundary, then $\mathrm{OPT}=L^*$, the true shortest length.

*Proof sketch.* Every feasible GCS path is a collision-free path, so $\mathrm{OPT}\ge L^*$. Conversely, take a shortest path. It is a polyline, and the triangles cover all of it, so it can be cut into pieces that each lie in one triangle. Where the path passes through a triangle vertex, the triangles around that vertex are connected through shared edges, because no two obstacles meet there; we insert them with zero-length pieces. If a triangle appears twice, we shortcut inside it, which does not make the path longer because the triangle is convex. The result is a feasible GCS path of length at most $L^*$. $\square$

So with this cover, any gap between $\mathrm{UB}$ and $L^*$ comes from the rounding step, not from the decomposition.

**Termination.** There is one SOCP, at most 21 restrictions and at most 100 random walks. A walk never enters a region twice, so it is finite.

**Infeasibility.** If the goal cannot be reached in the region graph, the method reports "no path" without calling the solver. Under the same separation condition as in the claim, the cover is exact and connected, so this answer is a **proof** that no path exists. If the goal can be reached, the greedy search always finds a candidate, so a path is returned.

## 6.5 Complexity

The general GCS shortest-path problem is NP-hard [4] (see Section 8.3). The planar problem that we encode with it can be solved in polynomial time, for example by the visibility graph. The value of GCS is that it combines region choice and path optimisation in one convex model.

| Step | Cost | Stage |
| :--- | :--- | :--- |
| Triangulation | $O(n\log n)$ with standard algorithms; $K=O(n)$ regions | Offline |
| Region graph | $O(K)$ edges | Offline |
| Attach $q_s$ and $q_g$, reachability test | At most $O(K)$ | Online |
| Relaxation | One SOCP with $5\lvert E\rvert$ variables, $\lvert E\rvert$ cones and $O(\lvert E\rvert)$ linear constraints; polynomial time with an interior-point method | Online |
| Random walks | $O(\lvert E\rvert)$ each, at most 100 | Online |
| Restrictions | At most 21 SOCPs, each with a number of variables linear in the length of the sequence | Online |

*Table 6.1. GCS implementation stage and model-size accounting.*

Since $\lvert E\rvert=O(K)=O(n)$ for a triangulation, the model has linear size in the number of obstacle vertices.

## 6.6 Configuration and Limitations

| Setting | Value |
| :--- | :--- |
| Decomposition | CDT, no inserted points |
| Relaxation solver | Clarabel, tolerances $10^{-8}$, one thread |
| Rounding | Greedy, up to 10 flow paths, up to 10 random paths in at most 100 walks |
| Early stop | $(\mathrm{UB}-\mathrm{LB})/\mathrm{LB}<10^{-6}$ |
| Random seeds | 30 per map |

*Table 6.2. Frozen GCS benchmark configuration (`experiments/configs/benchmark30.yaml`).*

**Why CDT.** For the supported polygonal inputs, the triangulation represents the free space without a manually selected grid resolution. An axis-aligned box grid, in contrast, can close a passage narrower than a cell.

**Why not the exact program.** Solving the mixed-integer program in *Optimisation Model* above would return the optimum $\mathrm{OPT}$ together with a proof of optimality from the solver. We do not use it in the benchmark for three reasons:

- **Cost.** The general problem is NP-hard [4], so the solution time of a mixed-integer solver can grow exponentially with the size of the map. The relaxation is a single convex problem.
- **No need for a second reference.** In this project, the visibility graph already gives the exact optimum $L^*$ against which every method is measured.
- **No shorter paths to gain on our maps.** Relaxation and rounding already reach $L^*$ on all 30 benchmark maps (Section 9).

The price is that our method cannot prove optimality by itself when the relaxation is weak, which is the case on these maps (Section 9.4).

**Limitations.**

- The rounding is a heuristic. It can miss the best region sequence, and then the returned path is longer than $L^*$ even though the cover is exact.
- A large certified gap does not mean that the path is bad: the relaxation itself can be loose.
- The method solves an optimisation problem for every query, while a visibility graph needs only a graph search once it is built.
- If two obstacles touch at a single point, the triangles on the two sides are not adjacent, so GCS treats that point as blocked. The benchmark maps have positive clearance between obstacles, so this case does not occur there.

# 7. Probabilistic Roadmap* (PRM*)

PRM\* [3] does not use the geometry of the obstacles directly. It draws random points in the free space, connects nearby points whose segment is collision-free, and searches the resulting graph (the **roadmap**). More samples give a better roadmap, so the method trades computation time for path quality. The implementation is our own (`src/gcsplan/prm/`); it uses the kd-tree of `scipy` and the spatial index of `shapely` as infrastructure.

---

## 7.1 Connection Radius

Let $N$ be the number of roadmap vertices, including the start $q_s$ and the goal $q_g$. In the plane, PRM\* connects vertices within the radius

$$
r(N)=\gamma\sqrt{\frac{\log N}{N}},\qquad
\gamma>\gamma^*=2\sqrt{\frac{3}{2}}\sqrt{\frac{\mu(C_{\mathrm{free}})}{\pi}},
$$

where $\mu(C_{\mathrm{free}})$ is the area of the free space [3]. The radius shrinks as $N$ grows, but slowly enough that each vertex still has about $\log N$ neighbours:

- With a radius that shrinks faster, the roadmap can fall apart into separate components.
- With a fixed radius, the number of neighbours grows linearly in $N$, and so does the cost per sample.

We use $\gamma=1.1\,\gamma^*$, just above the threshold that the theory requires, and compute $\mu(C_{\mathrm{free}})$ exactly for each map.

## 7.2 Algorithm

A run has a fixed **time budget** instead of a fixed number of samples. We grow one roadmap in batches until the budget is used, so no work is thrown away. Each new vertex $v$ is connected to earlier vertices within $r(v)$, the radius for the number of vertices at that moment. Edges found earlier with a larger radius are kept. The roadmap therefore contains every edge of the standard PRM\* roadmap on the same points.

**Pseudocode 4 — PRM\* with a time budget**

```text
Input: map I, start q_s, goal q_g, budget B, random generator rng
# offline: roadmap construction
V = [q_s, q_g]; E = empty; U = union-find on V
repeat
    draw a batch of uniform random points; reject points inside obstacles
        (first batch: 100 points; later: 25 % of the current samples, at least 64)
    build a kd-tree on V and the new points
    for each new point v, in order:
        for each earlier vertex u with distance(u, v) <= r(number of vertices so far):
            if segment (u, v) is collision-free:
                add edge (u, v) with weight distance(u, v) to E
                Union(u, v) in U
        add v to V
until B is used       # checked between groups of edge tests; unfinished points are dropped
# online: query
if Find(q_s) != Find(q_g): return "no path in this roadmap"
return AStar((V, E), q_s, q_g) with the straight-line heuristic
```

**Data structures.**

- The **kd-tree** finds all vertices within the radius without comparing every pair.
- A **spatial index** on the obstacle bounding boxes selects the obstacles near a segment, and only those are tested exactly.
- **Union-find** records which vertices are connected, so a disconnected query is answered without a search. It never skips an edge test, because PRM\* needs all edges within the radius to improve the path.

![PRM* roadmap and path on M04](figures/M04_prm_star.png)

*Figure 7.1. PRM\* on M04 with only 400 samples (seed 42), so that the roadmap stays readable. The best path in this sparse roadmap takes the lower route and has length 32.00, against an optimum of 30.07. With 10,000 samples and the same seed, PRM\* uses the middle corridor and the length falls to 30.47.*

## 7.3 Correctness and Guarantees

**Every returned path is collision-free**, because each roadmap edge passes the exact segment test before it is added.

The theorem numbers below follow the arXiv version of [3] (arXiv:1105.1186).

**Probabilistic completeness [3, Theorem 22].** If a path with positive clearance exists, the probability that PRM\* finds one tends to 1 as the number of samples grows.

**Asymptotic optimality [3, Theorem 34].** If $\gamma>\gamma^*$ and the problem has a *robustly optimal* solution, the length of the PRM\* path converges to the optimum almost surely as the number of samples grows. A shortest path among polygons touches obstacle corners, so it has no clearance itself. For path length as the cost, robust optimality only requires *weak clearance*: the optimal path can be deformed continuously into a path with positive clearance, and every intermediate path also has positive clearance. The 30 benchmark maps satisfy this, because the obstacles are separated, the start and goal do not touch them, and the path can be moved slightly away from each corner.

Our implementation adds start and goal as single roadmap vertices, grows the roadmap incrementally and retains edges discovered at earlier radii. These design choices are compatible with the intended PRM* connectivity behavior, but finite-budget results should be interpreted from our measured runs rather than inferred directly from the asymptotic theorem.

Both guarantees describe the limit. For a finite budget they give **no bound** on the length of the returned path, which is why we measure the gap against the visibility graph over many seeds.

**No proof of infeasibility.** "No path in this roadmap" never proves that no path exists. The following argument is our own and is not taken from [3].

*Argument.* Take a map in which a wall separates $q_s$ from $q_g$, and open a gap of width $w$ in it. A path now exists. PRM\* finds one only if a sampled edge passes through the gap, or a sample falls inside it. For a fixed number of samples, the probability of both events tends to 0 as $w\to 0$. So for any number of samples there is a solvable map on which PRM\* almost always fails. $\square$

This is a real difference from the visibility graph and from GCS on an exact cover, which can prove infeasibility.

**Termination.** Construction stops when the budget is used, after finishing the current group of edge tests, and A\* runs on a finite graph.

## 7.4 Complexity

Let $c$ be the cost of one segment test. When vertex $v$ is added, the expected number of earlier vertices within the radius is at most

$$
v\cdot\frac{\pi\,r(v)^2}{\mu(C_{\mathrm{free}})}=\frac{\pi\gamma^2}{\mu(C_{\mathrm{free}})}\log v=O(\log N).
$$

Summing over all vertices gives $O(N\log N)$ expected edge tests.

| Step | Expected cost | Stage |
| :--- | :--- | :--- |
| Sampling | $O(N)$ samples, for a fixed fraction of free area | Offline |
| kd-tree builds | $O(N\log N)$ in total, because batch sizes grow geometrically | Offline |
| Edge tests | $O(N\log N\cdot c)$; the dominant step | Offline |
| Roadmap storage | $O(N\log N)$ edges | Offline |
| A\* query | $O(N\log^2 N)$ in the worst case with a binary heap | Online |

*Table 7.1. Expected PRM* work under the stated sampling and geometric assumptions.*

With a time budget, $N$ is not chosen in advance: it is the number of vertices reached when the time is over. A map with more expensive collision tests therefore gets fewer samples.

## 7.5 Configuration and Limitations

| Setting | Value |
| :--- | :--- |
| Connection rule | Radius, $\gamma=1.1\,\gamma^*$ |
| Roadmap budget | 1.0 s per run |
| Random seeds | 50 per map |
| Threads | 1 |

*Table 7.2. Frozen PRM* benchmark configuration (`experiments/configs/benchmark30.yaml`).*

These values were fixed before the final benchmark. Section 8.6 reports a **separate exploratory** radius-sensitivity sweep on M01–M03; it does not select a best gamma or provide an independent test on B01–B30. Budget sensitivity was not measured.

**Limitations.**

- **The offline time is set by us.** PRM\* uses its full budget on every map, even when a good path is found much earlier. Its time of about 1 s is a setting, not a measured speed, and must not be ranked against the times of the other methods.
- **Results depend on the machine.** A faster computer places more samples in the same second. The number of samples reached is recorded for every run.
- **Narrow passages are difficult.** The chance of sampling a passage is proportional to its area, so thin corridors may stay disconnected or give long detours.
- **Paths are not smoothed.** The path passes through random points instead of exact obstacle corners, so it is normally slightly longer than $L^*$.

# 8. Algorithm Analysis

This section relates the four active implementations to their theoretical bounds and to separate current-code scaling, profiling, and PRM* radius-sensitivity experiments. The original 2,700-run comparison remains in Section 9; the FPP paper reproduction remains in Section 10.

---

## 8.1 Formal Problem Definition & Mathematical Structure

### 8.1.1 The Combinatorial–Continuous Problem in a Safe-Box Cover
Let $\mathcal{W} \subset \mathbb{R}^d$ ($d = 2$ in our benchmarks) be a bounded workspace with free space $\mathcal{C}_{\text{free}}$, covered by $K$ axis-aligned convex safe boxes:
$$\mathcal{B}_k = \{x \in \mathbb{R}^d \mid l_k \le x \le u_k\} \subseteq \mathcal{C}_{\text{free}}, \quad k \in \{1, \dots, K\}, \qquad \mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}.$$

Given $p^{\text{init}}, p^{\text{term}} \in \mathcal{S}$, the **Polygonal Shortest Path Problem in $\mathcal{S}$** seeks a finite sequence of overlapping safe boxes $s = (s_1, \dots, s_N)$ (with $p^{\text{init}} \in \mathcal{B}_{s_1}$, $p^{\text{term}} \in \mathcal{B}_{s_N}$, and $\mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}} \neq \emptyset$) together with continuous transition waypoints $y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}$ ($j = 1, \dots, N-1$) solving:
$$\min_{N \ge 1,\; s \in \{1,\dots,K\}^N} \left[ \min_{y_1, \dots, y_{N-1}} \sum_{j=0}^{N-1} \|y_{j+1} - y_j\|_2 \;\; \text{s.t.} \;\; \max(l_{s_j}, l_{s_{j+1}}) \le y_j \le \min(u_{s_j}, u_{s_{j+1}}) \right],$$
where $y_0 = p^{\text{init}}$ and $y_N = p^{\text{term}}$.

* **Why the Global Problem is Nonconvex:** Although the inner problem (for a fixed box sequence $s$) is a convex Second-Order Cone Program (SOCP), the outer choice of $s$ is discrete and combinatorial. Different sequences $s$ correspond to different topological homotopy classes around obstacles, creating multiple local minima.

### 8.1.2 Smooth Surrogate and Numerical Optimization
In `src/fpp.py`, both the offline representative-point problem (Eq. 6) and the online polygonal waypoint problem (Eq. 7) minimize sums of Euclidean norms $\sum_e \|u_e - v_e\|_2$, which are not differentiable at coincident points. In the implementation we use the smooth surrogate:
$$\phi_\varepsilon(z) = \sqrt{\|z\|_2^2 + \varepsilon}, \quad \nabla \phi_\varepsilon(z) = \frac{z}{\sqrt{\|z\|_2^2 + \varepsilon}}, \quad \varepsilon = 10^{-10}\text{ (offline)},\; 10^{-12}\text{ (online)}.$$

For any $z$, the difference from the Euclidean norm is between $0$ and $\sqrt{\varepsilon}$. For a polygonal objective with $N$ terms this gives:
$$0 \le \sum_{j=0}^{N-1} \phi_\varepsilon(y_{j+1} - y_j) - \sum_{j=0}^{N-1} \|y_{j+1} - y_j\|_2 \le N \sqrt{\varepsilon}.$$
The bound is $10^{-6}$ per term for online $\varepsilon=10^{-12}$ and $10^{-5}$ per term for offline $\varepsilon=10^{-10}$. The offline objective contains graph-edge terms rather than path segments, so its total bound uses the number of those terms. This is a bound on the change in objective at a fixed feasible point, **not** an accuracy or convergence guarantee for `L-BFGS-B`. Returned paths are checked separately for collision validity.

### 8.1.3 KKT Duality Behind Iterative Box Insertion (Eqs. 8–9)
At an optimal solution $y^* = (y_1^*, \dots, y_{N-1}^*)$ of Eq. (7) for a fixed sequence $s$, consider an interior waypoint $y_j^*$ and an unused candidate box $\mathcal{B}_k$ ($k \notin s$) that contains $y_j^*$. Inserting $\mathcal{B}_k$ between $\mathcal{B}_{s_j}$ and $\mathcal{B}_{s_{j+1}}$ splits $y_j^*$ into two waypoints $y_j^-, y_j^+$ constrained to $\mathcal{B}_{s_j} \cap \mathcal{B}_k$ and $\mathcal{B}_k \cap \mathcal{B}_{s_{j+1}}$, respectively.

Let the incoming and outgoing unit segment directions be:
$$\lambda_1 = \frac{y_j^* - y_{j-1}^*}{\|y_j^* - y_{j-1}^*\|_2}, \qquad \lambda_2 = \frac{y_{j+1}^* - y_j^*}{\|y_{j+1}^* - y_j^*\|_2}.$$
By KKT stationarity and complementary slackness (Appendix A of [2]), the current path remains locally optimal under the insertion of $\mathcal{B}_k$ if and only if there exists a dual multiplier $\nu_k \in \mathbb{R}^d$ (representing the subgradient of the zero-length middle segment $\|y_j^+ - y_j^-\|_2$) satisfying $\|\nu_k\|_2 \le 1$ and the coordinate-wise box-boundary sign conditions induced by $\mathcal{B}_{s_j}, \mathcal{B}_k, \mathcal{B}_{s_{j+1}}$. Computing the closed-form minimum-norm multiplier $\nu_k^*$ yields an exact local descent test:
* If $\|\nu_k^*\|_2 \le 1$: inserting $\mathcal{B}_k$ cannot locally shorten the path.
* If $\|\nu_k^*\|_2 > 1$ under the exact KKT conditions of [2], insertion supplies a local descent direction for the exact fixed-sequence problem. Our finite-iteration, smoothed implementation uses this as a heuristic test; it does not certify a strict decrease in the returned numerical length.

---

## 8.2 Soundness, Termination, and Fine-Grained Complexity

### 8.2.1 Proof Sketches of Core Properties
* **Soundness (Continuous Collision-Free Guarantee):** Set $y_0=p^{\mathrm{init}}$, $y_N=p^{\mathrm{term}}$, and $y_j\in\mathcal B_{s_j}\cap\mathcal B_{s_{j+1}}$ for $1\le j<N$. For each segment index $1\le j\le N$, both endpoints $y_{j-1}$ and $y_j$ belong to $\mathcal B_{s_j}$ (using the start and goal memberships at the two boundaries). Convexity gives $[y_{j-1},y_j]\subseteq\mathcal B_{s_j}\subseteq C_{\mathrm{free}}$. This proves continuous feasibility for a valid safe-box sequence; the implementation also validates the output against the shared geometry kernel.
* **Finite Termination:**
  1. *Offline:* Pairwise box checks iterate over $\binom{K}{2}$ pairs; `L-BFGS-B` is capped at `maxiter` iterations.
  2. *Online Dijkstra:* All edge weights $w_{uv} = \|x_u^* - x_v^*\|_2 \ge 0$ are non-negative, ensuring Dijkstra terminates in finite time without negative-cycle issues.
  3. *Online Box Insertion:* `used_boxes` prevents repeating an inserted box, and `plan` has `max_iters=15`. The finite set of boxes and iteration cap ensure termination; numerical optimization does not by itself prove strict monotonic improvement.

### 8.2.2 Fine-Grained Time & Space Complexity

Let $m$ be the number of polygonal obstacles, $K$ the number of safe boxes, $d$ the workspace dimension, $|\mathcal{V}|$ and $|\mathcal{E}|$ the line-graph vertex and edge counts, $N$ the number of boxes along the active path ($N \ll K$), and $\Delta = \max_x |\{k \mid x \in \mathcal{B}_k\}|$ the maximum box-overlap degree at a point.

| Subroutine | Time Complexity | Space Complexity | Dominant Bottleneck / Notes |
| :--- | :--- | :--- | :--- |
| **Safe-Box Decomposition** (`decompose_to_safe_boxes`) | $O(g_xg_y m+g_x^2g_y^2)$ for the implemented cell scan and rectangle enumeration, with $g_x,g_y\le2m+1$ | $O(g_xg_y+K)$ | Prefix sums make each candidate occupancy query constant time; offline only. |
| **Line Graph Construction** (§III-A) | $O\big(K^2 d + \sum_{k=1}^K \deg(k)^2\big)$ | $O(Kd + |\mathcal{V}|d + |\mathcal{E}|)$ | Pairwise box intersections and a CSR graph; $|\mathcal V|$ and $|\mathcal E|$ need not be linear in $K$. |
| **Representative Points** (Eq. 6, `L-BFGS-B`) | $O(I_{\text{off}} |\mathcal{E}| d)$ | $O(m_{\text{mem}} |\mathcal{V}| d)$ | $m_{\text{mem}} = 10$ (L-BFGS history); query-independent offline cost. |
| **Augmented Dijkstra** (§IV-A) | Graph-search cost depends on the CSR graph and SciPy implementation | $O(|\mathcal{V}| + |\mathcal{E}|)$ graph storage | `scipy.sparse.csgraph.dijkstra`; no specific heap implementation is asserted here. |
| **Waypoint Optimization** (Eq. 7, `L-BFGS-B`) | $O(I_{\text{on}} N d)$ | $O(m_{\text{mem}} N d)$ | **Decoupled from $K$:** scales only with active path length $N$. |
| **Dual Box Insertion Check** (Eqs. 8–9) | $O(N \Delta d)$ per iteration | $O(N + K)$ | Closed-form $O(d)$ check per candidate box; $\le I_{\text{ins}}$ iterations. |

*Table 8.1. Implementation-oriented FPP subroutine costs; $I_{\mathrm{off}}$ and $I_{\mathrm{on}}$ are actual optimization iterations, not convergence guarantees.*

---

## 8.3 GCS vs. FPP: NP-Hardness, Lower-Bound Certificates, and Infeasibility

### 8.3.1 NP-Hardness of Shortest Path in Graphs of Convex Sets (GCS)
In Marcucci et al. [4], the general **Shortest Path Problem in Graphs of Convex Sets (SPP-GCS)** is proven **NP-hard**, even when all sets are simple convex polytopes (or boxes) and edge costs are Euclidean distances.
* **Source of Hardness:** Unlike standard graph shortest paths (where edge weights are fixed constants), the traversal cost across a convex set $\mathcal{B}_k$ depends on the *entry* and *exit* points $(y_{j-1}, y_j)$, which in turn depend on the entire upstream and downstream sequence of sets. This couples exponential discrete path selection with continuous geometry (analogous to why 3D Euclidean shortest paths among polyhedra are NP-hard [6], whereas 2D polygonal shortest paths remain polynomial-time via Visibility Graphs [1]).

### 8.3.2 Lower-Bound Certificate: GCS MICP Perspective Relaxation vs. Heuristic FPP
The main distinction for our comparison is that GCS [4] supplies a relaxation lower bound, whereas FPP [2] does not:

* **GCS MICP & Perspective Relaxation (Provides Global Lower-Bound Certificate):**
  GCS formulates the shortest path problem as a Mixed-Integer Convex Program (MICP) with binary flow variables $z_e \in \{0, 1\}$ indicating whether edge $e = (u, v)$ is traversed. To avoid bilinear products $z_e x_v$, GCS introduces auxiliary spatial flow variables $y_e = z_e x_v$ constrained by the **perspective of each convex set**:
  $$(z_e, y_e) \in \tilde{\mathcal{X}}_v = \{(z, y) \mid z \ge 0,\; y \in z \mathcal{X}_v\}.$$
  Relaxing $z_e \in \{0, 1\}$ to $z_e \in [0, 1]$ produces a single convex SOCP whose optimal objective $L_{\text{LB}}$ is a **provable global lower bound** ($L_{\text{LB}} \le L^*_{\text{GCS}}$). Together with any rounded feasible path of length $L_{\text{UB}}$, GCS certifies that the solution is within $\frac{L_{\text{UB}} - L_{\text{LB}}}{L_{\text{LB}}} \times 100\%$ of the global optimum.

* **FPP (Heuristic — No Lower-Bound Certificate):**
  Solving the global GCS convex relaxation requires $O(|\mathcal{E}| d)$ perspective variables per query and becomes prohibitive when $K$ reaches thousands of boxes. FPP [2] deliberately **abandons the global convex relaxation** in favor of an offline line graph + online Dijkstra + local SOCP refinement. Consequently:
  1. FPP produces a feasible path, whose length is an **upper bound** on the optimum ($L_{\text{FPP}} \ge L^*$). It approximately optimizes waypoints within its chosen box sequence; it has **no general global-optimality guarantee or lower-bound certificate**.
  2. **Our Benchmark Evaluation Strategy:** For both M01–M04 and B01–B30, we measure the empirical gap against VG + A\* under the same point-robot model.

### 8.3.3 Infeasibility Certificate & Decomposition Conservatism
* **Exact Infeasibility Certificate on $\mathcal{S}$:**
  **Proposition:** *There exists a continuous collision-free path between $p^{\text{init}}$ and $p^{\text{term}}$ inside $\mathcal{S} = \bigcup_{k=1}^K \mathcal{B}_k$ if and only if $s_0$ and $s_T$ are connected in the augmented line graph $G_{\text{aug}}$.*
  *Proof Sketch:* ($\Rightarrow$) Any continuous curve $\gamma: [0, 1] \to \mathcal{S}$ is compact; covered by the closed boxes $\{\mathcal{B}_k\}$, consecutive transitions between boxes must pass through nonempty pairwise intersections $\mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}} \neq \emptyset$, which correspond to vertices in $\mathcal{V}$ linked by edges in $\mathcal{E}$. ($\Leftarrow$) Any path in $G_{\text{aug}}$ induces a sequence of overlapping boxes whose pairwise intersections contain waypoints $y_j$, yielding a valid continuous polyline in $\mathcal{S}$.
  Therefore, when Dijkstra returns $\text{dist}[s_T] = \infty$, FPP outputs a **deterministic infeasibility certificate** for $\mathcal{S}$ (explicitly verified by `test_infeasible_map` in `tests/test_fpp.py`).
* **Conservatism vs. Exactness:**
  In general non-axis-aligned or 3D spaces, box covers are conservative ($\mathcal{S} \subsetneq \mathcal{C}_{\text{free}}$), meaning infeasibility in $\mathcal{S}$ does not rule out a path through uncovered gaps of $\mathcal{C}_{\text{free}}$. However, on our 2D axis-aligned benchmarks (`M01`–`M04`), `decompose_to_safe_boxes` enumerates all maximal empty rectangles so that $\mathcal{S} = \mathcal{C}_{\text{free}}$ with zero area loss—making FPP's infeasibility certificate **exact for $\mathcal{C}_{\text{free}}$**.
* **Comparison with PRM\*:** PRM\* [3] is only *probabilistically complete*; when no path is found after $n$ samples, PRM\* cannot distinguish true infeasibility from insufficient sampling density.

---

## 8.4 Limitations of the Theoretical Model

FPP's axis-aligned safe-box construction can exclude valid free space around rotated or concave obstacles; it may also select a longer homotopy class, as M04 illustrates (+2.36% length gap relative to VG). GCS returns a valid relaxation lower bound, but rounding does not generally certify a globally optimal path. PRM* provides asymptotic rather than finite-budget optimality guarantees. These properties do not imply that successful planning on the 30 rectangular maps generalizes to arbitrary maps.

FPP's 25/100/400-box results are **paper reproduction evidence in Section 10**. The common 30-map experiment appears in **Section 9**. The studies below use new, separate protocols and are not pooled with either dataset.

## 8.5 Scaling and Profiling Experiments

The controlled generator in `analysis/configs/rubric_scaling.json` creates nested sets of 1, 2, 4, 8, and 16 separated axis-aligned rectangles (4–64 obstacle vertices) in a fixed workspace, at geometry seeds 2100–2102 with two timing repeats per method/map. All four active methods returned validated paths in the **120 geometry runs**. A further **12 PRM*** runs on one fixed four-obstacle map vary fixed sample count $N\in\{100,200,400,800\}$ at method seeds 1000–1002. These are current-code measurements, not archived E2/E3 numeric summaries or benchmark30 runs. These runs use their own recorded environment, source/configuration hashes and a working tree with local changes at measurement time. As a result, the commit ID alone does not fully describe the execution state. We keep these measurements separate from the frozen 30-map comparison.

![Current-code log–log runtime scaling](../results/rubric/scaling/runtime_loglog.pdf)

*Figure 8.1. Log–log runtime versus graph vertices (VG build), safe boxes (FPP offline), CDT regions (GCS pipeline), and fixed sample count (PRM*). Source: `results/rubric/scaling/runs.jsonl.gz`, `summary.csv`, and `fits.json`; generation: `analysis/rubric_scaling.py`.*

Descriptive ordinary-least-squares slopes over size medians are **3.00** for VG build (6–66 graph vertices), **2.18** for FPP offline work (4–66 safe boxes), **0.68** for GCS total pipeline (8–98 CDT regions), and **1.17** for fixed-sample PRM* time ($N=100$–800). The VG slope is consistent with the naive pairwise graph builder plus obstacle scans ($O(n^3)$ on this constant-size-rectangle family). FPP's coordinate-grid enumeration, pairwise box intersections and repeated numerical optimization have several size variables, so the measured slope against $K$ is not a tight bound. GCS model and Clarabel costs depend on graph structure and conditioning, not only region count. For PRM*, fixed-sample collision checks have a descriptive slope **1.25** against $N$; kd-tree candidate generation and segment checking dominate the roadmap build. The fixed-300-sample obstacle sweep has nearly flat collision-check counts as free area changes; it is not evidence of constant PRM* complexity. The four or five size points, one map family and one machine cannot establish asymptotic exponents.

![Unprofiled stage times on the scaling profile map](../results/rubric/profiles/stage_times.pdf)

*Figure 8.2. Unprofiled stage medians on an eight-rectangle map; separate cProfile files identify expensive functions. Source: `results/rubric/profiles/{vg,fpp,gcs,prm}.json` and `.prof`; generation: `analysis/rubric_scaling.py`.*

VG spends most time building pairwise visibility edges, with Shapely geometry construction prominent in cProfile; A* is small on this case. FPP spends most time constructing its line graph and optimizing representative points, including NumPy scatter accumulation and L-BFGS-B objective evaluations. GCS spends most time in Clarabel's relaxation solve, with restriction solving also material. PRM* spends most time constructing the roadmap and testing candidate segments, rather than in the terminal A* query. Profiled function times include instrumentation overhead; Figure 8.2 uses ordinary wall timing. The full raw profiles and stage definitions are in `results/rubric/profiles/`.

## 8.6 PRM* Connection-Radius Sensitivity

To test sensitivity to the connection radius, we used M01–M03 as exploration maps, with **50 paired seeds (1000–1049)** per map and $\gamma/\gamma^*\in\{1.0,1.1,1.5\}$. Every configuration used the same one-second roadmap budget and algorithm revision. All **450/450** runs returned valid paths; no error or timeout occurred. The median gaps to each map's VG length (%) were:

| Map | $\gamma/\gamma^*=1.0$ | Baseline 1.1 | 1.5 |
| --- | ---: | ---: | ---: |
| M01 | 0.437 | 0.420 | 0.433 |
| M02 | 0.263 | 0.260 | 0.277 |
| M03 | 0.205 | 0.211 | 0.186 |

*Table 8.2. Median successful-run length gap, 50 seeds per cell. Source: `results/rubric/prm_gamma.jsonl.gz` and `prm_gamma_summary.csv`; configuration: `analysis/configs/prm_gamma.json`.*

![Exploratory PRM* radius sensitivity](figures/rubric_prm_gamma.pdf)

*Figure 8.3. Success, gap and collision-check summaries on M01–M03. Source: `results/rubric/prm_gamma_summary.csv`; generation: `analysis/prm_gamma.py`.*

Larger radius values generally consumed more edge-check work and reached fewer samples within the fixed growth budget; quality did not improve monotonically across maps. Exact paired map-level sign tests of success rates and median gaps, with Holm adjustment within each family, all have adjusted $p=1.0$ (`prm_gamma_comparisons.csv`). Only three maps were used, so the test has limited power. The results show sensitivity under these settings, not a general recommendation for a particular radius. We did not select a new radius based on these exploration runs.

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
| GCS | CDT cover, mixed rounding (Section 6) | 30 seeds |
| PRM\* | $\gamma=1.1\,\gamma^*$, 1.0 s roadmap budget (Section 7) | 50 seeds |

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

- **FPP and GCS matched the VG reference length on all 30 maps.** This is an observation on these maps, not a guarantee. FPP is a heuristic, and on M04 its path is 2.36 % longer than $L^*$ (Section 5). The rounding step of GCS can also miss the best route.
- **PRM\* found a path in every recorded run, with a positive length gap.** Its path passes through random points and not through the exact obstacle corners. The largest gap, 1.47 %, occurs in the cluttered group, where the shortest path makes the largest detour.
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

For one start–goal query, we report total planning time as well as stage timings because the methods divide work differently. This is a descriptive comparison under our benchmark protocol, not an equal-budget competition. The VG offline time already includes the start and the goal. The FPP, GCS and PRM\* columns split differently: FPP and GCS can reuse their offline part for another query on the same map, and the PRM\* roadmap is built with the start and goal in it.

- **Observed runtimes.** VG had the lower median total time on Simple maps, while FPP had the lower median on Cluttered and Narrow maps. Section 9.6 tests these differences at the map level.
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

The reported lower bounds did not exceed the VG reference within numerical tolerance. In this benchmark they were generally **weak**: on every map it is equal to the straight-line distance of 18 up to solver tolerance. GCS therefore finds the shortest path on all maps, but cannot prove this by itself. We know that the paths are optimal only because the visibility graph confirms it.

## 9.5 Additional Recorded Metrics

These summaries come from the original **2,700 runs**; no additional planner executions were needed to calculate them. Every group cell first takes one within-map median, then summarizes ten map medians. `N/A` means that counter was not recorded or does not apply; it does not mean zero work. RSS is the peak resident set size of each **fresh child process**, including Python and imports, rather than incremental planner memory.

| Group | Method | Peak RSS median (MiB) | Regions median | Collision checks median [Q1, Q3] | A* expanded median [Q1, Q3] |
| --- | --- | ---: | ---: | ---: | ---: |
| Simple | VG | 35.7 | N/A | N/A | N/A |
| Simple | FPP | 71.1 | 4 | N/A | N/A |
| Simple | GCS | 71.9 | 8 | N/A | N/A |
| Simple | PRM* | 248.1 | N/A | 530,341 [527,247, 533,953] | 886 [812, 990] |
| Cluttered | VG | 35.8 | N/A | N/A | N/A |
| Cluttered | FPP | 71.4 | 13 | N/A | N/A |
| Cluttered | GCS | 73.2 | 26 | N/A | N/A |
| Cluttered | PRM* | 245.3 | N/A | 525,430 [523,809, 527,400] | 3,362 [3,107, 3,560] |
| Narrow | VG | 35.8 | N/A | N/A | N/A |
| Narrow | FPP | 71.3 | 10 | N/A | N/A |
| Narrow | GCS | 72.7 | 20 | N/A | N/A |
| Narrow | PRM* | 246.5 | N/A | 528,651 [526,861, 532,543] | 181 [165, 198] |

*Table 9.4. Existing benchmark child-process memory, FPP safe-box/GCS CDT region counts, and available PRM* work counters. Counter summaries are rounded to the nearest count; map-level medians can be fractional, and the CSV retains full precision. Sources: `results/rubric/benchmark_memory.csv` and `benchmark_metrics.csv`, reproduced by `analysis/rubric_wp1.py` from `results/benchmark30/runs.jsonl.gz`.*

PRM* `collision_checks` counts candidate-edge segment-kernel calls; `expanded` counts non-stale terminal A* pops. No matching collision or expansion counters were logged for VG, FPP or GCS, so cross-method work comparisons on those columns are unavailable. The PRM* path-length Q1–Q3 intervals are **18.833–19.114** (Simple), **22.463–22.848** (Cluttered), and **18.013–18.021** (Narrow) coordinate units. Corresponding gap Q1–Q3 intervals are **0.245–0.285%**, **0.635–0.694%**, and **0.046–0.053%**. These quartiles summarize map medians, not 500 independent environments. Complete Q1, Q3 and IQR values for every available metric are in `benchmark_metrics.csv`; memory quartiles are in `benchmark_memory.csv`.

We could not obtain a verified clearance or turning-angle dataset from the available reconstructions, so Section 9 does not compare those quantities. The existing path QA verifies collision validity and reported length only.

## 9.6 Paired Map-Level Tests

We used two-sided Wilcoxon signed-rank tests on the **30 map medians**, pairing results for the same map rather than treating repeated seeds as independent maps. Within each family, three p-values receive Holm correction. Zero paired differences are omitted from ranks; quality gaps within relative tolerance $10^{-6}$ are ties for testing only. The matched-pairs rank-biserial effect $r$ is positive when method A has the larger value. These comparisons describe this rectangular-map protocol; the fixed-budget PRM* run is excluded from the nonbudgeted time family.

| Family | Method A vs B | Nonzero map pairs | Holm-adjusted $p$ | $r$ (A minus B) |
| --- | --- | ---: | ---: | ---: |
| Gap vs VG | FPP vs VG | 0/30 | 1 | 0 |
| Gap vs VG | GCS vs VG | 0/30 | 1 | 0 |
| Gap vs VG | PRM* vs VG | 30/30 | $5.59\times10^{-9}$ | 1.00 |
| Total time, no fixed budget | FPP vs VG | 30/30 | $9.90\times10^{-5}$ | $-0.763$ |
| Total time, no fixed budget | GCS vs VG | 30/30 | $5.59\times10^{-9}$ | 1.00 |
| Total time, no fixed budget | GCS vs FPP | 30/30 | $5.59\times10^{-9}$ | 1.00 |

*Table 9.5. Paired tests on the original B01–B30 benchmark. Source: `results/rubric/comparison_tests.csv`; formulas and families: `results/rubric/README.md`.*

PRM* had a positive gap on every map. FPP's total time was lower than VG's on most paired maps under this exact hardware and implementation, while GCS total time was higher than both in these runs. These results do not establish general method superiority; the 30 environments are small, structured rectangles. All methods succeeded in every run, so success-rate tests have no variation.

## 9.7 Summary and Limitations

On these maps, VG + A\* is exact and fast, FPP and GCS match its path length, and PRM\* stays within 1.5 % of it.

- **The maps are small and regular.** They have one to four rectangles, so equal path lengths here do not imply equal quality on complex maps.
- **Rectangles are required for a fair comparison with our FPP**, which replaces each obstacle with its bounding box. VG, GCS and PRM\* also accept general polygons.
- **Times depend on the machine and the implementation.** For PRM\*, the path length depends on the machine too, because a faster computer draws more samples in the same second.

**Data.** The raw log is `results/benchmark30/runs.jsonl.gz`. Results for each map are in `per_map.csv`, and the tables above are generated from the raw log with `python -m analysis.benchmark30_report`.

# 10. FPP Paper Reproduction and Application

This section documents **Thư's standalone reproduction** of **Fast Path Planning Through Large Collections of Safe Boxes** (Marcucci et al., 2024) [2] and the direct application of the exact same FPP codebase (`src/fpp.py`) to the shared 30-map benchmark suite (`instances/benchmark30`).

> **Scope separation:** This section covers only the partial FPP reproduction (§III–§IV and §VII-B of [2]) and its application to the 30 maps. GCS and PRM* are independent methods (Sections 6–7); the common four-method benchmark is in Section 9.

---

## 10.1 Reproduction Setup: Scope, Solver, and Differences from [2]

* **Reproduced Source & Paper Reference:**
  * *Paper:* T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, *"Fast Path Planning Through Large Collections of Safe Boxes,"* arXiv:2305.01072v2, Jan. 2024 [2] (Offline Preprocessing §III, Online Polygonal Phase §IV, and 2D Scaling Study §VII-B).
  * *Code & Logs:* `src/fpp.py`, `experiments/reproduce_fpp.py`, `results/fpp_scaling.csv` (also copied as `results/paper_repro.csv`), `report/figures/fpp_scaling.png`.
* **Key Differences & Limitations vs. Original Paper:**
  1. **Reduced Scale:** Evaluated at $P \in \{5, 10, 20\}$ ($K \in \{25, 100, 400\}$ boxes, seed `0`) instead of up to $K = 10{,}000$ in [2] to fit local CPU budgets.
  2. **Solver Substitution:** Uses bound-constrained `L-BFGS-B` on a $C^\infty$-smoothed Euclidean surrogate ($\varepsilon = 10^{-10}$ offline, $10^{-12}$ online) rather than the paper's conic-solver workflow. The objective-perturbation bound in Section 8.1 does not certify numerical convergence to the exact SOCP optimum.
  3. **Excluded Phases:** Smooth/Bézier trajectory optimization (§V), 3D quadrotor experiments (§VII-C), MIQP benchmarks (§VII-D), and extensions (§VIII) are excluded (`docs/fpp_scope.md`).
  4. **Decomposition Scope:** On 2D polygonal maps, `decompose_to_safe_boxes` is exact ($\mathcal{S} = \mathcal{C}_{\text{free}}$) for axis-aligned obstacles, but becomes conservative (AABB inflation) on general rotated or concave polygons.

---

## 10.2 Paper Scaling Reproduction (§VII-B, $K \in \{25, 100, 400\}$)

Using the 2D randomized elongated-box grid generator from §VII-B of [2], we compare our line-graph growth and runtime against Table I of the original paper:

| Boxes ($K$) | Grid ($P \times P$) | $\|V\|$ (Ours / Paper [2]) | $\|E\|$ (Ours / Paper [2]) | FPP Path Length | Offline Time (s) | Online Time (s) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **25** | $5 \times 5$ | 42 / 38 | 150 / 127 | 6.642 | 0.0260 | 0.0330 |
| **100** | $10 \times 10$ | 221 / 179 | 1059 / 708 | 14.291 | 0.0253 | 0.0200 |
| **400** | $20 \times 20$ | 840 / 804 | 3951 / 3583 | 29.053 | 0.0938 | 0.0482 |

*Table 10.1. FPP paper-reproduction box-grid results, seed 0. Source: `results/fpp_scaling.csv`; script: `experiments/reproduce_fpp.py`.*

![FPP Reduced-Scale Log–Log Scaling Study (§VII-B)](figures/fpp_scaling.png)

*Figure 10.1. One-seed reduced-scale FPP paper reproduction. Source: `results/fpp_scaling.csv`; generated by `experiments/reproduce_fpp.py`.*

* **Graph Growth:** Increasing $K$ by $16\times$ ($25 \to 400$) scales $|\mathcal{V}|$ by $20.0\times$ and $|\mathcal{E}|$ by $26.3\times$ in this run. The table shows the paper's corresponding counts; the source of differences is not isolated here.
* **Offline/online split:** Offline preprocessing stays under **0.10 s** up to $K = 400$, while online polygonal planning is **20.0–48.2 ms** in these three runs. This is consistent with waypoint-gradient work depending on the active box sequence, but one seed does not establish a scaling law.

This one-seed, elongated-safe-box study is supporting structural evidence, not a current-code multi-seed scaling estimate. The independent current-code rectangle/region sweep and its limits appear in Section 8.5; its observations are not pooled with Table 10.1.

---

## 10.3 Application to the 30 Benchmark Maps & Cross-Algorithm Comparison

We applied the **exact same `src/fpp.py` solver** (without tuning or map-specific modifications) to all 30 maps in `instances/benchmark30/` (`experiments/qa_fpp_benchmark30.py`, raw log in `results/fpp_benchmark30_qa.csv`), validated under the shared `src/geometry.py:free_segment` collision checker.

### 10.3.1 FPP Results on B01–B30

The FPP-specific validity and timing results appear in **Table 5.2**. All 30 paths were collision-free and matched the VG reference length within the reported tolerance. The timings in that table come from a separate FPP QA run; cross-method timings are reported only in Section 9.

### 10.3.2 Interpretation Against the Common Benchmark

The separate FPP QA agrees with the common run's observation that FPP reached the VG length on B01–B30 (Section 9), while the common run supplies the comparable four-method timing and statistical tests. Exact axis-aligned box coverage removes decomposition conservatism on these maps, but **does not guarantee that Dijkstra chooses the globally shortest box corridor**. Agreement with VG is an empirical result, not a consequence of coverage alone. On M04, the FPP path is 2.36% longer than VG despite a valid box cover. On rotated or concave obstacles, bounding-box inflation can also make the cover conservative. The separate scaling and radius-sensitivity experiments in Section 8 are not part of the FPP paper reproduction.

# 11. Conclusion and Limitations

## 11.1 Summary of Findings

We implemented four algorithms for shortest-path planning in static 2D point-robot environments: **Visibility Graph + A\*** (VG), **partial Fast Path Planning** (FPP), **Graphs of Convex Sets** (GCS), and **Probabilistic Roadmap\*** (PRM*). Original maps **M01–M04** were used for sanity checks and visual diagnosis; the **30 fixed maps B01–B30** with axis-aligned rectangular obstacles provided the comparative experiment.

The benchmark contains **2,700 recorded runs**: 150 VG, 150 FPP, 900 GCS and 1,500 PRM*. Every run returned a path. The team separately reconstructed and checked all **2,400 GCS/PRM*** paths for collision validity and length consistency, and FPP passed its separate 30-map validity/false-infeasibility QA.

On the 30-map benchmark, **FPP and GCS matched the VG path length** within numerical tolerance, but this does not imply global optimality guarantees for either method. PRM* succeeded across all 1,500 runs; its median length gap was approximately **0.26%** on Simple, **0.68%** on Cluttered and **0.05%** on Narrow Passage maps, with a maximum observed gap of about **1.47%**.

In the recorded runs, VG had the lower median total time on Simple maps (**0.47 ms** versus FPP **1.0 ms**), while FPP had lower medians on Cluttered (**3.1 vs. 9.1 ms**) and Narrow (**2.2 vs. 4.5 ms**) maps. GCS median total times were around **10–15 ms**. PRM* used a **deliberately fixed one-second roadmap budget**; its approximately one-second total is therefore not evidence that it is intrinsically slower under equivalent work. The GCS relaxation generated lower bounds, but they were too weak to certify the paths as optimal; agreement with the VG baseline established their observed path-length optimality on these maps.

Our paper reproduction covers FPP's polygonal workflow at **25, 100 and 400 boxes**. We then applied the same solver to B01–B30; the GCS implementation was evaluated separately. On the distinct M04 sanity-check map, FPP produced a valid path approximately **2.36% longer than VG**, showing how its selected box corridor can be suboptimal.

Postprocessing of the original 2,700 runs provided memory measurements, region counts, available operation counters and map-level statistical tests (Section 9). In a separate scaling and profiling study, the main costs came from VG graph construction, FPP line-graph and representative-point work, GCS relaxation solving and PRM* roadmap construction. We also varied PRM* connection radius on three exploration maps; the effect on path quality was small and not monotonic (Section 8).

## 11.2 Limitations and Threats to Validity

1. **Map difficulty and generalization.** B01–B30 have only 1–4 separated, axis-aligned rectangular obstacles and fixed start/goal positions. Even the Narrow Passage maps yield nearly straight optimal routes. These results should not be generalized to complex mazes, more crowded geometry, irregular polygons or physical robots.
2. **Geometric model.** The robot is a point in a known static environment; obstacle interiors are forbidden and boundary contact is permitted. Although all reported paths are checked using `src/geometry.py`, some algorithms use separate internal geometric predicates, including an extra zero-width slit rule. The benchmark avoids touching obstacles; it does not prove the internal kernels are identical for all maps.
3. **Partial FPP reproduction.** The code uses axis-aligned bounding boxes for obstacles and may conservatively exclude valid corridors for rotated or concave polygons. The FPP box sequence can also lock into a longer homotopy class. No Bézier smoothing, 3D flight experiments or other excluded components of the source paper were implemented.
4. **GCS and PRM* guarantees.** GCS relaxation bounds are valid but weak in these runs; rounded feasible paths do not always have a certificate of global optimality. PRM* has asymptotic theoretical guarantees under assumptions, not finite-budget optimality or an infeasibility certificate.
5. **Runtime fairness.** The benchmark was executed on one documented machine/software environment. Offline and online stages have different reuse semantics, and PRM* is constrained by an imposed time budget. Timings should be interpreted for the exact stated protocol only, not as machine-independent speed rankings.
6. **Scope of the additional measurements.** The scaling fits use a small number of sizes in a separate rectangle family; the radius-sensitivity test uses only three exploration maps. Neither is evidence of performance on all polygonal environments. We also did not report verified clearance or turning-angle measurements, time to first feasible solution, or cost–time curves. Final path cost and total runtime do not replace these missing measurements.

## 11.3 Future Work

Future evaluation should include harder irregular maps, genuinely narrow corridors, varied start and goal positions and robots with nonzero size. It would also be useful to record clearance and turning angles from saved paths, and to track when planners first find a feasible path. Studying alternative safe-region covers and tighter GCS relaxations could clarify the current results.

## 11.4 Reproducibility and Submission

The exact input maps and generator are in `instances/benchmark30/` and `src/gcsplan/instances/axis_rectangles.py`. The common run configuration is `experiments/configs/benchmark30.yaml`, with raw and aggregated evidence under `results/benchmark30/`, including `runs.jsonl.gz`, `summary.csv`, `per_map.csv`, `path_qa.csv` and `env.json`. Additional benchmark summaries are generated by `analysis/rubric_wp1.py`; the separate PRM* radius study and scaling study are documented in `results/rubric/PRM_GAMMA.md` and `results/rubric/scaling/README.md`. FPP reproduction data are in `results/fpp_scaling.csv`; general rerun instructions are in `docs/REPRODUCE.md`. References, individual responsibilities and AI-tool use are summarized in Section 12.

# 12. References, Contributions, and AI-Use Disclosure

## 12.1 References

References are numbered in order of their use in the discussion.

[1] T. Lozano-Pérez and M. A. Wesley, “An algorithm for planning collision-free paths among polyhedral obstacles,” *Communications of the ACM*, vol. 22, no. 10, pp. 560–570, 1979. [Publisher record](https://doi.org/10.1145/359156.359164).

[2] T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, “Fast Path Planning Through Large Collections of Safe Boxes,” *arXiv:2305.01072v2*, 2024. [Paper record](https://arxiv.org/abs/2305.01072). This is the version identified as the reproduction target in Sections 2 and 10.

[3] S. Karaman and E. Frazzoli, “Sampling-based algorithms for optimal motion planning,” *The International Journal of Robotics Research*, vol. 30, no. 7, pp. 846–894, 2011. [Publisher record](https://doi.org/10.1177/0278364911406761).

[4] T. Marcucci, J. Umenberger, P. A. Parrilo, and R. Tedrake, “Shortest Paths in Graphs of Convex Sets,” *SIAM Journal on Optimization*, vol. 34, no. 1, pp. 507–532, 2024. [Publisher record](https://doi.org/10.1137/22M1523790).

[5] T. Marcucci, M. Petersen, D. von Wrangel, and R. Tedrake, “Motion planning around obstacles with convex optimization,” *Science Robotics*, vol. 8, no. 84, art. eadf7843, 2023. [Article record](https://doi.org/10.1126/scirobotics.adf7843).

[6] J. Canny and J. Reif, “New lower bound techniques for robot motion planning problems,” in *Proceedings of the 28th Annual IEEE Symposium on Foundations of Computer Science*, pp. 49–60, 1987. [Publication record](https://doi.org/10.1109/SFCS.1987.42).

## 12.2 Team Contributions

The three members contributed to different parts of the implementation, evaluation and presentation. The responsibilities below describe the team's division of work.

| Member | Technical and report responsibilities | Coordination and video responsibilities |
| --- | --- | --- |
| Hiếu | Visibility Graph + A* baseline; shared map and collision-checking contract; experimental environment setup; original-map figures; benchmark analysis and report integration. | Team leader; developed the report outline, coordinated integration, presented his algorithm and edited the video. |
| Thư | Partial FPP implementation and validation; FPP QA; 25/100/400-box reproduction; FPP sections of the report; support for other algorithms. | Responsible for the FPP presentation and recording. |
| Toàn | GCS and PRM* implementations; 30-map experiment runner and results; GCS/PRM* path QA; related report sections. | Responsible for the GCS/PRM* presentation and recording. |

**Contribution ratings (per member):** Hiếu **100%**; Thư **100%**; Toàn **100%**. These values express the team’s assessment of each member’s participation, not a division of the total workload into shares.

## 12.3 AI-Use Disclosure

The team used AI tools as assistants during the project. **ChatGPT and Codex** supported planning discussions, code and report review, debugging, analysis scripts for additional measurements, reference organization, and Markdown consolidation. Repository documentation also records the use of **Claude Code** for project planning, task preparation and development assistance. These tools did not replace the planning algorithms implemented in the repository or the recorded experimental runs.

AI-assisted material may include code, analysis and prose. Its inclusion does not by itself establish correctness; the underlying implementations, results and mathematical claims remain the responsibility of the team. The repository's `docs/ai_use.md` provides further project-level documentation of tool usage.

## 12.4 Reproducibility Pointers

The maps, configuration, raw benchmark data, FPP reproduction data, and rerun instructions are identified in Section 11.4 and `docs/REPRODUCE.md`.
