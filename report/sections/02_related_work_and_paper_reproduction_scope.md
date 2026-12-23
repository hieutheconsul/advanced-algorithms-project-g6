# Topic 3: Geometry-Guided Planning & Graphs of Convex Sets in 2D Polygonal Environments

## 1. Problem Formulation & Context

Consider a static, fully known 2D polygonal workspace $\mathcal{W} \subset \mathbb{R}^2$ populated by a finite set of closed polygonal obstacles $\mathcal{O} = \{O_1, O_2, \dots, O_m\}$. The collision-free configuration space is defined as:

$$\mathcal{C}_{\text{free}} = \mathcal{W} \setminus \bigcup_{i=1}^{m} \operatorname{int}(O_i)$$

Given an initial position $p^{\text{init}} \in \mathcal{C}_{\text{free}}$ and a terminal position $p^{\text{term}} \in \mathcal{C}_{\text{free}}$, the **2D Collision-Free Euclidean Shortest Path Problem** seeks a continuous, piecewise-smooth curve $p: [0, 1] \to \mathcal{C}_{\text{free}}$ satisfying $p(0) = p^{\text{init}}$ and $p(1) = p^{\text{term}}$ that minimizes the Euclidean arc length:

$$L(p) = \int_{0}^{1} \|\dot{p}(t)\|_2 \, dt$$

or, if $p^{\text{init}}$ and $p^{\text{term}}$ lie in disconnected components of $\mathcal{C}_{\text{free}}$, returns an **infeasibility certificate** proving that no collision-free path exists.

While the 2D Euclidean shortest path problem among polygonal obstacles is solvable in polynomial time, extending exact geometric methods to higher dimensions (3D and beyond) is NP-hard. Consequently, modern motion planning research has diverged into three distinct algorithmic paradigms, each trading off exactness, computational scalability, and representation overhead.

---

## 2. Three Algorithm Families

This project implements from scratch and benchmarks **four algorithms from three representative families** on a shared suite of 2D polygonal environments. FPP and GCS both belong to the convex-decomposition family:

### 2.1. Family 1: Exact Geometry-Guided Roadmap — Visibility Graph + A\* [1]
- **Underlying Paradigm:** Computational Geometry / Exact Cell-Boundary Roadmap.
- **Geometric Foundation:** A fundamental theorem of 2D Euclidean geometry states that any shortest collision-free path among polygonal obstacles is a polygonal chain whose interior vertices are strictly a subset of the reflex vertices of the obstacles (analogous to pulling a taut string around pegs).
- **Algorithmic Pipeline:**
  1. *Offline Construction:* Build the undirected Visibility Graph $G_{\text{vis}} = (V_{\text{vis}}, E_{\text{vis}})$, where $V_{\text{vis}}$ comprises all obstacle vertices (augmented online with $p^{\text{init}}$ and $p^{\text{term}}$). An edge $(u, v) \in E_{\text{vis}}$ exists if and only if the closed line segment $\overline{uv}$ does not intersect the open interior of any obstacle $O_i \in \mathcal{O}$. Each edge is weighted by $\|u - v\|_2$.
  2. *Online Query:* Execute A\* search on $G_{\text{vis}}$ using the Euclidean distance to $p^{\text{term}}$ as the heuristic $h(v) = \|v - p^{\text{term}}\|_2$, which is both **admissible** and **consistent**.
- **Role in Evaluation:** Because Visibility Graph + A\* is **complete** and **globally optimal** in 2D, its solution length $L^*$ serves as the exact *ground truth* for computing the empirical **optimality gap** of the other three algorithms.

### 2.2. Family 2: Convex Decomposition & Convex Optimization — Fast Path Planning (FPP, Polygonal Phase) [2]
- **Underlying Paradigm:** Free-Space Convex Decomposition + Graph Search + Second-Order Cone Programming (SOCP).
- **Geometric Foundation:** Instead of reasoning over nonconvex obstacle boundaries, the free space is conservatively approximated as a union of $K$ overlapping axis-aligned safe boxes:
  $$\mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}, \quad \mathcal{B}_k = \{x \in \mathbb{R}^2 \mid l_k \le x \le u_k\}$$
  Because every $\mathcal{B}_k$ is convex, any line segment whose endpoints lie in $\mathcal{B}_k$ is **continuously guaranteed to be collision-free**—eliminating dense discretization checks.
- **Algorithmic Pipeline:** Following Marcucci et al. [2], FPP decouples the NP-hard combinatorial choice of convex regions from continuous trajectory shaping:
  1. *Offline Preprocessing (§III):* Compute pairwise box intersections to build a *line graph* $G = (\mathcal{V}, \mathcal{E})$, and solve an SOCP to optimize *representative points* inside each intersection so that graph edge weights tightly approximate true traversal distances.
  2. *Online Polygonal Phase (§IV):* Connect $p^{\text{init}}$ and $p^{\text{term}}$ to $G$, run Dijkstra's algorithm to extract an initial feasible box sequence (or certify infeasibility within $\mathcal{S}$), and iteratively shorten the polygonal path by alternating between a banded SOCP and a closed-form dual box-insertion check.
- **Role in Evaluation:** Primary paper algorithm reproduced from scratch, illustrating how convex-set abstractions achieve ultra-fast online queries and continuous safety guarantees.

### 2.3. Family 3: Sampling-Based Planning — PRM\* (Probabilistic Roadmap\*) [3]
- **Underlying Paradigm:** Randomized Sampling + Asymptotically Optimal Roadmap.
- **Geometric Foundation:** Bypasses explicit geometric decomposition by uniformly sampling $n$ collision-free states in $\mathcal{C}_{\text{free}}$ and connecting nearby samples into a multi-query graph.
- **Algorithmic Pipeline:**
  1. *Offline Construction:* Draw $n$ i.i.d. uniform samples in $\mathcal{C}_{\text{free}}$. For each sample $x$, query all neighbors within a shrinking ball of radius:
     $$r_n = \gamma_{\text{PRM}} \left(\frac{\log n}{n}\right)^{1/d} \quad (d = 2)$$
     accelerated by a $k$-d tree. Add edge $(x, x')$ with weight $\|x - x'\|_2$ if the straight-line segment $\overline{xx'}$ passes the collision checker.
  2. *Online Query:* Connect $p^{\text{init}}$ and $p^{\text{term}}$ to their visible neighbors within $r_n$ and run Dijkstra / A\* on the roadmap.
- **Role in Evaluation:** Canonical sampling-based baseline demonstrating the trade-off between implementation simplicity and stochastic variance and jagged paths at low $n$. Narrow passages are a known difficulty of sampling-based planners in general, although our narrow benchmark maps do not show it (Section 9).

### 2.4. Second Convex-Decomposition Method: Graphs of Convex Sets (GCS) [4], [5]
- **Formulation:** Shortest Paths in Graphs of Convex Sets (GCS) [4] formulates convex-region planning as a **Mixed-Integer Convex Program (MICP)** whose perspective convex relaxation yields a provable **global lower-bound certificate**.
- **Our Implementation:** GCS is one of the four benchmarked algorithms. We implement it independently on a triangulation of $\mathcal{C}_{\text{free}}$: the convex relaxation gives a lower bound, and rounding in the style of [5] gives a collision-free path (`06_gcs.md`).
- **Scope Boundary:** We do **not** reproduce the experiments of the GCS papers [4], [5]; the only paper reproduced in this project is FPP [2].
- **Role in Evaluation:** Contrast to FPP, which trades away global lower-bound certificates for millisecond online speed.

---

## 3. Comprehensive Comparison of the Four Algorithms

| Evaluation Criterion | Visibility Graph + A\* [1] | FPP (Box Graph + Polygonal Phase) [2] | GCS (Relaxation + Rounding) [4], [5] | PRM\* [3] |
| :--- | :--- | :--- | :--- | :--- |
| **Algorithm Family** | Exact Geometry-Guided Roadmap | Convex Decomposition + Convex Optimization (SOCP) | Convex Decomposition + Convex Optimization (SOCP) | Randomized Sampling-Based Roadmap |
| **Space Representation** | Exact obstacle vertices & visibility edges | Axis-aligned safe boxes $\mathcal{S} = \bigcup_{k=1}^K \mathcal{B}_k$ & intersection line graph | Exact triangulation of $\mathcal{C}_{\text{free}}$ (CDT) & region adjacency graph | Uniform random samples in $\mathcal{C}_{\text{free}}$ & local straight-line edges |
| **Completeness** | **Complete** (exact for 2D polygons) | **Complete** with respect to $\mathcal{S}$ *(up to conservatism of box decomposition)* | **Complete** when obstacles are separated from each other and from the workspace boundary (exact cover) | **Probabilistically complete** ($\mathbb{P}(\text{fail}) \to 0$ as $n \to \infty$) |
| **Optimality Guarantee** | **Globally optimal** (exact 2D Euclidean shortest path $L^*$) | **Heuristic** (no global optimality or bounded-suboptimality guarantee) | **No a-priori guarantee** (rounding is heuristic); each run reports a certified gap | **Asymptotically optimal** (converges to $L^*$ a.s. as $n \to \infty$) |
| **Infeasibility Certificate** | **Yes** — disconnected $G_{\text{vis}} \implies$ provably infeasible | **Yes** — disconnected augmented line graph $\implies$ provably infeasible in $\mathcal{S}$ | **Yes** — goal unreachable in the region graph $\implies$ provably infeasible, under the same separation condition | **No** — cannot distinguish infeasibility from insufficient sampling |
| **Lower-Bound Certificate** | N/A (directly computes exact global optimum $L^*$) | **None** *(FPP is heuristic; lower-bound certificates belong to GCS [4], not FPP)* | **Yes** — optimal value of the convex relaxation (can be weak; see Section 9.4) | **None** |
| **Offline Complexity** | $O(n^2 \log n)$ rotational sweep; $O(n^3)$ naive ($n = \|\text{vertices}\|$) | Pairwise box intersections + SOCP (6) over $G = (\mathcal{V}, \mathcal{E})$ | Triangulation $O(n \log n)$ with standard algorithms; region graph with $O(n)$ edges | $O(n \log n)$ $k$-d tree queries + collision checks on $O(n \log n)$ edges |
| **Online Complexity** | A\* search: $O(\|E_{\text{vis}}\| \log \|V_{\text{vis}}\|)$ | Stabbing query + Dijkstra + banded SOCP (7), linear in path boxes $N$ (typically $1$–$5$ iters) | One SOCP of size $O(n)$ + at most 21 small restriction SOCPs | Connect $p^{\text{init}}, p^{\text{term}}$ + Dijkstra / A\* on roadmap |
| **Collision Safety** | Continuous (exact segment-polygon intersection) | **Continuous** (convexity of $\mathcal{B}_k$ guarantees entire segments stay in $\mathcal{S}$) | **Continuous** (each segment lies in one convex triangle) | Relies on line-segment collision checker along discrete roadmap edges |
| **Determinism** | Deterministic | Deterministic (given fixed box decomposition) | Randomized rounding (30 seeds per map); deterministic for a fixed seed | Stochastic (requires $\ge 50$ runs per instance; report median + IQR) |
| **Primary Strengths** | Exact shortest path; zero optimality gap; ideal 2D ground truth | Ultra-fast online queries; continuous safety; scales well with $K$; certifies infeasibility | Provides a lower bound; exact cover for general polygons, not only axis-aligned ones | Simple to implement; dimension-agnostic; handles arbitrary obstacle shapes |
| **Primary Limitations** | Does not scale to 3D (3D Euclidean SPP is NP-hard); sensitive to high vertex counts | Path quality depends on box-cover conservatism; freezing box sequence can be suboptimal | Solves an optimization problem per query; rounding can miss the best region sequence; relaxation can be loose | High variance at small $n$; can struggle in very narrow passages; jagged paths without smoothing |

---

## 4. Scope of Reproduction — FPP Paper [2]

Our primary reproduction target is **T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, *"Fast Path Planning Through Large Collections of Safe Boxes"*, arXiv:2305.01072v2 (Jan. 2024) [2]**.

In strict compliance with the course implementation policy, **all core algorithmic components are implemented from scratch** in Python. The authors' companion library (`fastpathplanning`) is **never** used as the core solver and is referenced only for conceptual verification.

### 4.1. Components Reproduced from FPP [2]

1. **Offline Preprocessing — Box Graph & Representative Points (§III of [2]):**
   - **Line Graph Construction (§III-A):** Given $K$ axis-aligned safe boxes $\mathcal{B}_1, \dots, \mathcal{B}_K$, compute all nonempty pairwise intersections to form the undirected line graph $G = (\mathcal{V}, \mathcal{E})$:
     $$\mathcal{V} = \bigl\{\{k, l\} \subseteq \{1, \dots, K\} \mid \mathcal{B}_k \cap \mathcal{B}_l \neq \emptyset,\; k \neq l\bigr\}, \quad \mathcal{E} = \bigl\{\{v, w\} \subseteq \mathcal{V} \mid v \cap w \neq \emptyset,\; v \neq w\bigr\}$$
   - **Representative Point Optimization (§III-B, Eq. (6)):** Position one representative point $x_v \in \mathcal{B}_k \cap \mathcal{B}_l$ per vertex $v = \{k, l\} \in \mathcal{V}$ by solving the convex optimization problem:
     $$\min_{\{x_v\}} \sum_{\{v, w\} \in \mathcal{E}} \|x_v - x_w\|_2 \quad \text{subject to} \quad x_v \in \mathcal{B}_k \cap \mathcal{B}_l, \;\; \forall v = \{k, l\} \in \mathcal{V}$$
     and assign each edge $\{v, w\} \in \mathcal{E}$ the Euclidean weight $\|x_v - x_w\|_2$. *(We also support an ablation toggle disabling this step—using intersection centers instead—to quantify its impact on path length and offline runtime.)*

2. **Online Polygonal Phase — Shortest Path & Iterative Shortening (§IV of [2]):**
   - **Augmented Line Graph & Dijkstra (§IV-A):** Perform stabbing queries to find all boxes containing $p^{\text{init}}$ and $p^{\text{term}}$, connect them to incident vertices in $G$ with Euclidean edge weights, and run Dijkstra's algorithm. If no path exists, immediately return an **infeasibility certificate**; otherwise extract the initial safe box sequence $s_1, \dots, s_N$.
   - **Polygonal Curve Optimization (§IV-B, Eq. (7)):** For a fixed box sequence $s_1, \dots, s_N$, minimize the Euclidean length of the polygonal curve with nodes $y_0 = p^{\text{init}}, y_1, \dots, y_{N-1}, y_N = p^{\text{term}}$:
     $$\min_{y_1, \dots, y_{N-1}} \sum_{j=1}^{N} \|y_j - y_{j-1}\|_2 \quad \text{subject to} \quad y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}, \;\; j = 1, \dots, N-1$$
   - **Dual-Based Box Sequence Improvement (§IV-B, Eqs. (8)–(9) & Appendix A):** At each interior node $y_j$, query all boxes $\mathcal{B}_k$ containing $y_j$ and evaluate the closed-form minimum-norm dual multiplier $\lambda^* = \min\{c_2, \max\{c_1, 0\}\}$ derived from KKT complementary slackness. If $\|\lambda^*\|_2 > 1$, inserting $\mathcal{B}_k$ between $s_j$ and $s_{j+1}$ is guaranteed to strictly shorten the curve. The box with largest $\|\lambda^*\|_2$ is inserted, and Eq. (7) is re-solved until no further insertion improves the curve.

3. **Small-Scale Scaling Study (§VII-B of [2]):**
   - Reproduce the 2D randomized box-grid generator from §VII-B (boxes centered on integer grid $\{1, \dots, P\}^2$ with random horizontal/vertical elongation) at a reduced scale—$P \in \{5, 10, 20\}$ corresponding to $K \in \{25, 100, 400\}$ boxes—to measure offline preprocessing time, online polygonal time, and graph size ($|\mathcal{V}|, |\mathcal{E}|$) on log–log plots, comparing empirical growth rates against Table I and Fig. 8 of [2].

### 4.2. Components Explicitly NOT Reproduced from FPP [2]

1. **Smooth Phase (§V of [2]):**
   - We **do not** reproduce piecewise Bézier curve parameterization, the nonconvex optimal-control problem (23) minimizing squared $L_2$ norms of higher-order derivatives (velocity/acceleration/jerk/snap), the alternating *Projection QP / Tangent SOCP* solver (§V-C), the geometric trust-region update ($\kappa$), or traversal-time ($T_j$) optimization.
   - *Rationale:* Our benchmark evaluates 2D geometric shortest-path planning (Euclidean length) across Visibility Graph + A\*, FPP, GCS, and PRM\*. Excluding the Smooth Phase ensures a fair, apples-to-apples comparison on identical geometric objectives.
2. **Large-Scale 3D Quadrotor Experiment (§VII-C of [2]):**
   - We do not reproduce the 3D village environment ($K = 10{,}150$ boxes, differential flatness, minimum-snap $D = 4, M = 9$).
3. **Commercial MIQP Comparison (§VII-D) & Extensions (§VIII of [2]):**
   - We do not reproduce the MIQP benchmark against CPLEX/Gurobi/MOSEK, nor the extensions in §VIII (boundary derivative constraints, unspecified final time $T$, derivative bounds, multiple waypoints, and general non-box convex sets).

> [!IMPORTANT]
> **Methodological Note on Lower-Bound Certificates:**
> As explicitly stated in Marcucci et al. [2] (§I-A and §VI), **FPP is a heuristic algorithm**: it guarantees *completeness* (and certifies *infeasibility* within $\mathcal{S}$), but it **does not provide a lower-bound certificate** on path optimality. Lower-bound certificates via tight convex relaxation belong to the **Graphs of Convex Sets (GCS)** Mixed-Integer Convex Programming (MICP) formulation in Marcucci et al. [4].
>
> This project implements both FPP (Offline + Polygonal Phase) and, separately, the GCS relaxation. The lower bound belongs only to GCS, and **we do not attribute any lower-bound certificate to FPP**. The optimality gap for FPP, GCS and PRM\* is computed directly against the exact global optimum $L^*_{\text{VisGraph}}$ from **Visibility Graph + A\*** on the shared 2D polygonal benchmark maps (`M01`–`M04` and the 30-map suite `instances/benchmark30`):
> $$\text{Optimality Gap (\%)} = \frac{L_{\text{algo}} - L^*_{\text{VisGraph}}}{L^*_{\text{VisGraph}}} \times 100\%$$

---

## 5. References

1. **Visibility Graph:** T. Lozano-Pérez and M. A. Wesley, "An algorithm for planning collision-free paths among polyhedral obstacles," *Communications of the ACM*, vol. 22, no. 10, pp. 560–570, 1979.
2. **Fast Path Planning (FPP):** T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, "Fast Path Planning Through Large Collections of Safe Boxes," *arXiv preprint arXiv:2305.01072v2*, Jan. 2024.
3. **PRM\*:** S. Karaman and E. Frazzoli, "Sampling-based algorithms for optimal motion planning," *The International Journal of Robotics Research*, vol. 30, no. 7, pp. 846–894, 2011.
4. **Graphs of Convex Sets (GCS — basis of our independent GCS implementation; paper experiments not reproduced):** T. Marcucci, J. Umenberger, P. A. Parrilo, and R. Tedrake, "Shortest Paths in Graphs of Convex Sets," *SIAM Journal on Optimization*, vol. 34, no. 1, pp. 507–532, 2024 (preprint *arXiv:2101.11565v5*, Jul. 2023).
5. **GCS rounding:** T. Marcucci, M. Petersen, D. von Wrangel, and R. Tedrake, "Motion planning around obstacles with convex optimization," *Science Robotics*, vol. 8, no. 84, art. eadf7843, 2023.
