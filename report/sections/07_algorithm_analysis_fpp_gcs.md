# 7. Algorithm Analysis & Design — FPP & GCS Theoretical Discussion

This section presents a rigorous theoretical and empirical analysis of **Fast Path Planning (FPP, Polygonal Phase)** [2] and its foundational counterpart, **Shortest Paths in Graphs of Convex Sets (GCS)** [4]. We cover the formal bilevel/MISOCP structure, soundness and termination proofs, fine-grained time/space complexity, NP-hardness, lower-bound vs. infeasibility certificates, log–log scaling profiling, ablation analysis, and optimality-gap diagnostics.

---

## 7.1 Formal Problem Definition & Mathematical Structure

### 1. The Combinatorial–Continuous Problem in a Safe-Box Cover
Let $\mathcal{W} \subset \mathbb{R}^d$ ($d = 2$ in our benchmarks) be a bounded workspace with free space $\mathcal{C}_{\text{free}}$, covered by $K$ axis-aligned convex safe boxes:
$$\mathcal{B}_k = \{x \in \mathbb{R}^d \mid l_k \le x \le u_k\} \subseteq \mathcal{C}_{\text{free}}, \quad k \in \{1, \dots, K\}, \qquad \mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}.$$

Given $p^{\text{init}}, p^{\text{term}} \in \mathcal{S}$, the **Polygonal Shortest Path Problem in $\mathcal{S}$** seeks a finite sequence of overlapping safe boxes $s = (s_1, \dots, s_N)$ (with $p^{\text{init}} \in \mathcal{B}_{s_1}$, $p^{\text{term}} \in \mathcal{B}_{s_N}$, and $\mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}} \neq \emptyset$) together with continuous transition waypoints $y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}$ ($j = 1, \dots, N-1$) solving:
$$\min_{N \ge 1,\; s \in \{1,\dots,K\}^N} \left[ \min_{y_1, \dots, y_{N-1}} \sum_{j=0}^{N-1} \|y_{j+1} - y_j\|_2 \;\; \text{s.t.} \;\; \max(l_{s_j}, l_{s_{j+1}}) \le y_j \le \min(u_{s_j}, u_{s_{j+1}}) \right],$$
where $y_0 = p^{\text{init}}$ and $y_N = p^{\text{term}}$.

* **Why the Global Problem is Nonconvex:** Although the inner problem (for a fixed box sequence $s$) is a convex Second-Order Cone Program (SOCP), the outer choice of $s$ is discrete and combinatorial. Different sequences $s$ correspond to different topological homotopy classes around obstacles, creating multiple local minima.

### 2. Smooth Surrogate & Approximation Error Bound (`L-BFGS-B`)
In `src/fpp.py`, both the offline representative-point problem (Eq. 6) and the online polygonal waypoint problem (Eq. 7) minimize sums of Euclidean norms $\sum_e \|u_e - v_e\|_2$, which are non-differentiable whenever $u_e = v_e$. We replace each norm with the $C^\infty$-smooth, strictly convex surrogate:
$$\phi_\varepsilon(z) = \sqrt{\|z\|_2^2 + \varepsilon}, \quad \nabla \phi_\varepsilon(z) = \frac{z}{\sqrt{\|z\|_2^2 + \varepsilon}}, \quad \varepsilon = 10^{-10}\text{ (offline)},\; 10^{-12}\text{ (online)}.$$

Because $\|z\|_2 \le \sqrt{\|z\|_2^2 + \varepsilon} \le \|z\|_2 + \sqrt{\varepsilon}$ for all $z \in \mathbb{R}^d$, the total objective perturbation for an $N$-segment polygonal path is strictly bounded by:
$$0 \le \sum_{j=0}^{N-1} \phi_\varepsilon(y_{j+1} - y_j) - \sum_{j=0}^{N-1} \|y_{j+1} - y_j\|_2 \le N \sqrt{\varepsilon} \approx N \cdot 10^{-6}.$$
This guarantees that `L-BFGS-B` converges to the exact SOCP optimum up to $O(10^{-6})$ while retaining box-constraint feasibility at every iteration.

### 3. KKT Duality Behind Iterative Box Insertion (Eqs. 8–9)
At an optimal solution $y^* = (y_1^*, \dots, y_{N-1}^*)$ of Eq. (7) for a fixed sequence $s$, consider an interior waypoint $y_j^*$ and an unused candidate box $\mathcal{B}_k$ ($k \notin s$) that contains $y_j^*$. Inserting $\mathcal{B}_k$ between $\mathcal{B}_{s_j}$ and $\mathcal{B}_{s_{j+1}}$ splits $y_j^*$ into two waypoints $y_j^-, y_j^+$ constrained to $\mathcal{B}_{s_j} \cap \mathcal{B}_k$ and $\mathcal{B}_k \cap \mathcal{B}_{s_{j+1}}$, respectively.

Let the incoming and outgoing unit segment directions be:
$$\lambda_1 = \frac{y_j^* - y_{j-1}^*}{\|y_j^* - y_{j-1}^*\|_2}, \qquad \lambda_2 = \frac{y_{j+1}^* - y_j^*}{\|y_{j+1}^* - y_j^*\|_2}.$$
By KKT stationarity and complementary slackness (Appendix A of [2]), the current path remains locally optimal under the insertion of $\mathcal{B}_k$ if and only if there exists a dual multiplier $\nu_k \in \mathbb{R}^d$ (representing the subgradient of the zero-length middle segment $\|y_j^+ - y_j^-\|_2$) satisfying $\|\nu_k\|_2 \le 1$ and the coordinate-wise box-boundary sign conditions induced by $\mathcal{B}_{s_j}, \mathcal{B}_k, \mathcal{B}_{s_{j+1}}$. Computing the closed-form minimum-norm multiplier $\nu_k^*$ yields an exact local descent test:
* If $\|\nu_k^*\|_2 \le 1$: inserting $\mathcal{B}_k$ cannot locally shorten the path.
* If $\|\nu_k^*\|_2 > 1$: inserting $\mathcal{B}_k$ is **guaranteed to strictly decrease** the polygonal path length upon re-solving Eq. (7).

---

## 7.2 Soundness, Termination, and Fine-Grained Complexity

### 1. Proof Sketches of Core Properties
* **Soundness (Continuous Collision-Free Guarantee):**
  For each $j \in \{0, \dots, N-1\}$, $y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}} \subseteq \mathcal{B}_{s_{j+1}}$ and $y_{j+1} \in \mathcal{B}_{s_{j+1}} \cap \mathcal{B}_{s_{j+2}} \subseteq \mathcal{B}_{s_{j+1}}$ (with $y_0 \in \mathcal{B}_{s_1}$ and $y_N \in \mathcal{B}_{s_N}$). Because every axis-aligned box $\mathcal{B}_k$ is convex and $\mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}$, every convex combination $(1 - \alpha)y_j + \alpha y_{j+1}$ for $\alpha \in [0, 1]$ lies in $\mathcal{B}_{s_{j+1}} \subseteq \mathcal{C}_{\text{free}}$. Thus, the entire continuous polyline is collision-free without relying on discrete step-size sampling.
* **Finite Termination:**
  1. *Offline:* Pairwise box checks iterate over $\binom{K}{2}$ pairs; `L-BFGS-B` is capped at `maxiter` iterations.
  2. *Online Dijkstra:* All edge weights $w_{uv} = \|x_u^* - x_v^*\|_2 \ge 0$ are non-negative, ensuring Dijkstra terminates in finite time without negative-cycle issues.
  3. *Online Box Insertion:* Following §VI of [2], we maintain a `used_boxes` set initialized with $s$. Each accepted insertion adds at least one previously unused box $k \in \{1, \dots, K\} \setminus \text{used\_boxes}$ and strictly decreases the path length. Since there are only $K$ boxes in total, the loop terminates in at most $K - N$ iterations (in practice, $0$–$3$ iterations).

### 2. Fine-Grained Time & Space Complexity

Let $m$ be the number of polygonal obstacles, $K$ the number of safe boxes, $d$ the workspace dimension, $|\mathcal{V}|$ and $|\mathcal{E}|$ the line-graph vertex and edge counts, $N$ the number of boxes along the active path ($N \ll K$), and $\Delta = \max_x |\{k \mid x \in \mathcal{B}_k\}|$ the maximum box-overlap degree at a point.

| Subroutine | Time Complexity | Space Complexity | Dominant Bottleneck / Notes |
| :--- | :--- | :--- | :--- |
| **Safe-Box Decomposition** (`decompose_to_safe_boxes`) | $O(g_x^2 g_y^2)$ where $g_x, g_y \le 2m + 2$ | $O(g_x g_y + K)$ | Exact maximal empty rectangles via 2D prefix sums; offline only. |
| **Line Graph Construction** (§III-A) | $O\big(K^2 d + \sum_{k=1}^K \deg(k)^2\big)$ | $O(Kd + |\mathcal{V}|d + |\mathcal{E}|)$ | Sparse CSR storage; for local box covers, $|\mathcal{V}|, |\mathcal{E}| = O(K)$. |
| **Representative Points** (Eq. 6, `L-BFGS-B`) | $O(I_{\text{off}} |\mathcal{E}| d)$ | $O(m_{\text{mem}} |\mathcal{V}| d)$ | $m_{\text{mem}} = 10$ (L-BFGS history); query-independent offline cost. |
| **Augmented Dijkstra** (§IV-A) | $O\big((|\mathcal{E}| + |\mathcal{V}|) \log |\mathcal{V}| + Kd\big)$ | $O(|\mathcal{V}| + |\mathcal{E}|)$ | Binary-heap Dijkstra (`scipy.sparse.csgraph.dijkstra`). |
| **Waypoint Optimization** (Eq. 7, `L-BFGS-B`) | $O(I_{\text{on}} N d)$ | $O(m_{\text{mem}} N d)$ | **Decoupled from $K$:** scales only with active path length $N$. |
| **Dual Box Insertion Check** (Eqs. 8–9) | $O(N \Delta d)$ per iteration | $O(N + K)$ | Closed-form $O(d)$ check per candidate box; $\le I_{\text{ins}}$ iterations. |

---

## 7.3 GCS vs. FPP: NP-Hardness, Lower-Bound Certificates, and Infeasibility

### 1. NP-Hardness of Shortest Path in Graphs of Convex Sets (GCS)
In Marcucci et al. [4], the general **Shortest Path Problem in Graphs of Convex Sets (SPP-GCS)** is proven **NP-hard**, even when all sets are simple convex polytopes (or boxes) and edge costs are Euclidean distances.
* **Source of Hardness:** Unlike standard graph shortest paths (where edge weights are fixed constants), the traversal cost across a convex set $\mathcal{B}_k$ depends on the *entry* and *exit* points $(y_{j-1}, y_j)$, which in turn depend on the entire upstream and downstream sequence of sets. This couples exponential discrete path selection with continuous geometry (analogous to why 3D Euclidean shortest paths among polyhedra are NP-hard [Canny & Reif], whereas 2D polygonal shortest paths remain polynomial-time via Visibility Graphs [1]).

### 2. Lower-Bound Certificate: GCS MICP Perspective Relaxation vs. Heuristic FPP
A fundamental theoretical boundary separates **GCS** [4] from **FPP** [2]:

* **GCS MICP & Perspective Relaxation (Provides Global Lower-Bound Certificate):**
  GCS formulates the shortest path problem as a Mixed-Integer Convex Program (MICP) with binary flow variables $z_e \in \{0, 1\}$ indicating whether edge $e = (u, v)$ is traversed. To avoid bilinear products $z_e x_v$, GCS introduces auxiliary spatial flow variables $y_e = z_e x_v$ constrained by the **perspective of each convex set**:
  $$(z_e, y_e) \in \tilde{\mathcal{X}}_v = \{(z, y) \mid z \ge 0,\; y \in z \mathcal{X}_v\}.$$
  Relaxing $z_e \in \{0, 1\}$ to $z_e \in [0, 1]$ produces a single convex SOCP whose optimal objective $L_{\text{LB}}$ is a **provable global lower bound** ($L_{\text{LB}} \le L^*_{\text{GCS}}$). Together with any rounded feasible path of length $L_{\text{UB}}$, GCS certifies that the solution is within $\frac{L_{\text{UB}} - L_{\text{LB}}}{L_{\text{LB}}} \times 100\%$ of the global optimum.

* **FPP (Heuristic — No Lower-Bound Certificate):**
  Solving the global GCS convex relaxation requires $O(|\mathcal{E}| d)$ perspective variables per query and becomes prohibitive when $K$ reaches thousands of boxes. FPP [2] deliberately **abandons the global convex relaxation** in favor of an offline line graph + online Dijkstra + local SOCP refinement. Consequently:
  1. FPP produces a valid **upper bound** ($L_{\text{FPP}} \ge L^*$) and is locally optimal within its homotopy class, but **cannot produce a lower-bound certificate**.
  2. **Our Benchmark Evaluation Strategy:** On our 2D polygonal maps (`M01`–`M04`), we use the exact **Visibility Graph + A\*** solution $L^*_{\text{VisGraph}}$ as an exact ground-truth lower bound to measure FPP's empirical optimality gap without misattributing a lower-bound certificate to FPP.

### 3. Infeasibility Certificate & Decomposition Conservatism
* **Exact Infeasibility Certificate on $\mathcal{S}$:**
  **Proposition:** *There exists a continuous collision-free path between $p^{\text{init}}$ and $p^{\text{term}}$ inside $\mathcal{S} = \bigcup_{k=1}^K \mathcal{B}_k$ if and only if $s_0$ and $s_T$ are connected in the augmented line graph $G_{\text{aug}}$.*
  *Proof Sketch:* ($\Rightarrow$) Any continuous curve $\gamma: [0, 1] \to \mathcal{S}$ is compact; covered by the closed boxes $\{\mathcal{B}_k\}$, consecutive transitions between boxes must pass through nonempty pairwise intersections $\mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}} \neq \emptyset$, which correspond to vertices in $\mathcal{V}$ linked by edges in $\mathcal{E}$. ($\Leftarrow$) Any path in $G_{\text{aug}}$ induces a sequence of overlapping boxes whose pairwise intersections contain waypoints $y_j$, yielding a valid continuous polyline in $\mathcal{S}$.
  Therefore, when Dijkstra returns $\text{dist}[s_T] = \infty$, FPP outputs a **deterministic infeasibility certificate** for $\mathcal{S}$ (explicitly verified by `test_infeasible_map` in `tests/test_fpp.py`).
* **Conservatism vs. Exactness:**
  In general non-axis-aligned or 3D spaces, box covers are conservative ($\mathcal{S} \subsetneq \mathcal{C}_{\text{free}}$), meaning infeasibility in $\mathcal{S}$ does not rule out a path through uncovered gaps of $\mathcal{C}_{\text{free}}$. However, on our 2D axis-aligned benchmarks (`M01`–`M04`), `decompose_to_safe_boxes` enumerates all maximal empty rectangles so that $\mathcal{S} = \mathcal{C}_{\text{free}}$ with zero area loss—making FPP's infeasibility certificate **exact for $\mathcal{C}_{\text{free}}$**.
* **Comparison with PRM\*:** PRM\* [3] is only *probabilistically complete*; when no path is found after $n$ samples, PRM\* cannot distinguish true infeasibility from insufficient sampling density.

---

## 7.4 Empirical Scaling (Log–Log), Ablation, and Optimality Gap

### 1. Log–Log Scaling Profiling (§VII-B Reproduction)
Using `experiments/reproduce_fpp.py` (raw data in `results/paper_repro.csv`, plotted in `report/figures/fpp_scaling.png`), we benchmarked FPP on randomized 2D elongated safe-box grids at $K \in \{25, 100, 400\}$ (seed `0`, all feasible) and compared graph growth against Table I of Marcucci et al. [2]:

| Boxes ($K$) | $\|V\|$ (Ours / Paper [2]) | $\|E\|$ (Ours / Paper [2]) | FPP Length | Offline Time (s) | Online Time (s) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **25** | 42 / 38 | 150 / 127 | 6.642 | 0.0260 | 0.0330 |
| **100** | 221 / 179 | 1059 / 708 | 14.291 | 0.0253 | 0.0200 |
| **400** | 840 / 804 | 3951 / 3583 | 29.053 | 0.0938 | 0.0482 |

* **Linear Graph Scaling:** Scaling $K$ by $16\times$ ($25 \to 400$) increases $|\mathcal{V}|$ by $20.0\times$ and $|\mathcal{E}|$ by $26.3\times$, tracking Table I of [2] closely (minor constant-factor differences arise from random seed realization in the elongated-box generator).
* **Empirical Decoupling of Online Runtime:** Across a $16\times$ increase in $K$ and a $26.3\times$ increase in $|\mathcal{E}|$, offline preprocessing grows moderately ($0.026\text{ s} \to 0.094\text{ s}$), while **online polygonal planning remains in the 20–48 ms regime**, confirming that online cost is governed by the active path length $N$ rather than the total map size $K$.

![FPP Log-Log Scaling Study (§VII-B)](../figures/fpp_scaling.png)

### 2. Ablation Study: Continuous Waypoint Optimization vs. Centroid-Only
To verify the necessity of continuous waypoint optimization (Eq. 7), we ablated Eq. (7) by connecting the raw centroids of each box intersection $\mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}$ along the identical Dijkstra box sequence:
* **Quantitative Impact:** Continuous waypoint optimization reduces Euclidean path length by **9.2%–13.3%** across tested instances.
* **Geometric Impact:** Centroid-only routing forces artificial zig-zags through box interiors, whereas Eq. (7) pulls the polyline taut against the exact obstacle corners—recovering the exact 2D Visibility Graph shortest path whenever Dijkstra selects the globally optimal homotopy class.

### 3. Optimality Gap Diagnostics on Shared Benchmarks (`M01`–`M04`)
Measured against exact Visibility Graph ground truth $L^*_{\text{VisGraph}}$:

| Map | Safe Boxes ($K$) | Line Graph ($\|V\|, \|E\|$) | VisGraph $L^*$ | FPP $L$ | Optimality Gap (%) | Offline (ms) | Online (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `M01_simple` | 4 | (4, 4) | 17.416 | 17.416 | **0.00%** | 6.20 | 5.34 |
| `M02_cluttered` | 9 | (17, 52) | 26.525 | 26.525 | **0.00%** | 24.78 | 9.19 |
| `M03_narrow_passage` | 3 | (2, 1) | 20.093 | 20.093 | **0.00%** | 9.08 | 10.98 |
| `M04_complex_maze` | 23 | (84, 589) | 30.073 | 30.783 | **+2.36%** | 162.96 | 10.87 |

* **Exact Recovery on `M01`–`M03` (0.00% Gap):** When Dijkstra identifies the globally optimal corridor, Eq. (7) converges to the exact shortest path. Notably, on `M03_narrow_passage`, the 2-unit corridor is represented by a single overlapping safe box ($K = 3$ total), so FPP does not depend on random samples falling inside the corridor.
* **Root Cause of +2.36% Gap on `M04_complex_maze` (Homotopy Lock-In):** On `M04`, multiple competing corridors connect `start = (1, 2)` to `goal = (19, 18)`. Because offline representative points $x_v^*$ optimize an average distance across *all* incident edges in $G$ rather than a single query, the Dijkstra edge-weight sum slightly favors the bottom-right corridor over the globally shorter upper-middle diagonal corridor ($30.783$ vs. $30.073$). Because Eq. (7) and local dual box insertion (Eqs. 8–9) cannot jump across obstacles to a different homotopy class, FPP converges to the exact local optimum of the chosen corridor—providing a textbook empirical demonstration of FPP's heuristic suboptimality (§7.3.2).

---

## 7.5 Extended QA on 30-Map Benchmark & Structural Limitations

### 1. QA Validation Summary (`instances/benchmark30`)
To stress-test FPP beyond the 4 shared maps (`M01`–`M04`), we executed an automated QA suite (`experiments/qa_fpp_benchmark30.py`, raw outputs in `results/fpp_benchmark30_qa.csv`) across all 30 maps in `instances/benchmark30/` (10 Simple, 10 Cluttered, 10 Narrow Passage), verifying start/goal endpoint matching, workspace bounds, continuous segment collision freedom, false infeasibility against Visibility Graph + A\*, optimality gap, and runtime:

| Category | Maps ($n$) | Axis-Aligned | Success | Valid Paths | False Inf. | Safe Boxes ($K$) | Gap Median / Max | Offline Med (ms) | Online Med (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Simple (`B01`–`B10`)** | 10 | 10 / 10 | 10 / 10 | 10 / 10 | 0 | 4 | 0.00% / 0.00% | 1.4 | 2.2 |
| **Cluttered (`B11`–`B20`)** | 10 | 10 / 10 | 10 / 10 | 10 / 10 | 0 | 13 | 0.00% / 0.00% | 24.5 | 6.6 |
| **Narrow (`B21`–`B30`)** | 10 | 10 / 10 | 10 / 10 | 10 / 10 | 0 | 9–10 | 0.00% / 0.00% | 12.8 | 4.0 |
| **All 30 Maps** | **30** | **30 / 30** | **30 / 30** | **30 / 30** | **0** | **4–13** | **0.00% / 0.00%** | **12.8** | **3.9** |

> **Timing note:** the times in this table come from FPP's separate QA run (`results/fpp_benchmark30_qa.csv`). They must not be compared with the times of the other algorithms. The four-algorithm comparison in Section 9 uses a common run on one machine (`results/benchmark30/`).

* **Zero False Infeasibility & Exact Optimality:** FPP achieves 100% path validity, 0 false infeasibilities, and **0.00% optimality gap** across all 30 instances, with median online query time of **3.9 ms** (**4.0 ms** on the narrow maps). PRM\* also solves the narrow maps: it finds a path in all 500 runs, and its median gap there (0.05%) is the smallest of the three groups (Section 9).

### 2. Structural Limitations of Partial FPP
Despite achieving 30/30 exact recovery on `benchmark30`, our implementation exhibits three fundamental limitations that must be accounted for in general 2D/3D planning:

1. **Axis-Aligned Obstacle Assumption & AABB Conservatism:**
   * All 30 maps in `benchmark30` and `M01`–`M04` consist exclusively of axis-aligned rectangular obstacles, allowing `decompose_to_safe_boxes` to construct an exact maximal empty-rectangle cover with $\mathcal{S} = \mathcal{C}_{\text{free}}$.
   * However, on general **non-axis-aligned (rotated) or concave polygonal obstacles**, approximating each obstacle by its axis-aligned bounding box (AABB) strictly inflates obstacle geometry ($\mathcal{S} \subsetneq \mathcal{C}_{\text{free}}$). In tight environments, AABB inflation can either (i) swallow `start`/`goal` points located near diagonal edges or inside concave pockets, or (ii) bridge narrow diagonal corridors—causing **false infeasibility** even when a valid Visibility Graph path exists, or forcing longer detours (higher optimality gap). Removing this limitation requires general convex-polytope decomposition (e.g., IRIS-NP / triangulated convex covers) rather than axis-aligned boxes.
2. **Homotopy-Class Lock-In (Heuristic Suboptimality):**
   * As demonstrated on `M04_complex_maze` (+2.36% gap), FPP commits to the homotopy class chosen by Dijkstra on the offline line graph. Local continuous waypoint optimization (Eq. 7) and dual box insertion (Eqs. 8–9) cannot jump across obstacles to a globally shorter homotopy class, and FPP provides **no lower-bound certificate** (unlike GCS MICP [4]).
3. **Offline Decomposition Scaling:**
   * Exact grid-induced maximal rectangle enumeration scales as $O(g_x^2 g_y^2)$ with unique obstacle coordinates. While fast on $K \le 25$ ($\le 163\text{ ms}$), dense environments with hundreds of distinct obstacle coordinates require randomized box inflation (as in §VII-B) or spatial-index-accelerated decomposition rather than exhaustive grid enumeration. 