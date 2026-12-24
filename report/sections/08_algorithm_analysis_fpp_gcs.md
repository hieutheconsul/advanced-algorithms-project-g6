# 8. Algorithm Analysis

This section relates the four active implementations to their theoretical bounds and to separate current-code scaling, profiling, and PRM* radius-sensitivity experiments. The original 2,700-run comparison remains in Section 9; the FPP paper reproduction remains in Section 10.

---

## 8.1 Formal Problem Definition & Mathematical Structure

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
This bounds the **difference between objective functions at a fixed feasible waypoint sequence**. It does not bound optimization error or guarantee that the finite-iteration `L-BFGS-B` call reaches the exact nonsmooth SOCP optimum. The implementation uses feasible box bounds and checks the returned path under the shared collision policy.

### 3. KKT Duality Behind Iterative Box Insertion (Eqs. 8–9)
At an optimal solution $y^* = (y_1^*, \dots, y_{N-1}^*)$ of Eq. (7) for a fixed sequence $s$, consider an interior waypoint $y_j^*$ and an unused candidate box $\mathcal{B}_k$ ($k \notin s$) that contains $y_j^*$. Inserting $\mathcal{B}_k$ between $\mathcal{B}_{s_j}$ and $\mathcal{B}_{s_{j+1}}$ splits $y_j^*$ into two waypoints $y_j^-, y_j^+$ constrained to $\mathcal{B}_{s_j} \cap \mathcal{B}_k$ and $\mathcal{B}_k \cap \mathcal{B}_{s_{j+1}}$, respectively.

Let the incoming and outgoing unit segment directions be:
$$\lambda_1 = \frac{y_j^* - y_{j-1}^*}{\|y_j^* - y_{j-1}^*\|_2}, \qquad \lambda_2 = \frac{y_{j+1}^* - y_j^*}{\|y_{j+1}^* - y_j^*\|_2}.$$
By KKT stationarity and complementary slackness (Appendix A of [2]), the current path remains locally optimal under the insertion of $\mathcal{B}_k$ if and only if there exists a dual multiplier $\nu_k \in \mathbb{R}^d$ (representing the subgradient of the zero-length middle segment $\|y_j^+ - y_j^-\|_2$) satisfying $\|\nu_k\|_2 \le 1$ and the coordinate-wise box-boundary sign conditions induced by $\mathcal{B}_{s_j}, \mathcal{B}_k, \mathcal{B}_{s_{j+1}}$. Computing the closed-form minimum-norm multiplier $\nu_k^*$ yields an exact local descent test:
* If $\|\nu_k^*\|_2 \le 1$: inserting $\mathcal{B}_k$ cannot locally shorten the path.
* If $\|\nu_k^*\|_2 > 1$ under the exact KKT conditions of [2], insertion supplies a local descent direction for the exact fixed-sequence problem. Our finite-iteration, smoothed implementation uses this as a heuristic test; it does not certify a strict decrease in the returned numerical length.

---

## 8.2 Soundness, Termination, and Fine-Grained Complexity

### 1. Proof Sketches of Core Properties
* **Soundness (Continuous Collision-Free Guarantee):** Set $y_0=p^{\mathrm{init}}$, $y_N=p^{\mathrm{term}}$, and $y_j\in\mathcal B_{s_j}\cap\mathcal B_{s_{j+1}}$ for $1\le j<N$. For each segment index $1\le j\le N$, both endpoints $y_{j-1}$ and $y_j$ belong to $\mathcal B_{s_j}$ (using the start and goal memberships at the two boundaries). Convexity gives $[y_{j-1},y_j]\subseteq\mathcal B_{s_j}\subseteq C_{\mathrm{free}}$. This proves continuous feasibility for a valid safe-box sequence; the implementation also validates the output against the shared geometry kernel.
* **Finite Termination:**
  1. *Offline:* Pairwise box checks iterate over $\binom{K}{2}$ pairs; `L-BFGS-B` is capped at `maxiter` iterations.
  2. *Online Dijkstra:* All edge weights $w_{uv} = \|x_u^* - x_v^*\|_2 \ge 0$ are non-negative, ensuring Dijkstra terminates in finite time without negative-cycle issues.
  3. *Online Box Insertion:* `used_boxes` prevents repeating an inserted box, and `plan` has `max_iters=15`. The finite set of boxes and iteration cap ensure termination; numerical optimization does not by itself prove strict monotonic improvement.

### 2. Fine-Grained Time & Space Complexity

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

### 1. NP-Hardness of Shortest Path in Graphs of Convex Sets (GCS)
In Marcucci et al. [4], the general **Shortest Path Problem in Graphs of Convex Sets (SPP-GCS)** is proven **NP-hard**, even when all sets are simple convex polytopes (or boxes) and edge costs are Euclidean distances.
* **Source of Hardness:** Unlike standard graph shortest paths (where edge weights are fixed constants), the traversal cost across a convex set $\mathcal{B}_k$ depends on the *entry* and *exit* points $(y_{j-1}, y_j)$, which in turn depend on the entire upstream and downstream sequence of sets. This couples exponential discrete path selection with continuous geometry (analogous to why 3D Euclidean shortest paths among polyhedra are NP-hard [6], whereas 2D polygonal shortest paths remain polynomial-time via Visibility Graphs [1]).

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

## 8.4 Limitations of the Theoretical Model

FPP's axis-aligned safe-box construction can exclude valid free space around rotated or concave obstacles; it may also select a longer homotopy class, as M04 illustrates (+2.36% length gap relative to VG). GCS returns a valid relaxation lower bound, but rounding does not generally certify a globally optimal path. PRM* provides asymptotic rather than finite-budget optimality guarantees. These properties do not imply that successful planning on the 30 rectangular maps generalizes to arbitrary maps.

FPP's 25/100/400-box results are **paper reproduction evidence in Section 10**. The common 30-map experiment appears in **Section 9**. The studies below use new, separate protocols and are not pooled with either dataset.

## 8.5 Current-Code Scaling and Profiling (WP5)

The controlled generator in `analysis/configs/rubric_scaling.json` creates nested sets of 1, 2, 4, 8, and 16 separated axis-aligned rectangles (4–64 obstacle vertices) in a fixed workspace, at geometry seeds 2100–2102 with two timing repeats per method/map. All four active methods returned validated paths in the **120 geometry runs**. A further **12 PRM*** runs on one fixed four-obstacle map vary fixed sample count $N\in\{100,200,400,800\}$ at method seeds 1000–1002. These are current-code measurements, not archived E2/E3 numeric summaries or benchmark30 runs. The WP5 and WP4 records identify HEAD `d9062b48c578bd601497fef8474335787581484f` with a dirty worktree, source/config hashes and their own environment; their timings are not pooled with the frozen benchmark's different source revision and machine protocol.

![Current-code log–log runtime scaling](../../results/rubric/scaling/runtime_loglog.pdf)

*Figure 8.1. Log–log runtime versus graph vertices (VG build), safe boxes (FPP offline), CDT regions (GCS pipeline), and fixed sample count (PRM*). Source: `results/rubric/scaling/runs.jsonl.gz`, `summary.csv`, and `fits.json`; generation: `analysis/rubric_scaling.py`.*

Descriptive ordinary-least-squares slopes over size medians are **3.00** for VG build (6–66 graph vertices), **2.18** for FPP offline work (4–66 safe boxes), **0.68** for GCS total pipeline (8–98 CDT regions), and **1.17** for fixed-sample PRM* time ($N=100$–800). The VG slope is consistent with the naive pairwise graph builder plus obstacle scans ($O(n^3)$ on this constant-size-rectangle family). FPP's coordinate-grid enumeration, pairwise box intersections and repeated numerical optimization have several size variables, so the measured slope against $K$ is not a tight bound. GCS model and Clarabel costs depend on graph structure and conditioning, not only region count. For PRM*, fixed-sample collision checks have a descriptive slope **1.25** against $N$; kd-tree candidate generation and segment checking dominate the roadmap build. The fixed-300-sample obstacle sweep has nearly flat collision-check counts as free area changes; it is not evidence of constant PRM* complexity. The four or five size points, one map family and one machine cannot establish asymptotic exponents.

![Unprofiled stage times on the WP5 profile map](../../results/rubric/profiles/stage_times.pdf)

*Figure 8.2. Unprofiled stage medians on an eight-rectangle map; separate cProfile files identify expensive functions. Source: `results/rubric/profiles/{vg,fpp,gcs,prm}.json` and `.prof`; generation: `analysis/rubric_scaling.py`.*

VG spends most time building pairwise visibility edges, with Shapely geometry construction prominent in cProfile; A* is small on this case. FPP spends most time constructing its line graph and optimizing representative points, including NumPy scatter accumulation and L-BFGS-B objective evaluations. GCS spends most time in Clarabel's relaxation solve, with restriction solving also material. PRM* spends most time constructing the roadmap and testing candidate segments, rather than in the terminal A* query. Profiled function times include instrumentation overhead; Figure 8.2 uses ordinary wall timing. The full raw profiles and stage definitions are in `results/rubric/profiles/`.

## 8.6 PRM* Connection-Radius Sensitivity (WP4)

The separate exploratory sweep uses sanity/exploration maps **M01, M02, M03**, never B01–B30, with the same **50 paired seeds (1000–1049)** per map and $\gamma/\gamma^*\in\{1.0,1.1,1.5\}$. It keeps radius mode, the original one-second roadmap-growth budget, and the same source revision. All **450/450** runs returned valid paths; no error or timeout occurred. The median gaps to each map's VG length (%) were:

| Map | $\gamma/\gamma^*=1.0$ | Baseline 1.1 | 1.5 |
| --- | ---: | ---: | ---: |
| M01 | 0.437 | 0.420 | 0.433 |
| M02 | 0.263 | 0.260 | 0.277 |
| M03 | 0.205 | 0.211 | 0.186 |

*Table 8.2. Median successful-run length gap, 50 seeds per cell. Source: `results/rubric/prm_gamma.jsonl.gz` and `prm_gamma_summary.csv`; configuration: `analysis/configs/prm_gamma.json`.*

![Exploratory PRM* radius sensitivity](../figures/rubric_prm_gamma.pdf)

*Figure 8.3. Success, gap and collision-check summaries on M01–M03. Source: `results/rubric/prm_gamma_summary.csv`; generation: `analysis/prm_gamma.py`.*

Larger radius values generally consumed more edge-check work and reached fewer samples within the fixed growth budget; quality did not improve monotonically across maps. Exact paired map-level sign tests of success rates and median gaps, with Holm adjustment within each family, all have adjusted $p=1.0$ (`prm_gamma_comparisons.csv`). Three exploration maps provide little power, and selecting a gamma here would require an independent reporting dataset for a test claim. **Changing gamma is parameter sensitivity, not removal of an algorithm component.** No literal component-removal ablation was run; disabling the union-find connectivity precheck is an interpretable future candidate but is not evidence in this report.
