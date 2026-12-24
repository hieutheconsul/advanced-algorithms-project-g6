# 5. Algorithm 2 — Partial FPP (Fast Path Planning)

This section presents our partial, from-scratch implementation of **Fast Path Planning Through Large Collections of Safe Boxes** (Marcucci et al., 2024) [2], covering **Offline Preprocessing (§III)**, **Online Polygonal Phase (§IV)**, theoretical properties, QA validation on the shared maps (`M01`–`M04`) and the 30-map benchmark suite (`instances/benchmark30`), and structural limitations. The reduced-scale paper reproduction study (§VII-B, $K \in \{25, 100, 400\}$) is reported separately in **Section 10**.

---

## 5.1 Problem Formulation & Safe-Box Decomposition

Let $\mathcal{W} = [x_{\min}, x_{\max}] \times [y_{\min}, y_{\max}] \subset \mathbb{R}^2$ be a bounded 2D workspace with polygonal obstacles $\mathcal{O}_1, \dots, \mathcal{O}_m$. The free space is covered by a collection of $K$ axis-aligned convex safe boxes:
$$\mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}, \quad \mathcal{B}_k = \{x \in \mathbb{R}^d \mid l_k \le x \le u_k\}.$$

For the shared 2D axis-aligned benchmarks (`M01`–`M04` and `instances/benchmark30`), we construct an **exact maximal safe-box cover** (`decompose_to_safe_boxes` in `src/fpp.py`) by partitioning $\mathcal{W}$ along all obstacle boundary coordinates and enumerating all maximal empty rectangles via 2D prefix sums. This guarantees zero conservatism loss ($\mathcal{S} = \mathcal{C}_{\text{free}}$) while preserving the pairwise box overlaps required by FPP.

---

## 5.2 Algorithm Design & Convex Formulations

FPP decouples planning into an **offline preprocessing phase** (query-independent) and an **online polygonal phase** (per start–goal query $(p^{\text{init}}, p^{\text{term}})$).

### Phase 1: Offline Preprocessing (§III)

1. **Overlap Line Graph Construction:** Construct an undirected graph $G = (\mathcal{V}, \mathcal{E})$ where:
   - Each vertex $v = \{k, l\} \in \mathcal{V}$ corresponds to a nonempty pairwise box intersection $\mathcal{I}_v = \mathcal{B}_k \cap \mathcal{B}_l \neq \emptyset$ ($k < l$).
   - Two vertices $u, v \in \mathcal{V}$ are connected by an edge $\{u, v\} \in \mathcal{E}$ if their corresponding intersections share a common box ($u \cap v \neq \emptyset$).
2. **Representative Point Optimization (Eq. 6):** Instead of fixing edge weights at intersection centroids, FPP assigns each vertex $v \in \mathcal{V}$ a representative point $x_v \in \mathcal{I}_v$ by solving the convex program:
   $$\min_{\{x_v\}_{v \in \mathcal{V}}} \sum_{\{u, v\} \in \mathcal{E}} \Vert{}x_u - x_v\Vert{}_2 \quad \text{subject to} \quad l_v \le x_v \le u_v, \; \forall v \in \mathcal{V}.$$
   Edge weights are set to $w_{uv} = \Vert{}x_u^* - x_v^*\Vert{}_2$. In `src/fpp.py`, we solve a smoothed Euclidean objective ($\sqrt{\Vert{}x_u - x_v\Vert{}_2^2 + \varepsilon}$) using bound-constrained `L-BFGS-B`.

### Phase 2: Online Polygonal Phase (§IV)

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

### Complexity & Guarantees
- **Offline Preprocessing:** Pairwise box intersection takes $O(K^2 d)$; line graph edges scale as $\vert{}\mathcal{E}\vert{} = O\big(\sum_{k=1}^K \deg(k)^2\big)$ (linear $O(K)$ for local covers); each `L-BFGS-B` step for Eq. (6) costs $O(\vert{}\mathcal{E}\vert{}d)$.
- **Online Polygonal Phase:** Augmented Dijkstra searches the line graph; waypoint optimization (Eq. 7) has $O(Nd)$ gradient work per iteration for $N$ active path boxes, which can be much smaller than $K$; dual checks cost $O(N\Delta d)$ per iteration. These per-step expressions do not bound the number of numerical optimizer iterations.
- **Soundness & Infeasibility Certificate:** For box-sequence index $1\le j\le N$, both $y_{j-1}$ and $y_j$ lie in $\mathcal B_{s_j}$. Convexity therefore keeps the entire segment $\overline{y_{j-1}y_j}$ in the safe box. Disconnection in $G_{\text{aug}}$ provides a deterministic **infeasibility certificate** on $\mathcal{S}$.

### Limitations
1. **No Smooth / Bézier Trajectory Phase (§V Excluded):** Per `docs/fpp_scope.md`, our implementation outputs piecewise-linear polygonal paths minimizing Euclidean length. Smooth Bézier curves, higher-order derivative costs (velocity/acceleration/jerk/snap), and traversal-time optimization are excluded to maintain a fair geometric comparison against Visibility Graph and PRM\*.
2. **Axis-Aligned Obstacle Assumption & AABB Conservatism:** `decompose_to_safe_boxes` is exact ($\mathcal{S} = \mathcal{C}_{\text{free}}$) on axis-aligned rectangular obstacles (such as `M01`–`M04` and all 30 maps in `benchmark30`). On general **non-axis-aligned (rotated) or concave polygons**, bounding-box approximation inflates obstacles ($\mathcal{S} \subsetneq \mathcal{C}_{\text{free}}$), which can swallow `start`/`goal` or block narrow diagonal corridors—causing **false infeasibility** or detours.
3. **Homotopy-Class Lock-In (Heuristic Suboptimality):** Unlike GCS MICP [4], FPP is a heuristic with **no lower-bound certificate**. Fixing the box sequence via Dijkstra can lock the path into a longer corridor when multiple routes exist (observed on `M04_complex_maze`; see Section 8.3 for the GCS/FPP distinction).

---

## 5.5 QA & Test Results (`M01`–`M04` and 30-Map Benchmark)

All outputs were verified using the shared collision validator (`src/geometry.py:free_segment`) and `pytest tests/test_fpp.py` (`28 passed`). Optimality gap is measured against the exact Visibility Graph shortest path $L^*$:
$$\text{Gap (\%)} = 100 \times \frac{L_{\text{FPP}} - L^*}{L^*}.$$

### 1. Shared Maps (`M01`–`M04`)

| Map | Safe Boxes ($K$) | Line Graph ($\Vert{}V\Vert{}, \Vert{}E\Vert{}$) | VisGraph $L^*$ | FPP Length ($L$) | Optimality Gap (%) | Offline (ms) | Online (ms) | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `M01_simple` | 4 | (4, 4) | 17.416 | 17.416 | **0.00%** | 6.20 | 5.34 | `ok` |
| `M02_cluttered` | 9 | (17, 52) | 26.525 | 26.525 | **0.00%** | 24.78 | 9.19 | `ok` |
| `M03_narrow_passage` | 3 | (2, 1) | 20.093 | 20.093 | **0.00%** | 9.08 | 10.98 | `ok` |
| `M04_complex_maze` | 23 | (84, 589) | 30.073 | 30.783 | **+2.36%** | 162.96 | 10.87 | `ok` |

*Table 5.1. Authored FPP sanity-check results on M01–M04; these maps are excluded from the B01–B30 benchmark aggregates.*

![FPP Safe Boxes and Paths on M01–M04](../figures/fpp_M01_M04_paths.png)

*Figure 5.1. Safe boxes and paths on the four sanity-check maps.*

### 2. Extended 30-Map QA (`instances/benchmark30`)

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
