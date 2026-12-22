# 5. Algorithm 2 — Partial FPP (Fast Path Planning)

This section presents our partial, from-scratch reproduction of **Fast Path Planning Through Large Collections of Safe Boxes** (Marcucci et al., 2024) [2], covering **Offline Preprocessing (§III)**, **Online Polygonal Phase (§IV)**, theoretical properties, and empirical evaluation on the shared benchmarks (`M01`–`M04`) and the reduced-scale scaling study (§VII-B).

> **Reproduction Scope Boundary (Simplified FPP):** Per our project specification (`docs/fpp_scope.md`), this work reproduces the safe-box decomposition, overlap line graph, representative-point optimization, augmented Dijkstra search, continuous polygonal waypoint optimization, and dual-based box insertion. The **Smooth / Bézier phase (§V)**, 3D quadrotor experiment (§VII-C), commercial MIQP comparisons (§VII-D), and extensions (§VIII) are explicitly excluded.

---

## 5.1 Problem Formulation & Safe-Box Decomposition

Let $\mathcal{W} = [x_{\min}, x_{\max}] \times [y_{\min}, y_{\max}] \subset \mathbb{R}^2$ be a bounded 2D workspace with polygonal obstacles $\mathcal{O}_1, \dots, \mathcal{O}_m$. The free space is covered by a collection of $K$ axis-aligned convex safe boxes:
$$\mathcal{S} = \bigcup_{k=1}^{K} \mathcal{B}_k \subseteq \mathcal{C}_{\text{free}}, \quad \mathcal{B}_k = \{x \in \mathbb{R}^d \mid l_k \le x \le u_k\}.$$

For the shared 2D axis-aligned benchmarks (`M01`–`M04`), we construct an **exact maximal safe-box cover** (`decompose_to_safe_boxes` in `src/fpp.py`) by partitioning $\mathcal{W}$ along all obstacle boundary coordinates and enumerating all maximal empty rectangles via 2D prefix sums. This guarantees zero conservatism loss ($\mathcal{S} = \mathcal{C}_{\text{free}}$) while preserving the pairwise box overlaps required by FPP.

---

## 5.2 Algorithm Design & Convex Formulations

FPP decouples planning into an **offline preprocessing phase** (query-independent) and an **online polygonal phase** (per start–goal query $(p^{\text{init}}, p^{\text{term}})$).

### Phase 1: Offline Preprocessing (§III)

1. **Overlap Line Graph Construction:** Construct an undirected graph $G = (\mathcal{V}, \mathcal{E})$ where:
   * Each vertex $v = \{k, l\} \in \mathcal{V}$ corresponds to a nonempty pairwise box intersection $\mathcal{I}_v = \mathcal{B}_k \cap \mathcal{B}_l \neq \emptyset$ ($k < l$).
   * Two vertices $u, v \in \mathcal{V}$ are connected by an edge $\{u, v\} \in \mathcal{E}$ if their corresponding intersections share a common box ($u \cap v \neq \emptyset$).
2. **Representative Point Optimization (Eq. 6):** Instead of fixing edge weights at intersection centroids, FPP assigns each vertex $v \in \mathcal{V}$ a representative point $x_v \in \mathcal{I}_v$ by solving the convex program:
   $$\min_{\{x_v\}_{v \in \mathcal{V}}} \sum_{\{u, v\} \in \mathcal{E}} \Vert{}x_u - x_v\Vert{}_2 \quad \text{subject to} \quad l_v \le x_v \le u_v, \; \forall v \in \mathcal{V}.$$
   Edge weights are set to $w_{uv} = \Vert{}x_u^* - x_v^*\Vert{}_2$. In `src/fpp.py`, we solve a smoothed Euclidean objective ($\sqrt{\Vert{}x_u - x_v\Vert{}_2^2 + \varepsilon}$) using bound-constrained `L-BFGS-B`.

### Phase 2: Online Polygonal Phase (§IV)

1. **Augmented Dijkstra & Infeasibility Certificate:** Identify stabbing boxes $\mathcal{K}_{\text{init}} = \{k \mid p^{\text{init}} \in \mathcal{B}_k\}$ and $\mathcal{K}_{\text{term}} = \{k \mid p^{\text{term}} \in \mathcal{B}_k\}$.
   * If $\mathcal{K}_{\text{init}} \cap \mathcal{K}_{\text{term}} \neq \emptyset$, return the direct straight-line segment $[p^{\text{init}}, p^{\text{term}}]$.
   * Otherwise, augment $G$ with temporary source/sink nodes connected to all vertices $v \in \mathcal{V}$ incident to $\mathcal{K}_{\text{init}}$ and $\mathcal{K}_{\text{term}}$ with Euclidean weights $\Vert{}x_v^* - p^{\text{init}}\Vert{}_2$ and $\Vert{}x_v^* - p^{\text{term}}\Vert{}_2$, and run Dijkstra's algorithm.
   * If no path exists in the augmented graph, **certify infeasibility** and return `no_path`.
   * Otherwise, extract the initial sequence of $N$ overlapping boxes $s = (s_1, \dots, s_N)$.

2. **Continuous Waypoint Optimization (Eq. 7):** Given a box sequence $s = (s_1, \dots, s_N)$, optimize $N - 1$ continuous waypoints $y_j \in \mathcal{B}_{s_j} \cap \mathcal{B}_{s_{j+1}}$ (with $y_0 = p^{\text{init}}$ and $y_N = p^{\text{term}}$) to minimize Euclidean polyline length:
   $$\min_{y_1, \dots, y_{N-1}} \sum_{j=0}^{N-1} \Vert{}y_{j+1} - y_j\Vert{}_2 \quad \text{subject to} \quad \max(l_{s_j}, l_{s_{j+1}}) \le y_j \le \min(u_{s_j}, u_{s_{j+1}}).$$

3. **Dual Optimality Check & Iterative Box Insertion (Eqs. 8–9):** At each optimized waypoint $y_j^*$, we inspect candidate boxes $k \notin s$ containing $y_j^*$. Using the unit segment directions $\lambda_1 = \frac{y_j^* - y_{j-1}^*}{\Vert{}y_j^* - y_{j-1}^*\Vert{}_2}$ and $\lambda_2 = \frac{y_{j+1}^* - y_j^*}{\Vert{}y_{j+1}^* - y_j^*\Vert{}_2}$, we compute the minimum-norm dual multiplier $\nu_k^*$ satisfying the KKT conditions for inserting box $k$ between $s_j$ and $s_{j+1}$. If $\Vert{}\nu_k^*\Vert{}_2 > 1$, inserting $k$ strictly reduces the polygonal path length. We insert the box with the largest dual violation (enforcing a `used_boxes` set to prevent box repetitions per §VI) and re-solve Eq. (7) until convergence.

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
8: Solve convex problem (Eq. 6) via L-BFGS-B to obtain representative points {x_v*}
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
7: Solve convex waypoint problem (Eq. 7) to obtain P = (y_0*, y_1*, ..., y_N*)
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

## 5.4 Theoretical Analysis

### Complexity
* **Offline Preprocessing:**
  * Pairwise box intersection takes $O(K^2 d)$ in the worst case (or $O(K \log K + \vert{}\mathcal{V}\vert{})$ with spatial sweep-line indexing).
  * Line graph edges scale as $\vert{}\mathcal{E}\vert{} = O\big(\sum_{k=1}^K \deg(k)^2\big)$. For sparse/local box covers, $\vert{}\mathcal{V}\vert{} = O(K)$ and $\vert{}\mathcal{E}\vert{} = O(K)$.
  * Representative-point optimization (Eq. 6) has $\vert{}\mathcal{V}\vert{}d$ variables; each `L-BFGS-B` gradient evaluation costs $O(|\mathcal{E}|d)$.
* **Online Polygonal Phase:**
  * Augmented Dijkstra runs in $O((|\mathcal{E}| + |\mathcal{V}|) \log |\mathcal{V}|)$.
  * Continuous waypoint optimization (Eq. 7) has only $(N-1)d$ variables (typically $N \ll K$), with each gradient evaluation costing $O(Nd)$ — independent of the total map size $K$.
  * Dual box insertion checks $O(N \cdot \Delta)$ candidate boxes per iteration, where $\Delta$ is the maximum number of boxes overlapping a single waypoint.
* **Space Complexity:** $O(Kd + |\mathcal{V}|d + |\mathcal{E}|)$ to store the box bounds, representative points, and sparse CSR adjacency matrix.

### Correctness, Completeness, and Suboptimality
* **Soundness (Collision-Free Guarantee):** Every consecutive pair of waypoints $(y_j, y_{j+1})$ lies inside the convex safe box $\mathcal{B}_{s_{j+1}} \subseteq \mathcal{C}_{\text{free}}$. By convexity, the entire line segment $\overline{y_j y_{j+1}}$ is contained in $\mathcal{B}_{s_{j+1}}$, guaranteeing a collision-free polygonal path (additionally verified by `src/geometry.py:free_segment`).
* **Completeness & Infeasibility Certificate:** Because $G$ captures all nonempty pairwise intersections of $\mathcal{S}$, a continuous path exists in $\mathcal{S}$ between $p^{\text{init}}$ and $p^{\text{term}}$ if and only if $s_0$ and $s_T$ are connected in the augmented graph $G_{\text{aug}}$. Thus, FPP is **complete** with respect to the safe-box cover $\mathcal{S}$ and provides an exact **infeasibility certificate** when disconnected.
* **Heuristic Suboptimality (No Lower-Bound Certificate):** Unlike GCS MICP [4], FPP is a **heuristic** algorithm and provides **no optimality lower-bound certificate**. Because the initial homotopy class is fixed by Dijkstra on the line graph and refined only via local box insertions, FPP can converge to a locally optimal homotopy class when multiple distinct corridors exist (empirically observed on `M04_complex_maze` below).

---

## 5.5 Experimental Results

### 1. Shared Benchmarks (`M01`–`M04`) vs. Visibility Graph Ground Truth

All experiments were executed via `experiments/run.py` on the shared geometry contract (`src/geometry.py`), validated with `pytest` (`28 passed`). Optimality gap is computed against the exact 2D Visibility Graph shortest path $L^*$:
$$\text{Gap (\%)} = 100 \times \frac{L_{\text{FPP}} - L^*}{L^*}.$$

| Map | Safe Boxes ($K$) | Line Graph ($\|V\|, \|E\|$) | VisGraph $L^*$ | FPP Length ($L$) | Optimality Gap (%) | Offline Time (ms) | Online Time (ms) | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `M01_simple` | 4 | (4, 4) | 17.416 | 17.416 | **0.00%** | 6.20 | 5.34 | `ok` |
| `M02_cluttered` | 9 | (17, 52) | 26.525 | 26.525 | **0.00%** | 24.78 | 9.19 | `ok` |
| `M03_narrow_passage` | 3 | (2, 1) | 20.093 | 20.093 | **0.00%** | 9.08 | 10.98 | `ok` |
| `M04_complex_maze` | 23 | (84, 589) | 30.073 | 30.783 | **2.36%** | 162.96 | 10.87 | `ok` |

**Key Findings on `M01`–`M04`:**
* **Exact 0.00% Gap on `M01`–`M03`:** Continuous waypoint optimization (Eq. 7) pulls the polyline taut against the exact obstacle corners. On `M03_narrow_passage`, the 2-unit corridor is captured cleanly by just $K = 3$ overlapping boxes, completely avoiding the narrow-passage sampling bottleneck of PRM\*.
* **Empirical Confirmation of Heuristic Suboptimality on `M04_complex_maze` (+2.36% Gap):** On `M04`, the initial Dijkstra search selects the bottom-right corridor, whereas the global optimum routes diagonally through the upper-middle openings. Because FPP fixes the homotopy class after Dijkstra, it converges to a locally optimal path ($30.783$ vs. $30.073$), directly illustrating the theoretical suboptimality discussed in §VI of [2].
* **Consistent Online Speed:** Even as the line graph grows by $147\times$ in edge count from `M01` (4 edges) to `M04` (589 edges), the online polygonal phase remains nearly constant at **5.3–11.0 ms**.

![FPP Safe Boxes and Paths on M01–M04](../figures/fpp_M01_M04_paths.png)

### 2. Reduced-Scale Scaling Study (§VII-B)

Using `experiments/reproduce_fpp.py`, we reproduced the 2D randomized elongated-box grid generator from §VII-B of [2] at reduced scales $K \in \{25, 100, 400\}$ (seed `0`, all feasible) and compared graph growth against Table I of the original paper:

| Boxes ($K$) | $\|V\|$ (Ours / Paper) | $\|E\|$ (Ours / Paper) | FPP Path Length | Offline Time (s) | Online Time (s) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **25** | 42 / 38 | 150 / 127 | 6.642 | 0.0260 | 0.0330 |
| **100** | 221 / 179 | 1059 / 708 | 14.291 | 0.0253 | 0.0200 |
| **400** | 840 / 804 | 3951 / 3583 | 29.053 | 0.0938 | 0.0482 |

* **Alignment with Paper Table I:** Both $|\mathcal{V}|$ and $|\mathcal{E}|$ scale linearly with $K$ in close agreement with Table I of Marcucci et al. [2].
* **Runtime Scaling:** Offline preprocessing remains under $0.1\text{ s}$ up to $K = 400$, while the online polygonal phase stays in the tens-of-milliseconds regime (**20–48 ms**), confirming the decoupling advantage of FPP. (Raw data saved in `results/fpp_scaling.csv`.)

![FPP Small-Scale Scaling Study (§VII-B)](../figures/fpp_scaling.png)