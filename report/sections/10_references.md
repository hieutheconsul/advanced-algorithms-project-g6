# 10. FPP Paper Reproduction & Application

This section documents **Thư's standalone reproduction** of **Fast Path Planning Through Large Collections of Safe Boxes** (Marcucci et al., 2024) [2] and the direct application of the exact same FPP codebase (`src/fpp.py`) to the shared 30-map benchmark suite (`instances/benchmark30`).

> **Scope Separation:** This section covers **only** the Partial FPP reproduction (§III–§IV and §VII-B of [2]) and its 30-map evaluation. It is strictly separated from—and not merged with—Toàn's separate GCS/FPP-lite reproduction and experimental benchmarking.

---

## 10.1 Reproduction Setup: Scope, Solver, and Differences from [2]

* **Reproduced Source & Paper Reference:**
  * *Paper:* T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd, *"Fast Path Planning Through Large Collections of Safe Boxes,"* arXiv:2305.01072v2, Jan. 2024 [2] (Offline Preprocessing §III, Online Polygonal Phase §IV, and 2D Scaling Study §VII-B).
  * *Code & Logs:* `src/fpp.py`, `experiments/reproduce_fpp.py`, `results/paper_repro.csv`, `report/figures/fpp_scaling.png`.
* **Key Differences & Limitations vs. Original Paper:**
  1. **Reduced Scale:** Evaluated at $P \in \{5, 10, 20\}$ ($K \in \{25, 100, 400\}$ boxes, seed `0`) instead of up to $K = 10{,}000$ in [2] to fit local CPU budgets.
  2. **Solver Substitution:** Uses bound-constrained `L-BFGS-B` on a $C^\infty$-smoothed Euclidean surrogate ($\varepsilon = 10^{-10}$ offline, $10^{-12}$ online) rather than commercial SOCP solvers (Clarabel/MOSEK).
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

![FPP Reduced-Scale Log–Log Scaling Study (§VII-B)](../figures/fpp_scaling.png)

* **Graph Growth Alignment:** Increasing $K$ by $16\times$ ($25 \to 400$) scales $|\mathcal{V}|$ by $20.0\times$ and $|\mathcal{E}|$ by $26.3\times$, closely matching Table I of [2] (minor constant-factor differences reflect random seed realizations).
* **Online Decoupling:** Offline preprocessing stays under **0.10 s** up to $K = 400$, while online polygonal planning remains in the **20.0–48.2 ms** regime because Eq. (7) scales with active path boxes $N \ll K$.

---

## 10.3 Application to the 30 Benchmark Maps & Cross-Algorithm Comparison

We applied the **exact same `src/fpp.py` solver** (without tuning or map-specific modifications) to all 30 maps in `instances/benchmark30/` (`experiments/qa_fpp_benchmark30.py`, raw log in `results/fpp_benchmark30_qa.csv`), validated under the shared `src/geometry.py:free_segment` collision checker.

### 1. FPP Results on `instances/benchmark30` vs. Visibility Graph Ground Truth

| Category | Maps ($n$) | Axis-Aligned | FPP Valid | False `no_path` | Safe Boxes ($K$) | Gap vs. VG (Med / Max) | Offline Med (ms) | Online Med (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Simple (`B01`–`B10`)** | 10 | 10 / 10 | 10 / 10 | 0 | 4 | **0.00% / 0.00%** | 1.4 | 2.2 |
| **Cluttered (`B11`–`B20`)** | 10 | 10 / 10 | 10 / 10 | 0 | 13 | **0.00% / 0.00%** | 24.5 | 6.6 |
| **Narrow (`B21`–`B30`)** | 10 | 10 / 10 | 10 / 10 | 0 | 9–10 | **0.00% / 0.00%** | 12.8 | 4.0 |
| **All 30 Maps** | **30** | **30 / 30** | **30 / 30** | **0** | **4–13** | **0.00% / 0.00%** | **12.8** | **3.9** |

### 2. Comparative Positioning: FPP vs. VG, GCS, and PRM\* on 30 Maps

| Algorithm | Optimality / Gap on `benchmark30` | Narrow Passage (`B21`–`B30`) | Online Runtime Behavior | Certificates & Guarantees |
| :--- | :--- | :--- | :--- | :--- |
| **Visibility Graph + A\* [1]** | **0.00%** (exact 2D global optimum $L^*$) | Exact, deterministic | Fast on low vertex counts; offline scales as $O(n^2 \log n)$–$O(n^3)$ | Complete + globally optimal in 2D; exact infeasibility. |
| **Partial FPP (Ours, `src/fpp.py`) [2]** | **0.00% med / 0.00% max** (30/30 valid) | **10/10 valid, 0.00% gap, 4.0 ms online** | **3.9 ms median online**; decoupled from $K$ | Complete + exact infeasibility on $\mathcal{S}$; **heuristic** (no LB certificate). |
| **GCS (MICP / Relaxation) [4]** | Global optimum (MICP) or tight convex LB *(see Section 8/9 for Toàn's benchmark)* | Strong (convex regions bypass narrow-passage sampling) | Heavier per query than FPP due to perspective relaxation / MICP | **Provides global lower-bound certificate**; NP-hard in general. |
| **PRM\* [3]** | Positive gap & variance at finite $n$ *(see Section 8/9 for Toàn's multi-seed stats)* | Degrades in narrow corridors (higher failure / variance) | Fast graph query, but requires large $n$ for low gap | Probabilistically complete & asymptotically optimal; **no infeasibility certificate**. |

### 3. Explanation of Observed Behavior
1. **Why FPP Matches VG (0.00% Gap) on All 30 Maps:** Because every map in `benchmark30` is axis-aligned, `decompose_to_safe_boxes` yields an exact cover ($\mathcal{S} = \mathcal{C}_{\text{free}}$) with $K \le 13$ boxes. Once Dijkstra selects the optimal box corridor, continuous waypoint optimization (Eq. 7) pulls the polyline taut onto the exact obstacle corners—recovering the Visibility Graph optimum $L^*$ without discretization error.
2. **Why FPP Outperforms PRM\* on Narrow Passages (`B21`–`B30`):** A narrow corridor is represented deterministically by a single overlapping safe box ($K = 9\text{–}10$ total), eliminating the low-probability sampling bottleneck that causes PRM\* to suffer high variance or failure.
3. **Trade-Off vs. GCS and Non-Axis-Aligned Limits:** FPP achieves **3.9 ms** median online speed by dropping GCS's global perspective relaxation, sacrificing the lower-bound certificate (hence the +2.36% homotopy-class gap observed on `M04_complex_maze`). On non-axis-aligned or concave maps outside `benchmark30`, AABB inflation would introduce conservatism ($\mathcal{S} \subsetneq \mathcal{C}_{\text{free}}$) and potential false `no_path`.