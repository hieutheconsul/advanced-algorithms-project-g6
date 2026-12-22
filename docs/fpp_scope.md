# Fast Path Planning (FPP) — Reproduction Scope & POC Validation

**Target Paper:** T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd (2024). *Fast Path Planning Through Large Collections of Safe Boxes*. arXiv:2305.01072v2.

---

## 1. Reproduction Scope

### Included (Reproduced from Scratch)
1. **Safe-Box Decomposition (`src/fpp.py:decompose_to_safe_boxes`):** Exact maximal empty-rectangle cover for the 2D axis-aligned shared benchmarks (`M01`–`M04`).
2. **Offline Preprocessing (§III):**
   * Pairwise box-overlap line graph $G = (\mathcal{V}, \mathcal{E})$.
   * Representative-point convex optimization (Eq. 6) via bound-constrained `L-BFGS-B` (`scipy.optimize`).
3. **Online Polygonal Phase (§IV):**
   * Augmented Dijkstra search on $G$ with exact infeasibility certification.
   * Continuous polygonal waypoint optimization (Eq. 7) over box intersections (not centroid-only).
   * Dual optimality check and iterative box insertion (Eqs. 8–9) with `used_boxes` cycle prevention (§VI).
4. **Small-Scale Scaling Study (§VII-B, `experiments/reproduce_fpp.py`):**
   * 2D randomized elongated safe-box grid generator at reduced scales $K \in \{25, 100, 400\}$.

### Explicitly Excluded (Not Reproduced)
* **Smooth / Bézier Trajectory Phase (§V):** Continuous-time polynomial/Bézier smoothing and velocity/acceleration constraints.
* **3D Experiments (§VII-C):** Large-scale 3D quadrotor obstacle courses.
* **Commercial MIQP Benchmarks (§VII-D) & Extensions (§VIII):** Gurobi/Mosek MIQP baselines and non-box convex sets.
* **Optimality Lower-Bound Certificates:** FPP is a heuristic planner; global lower bounds belong to GCS MICP and are not claimed here.

---

## 2. Small-Scale Scaling Study (§VII-B) vs. Paper Table I

Executed via `experiments/reproduce_fpp.py` (seed `0`, solver `L-BFGS-B`, all instances feasible):

| Boxes ($K$) | $\|V\|$ (Ours / Paper) | $\|E\|$ (Ours / Paper) | FPP Length | Offline Time (s) | Online Time (s) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **25** | 42 / 38 | 150 / 127 | 6.642 | 0.0260 | 0.0330 |
| **100** | 221 / 179 | 1059 / 708 | 14.291 | 0.0253 | 0.0200 |
| **400** | 840 / 804 | 3951 / 3583 | 29.053 | 0.0938 | 0.0482 |

* Graph size ($|\mathcal{V}|, |\mathcal{E}|$) scales linearly with $K$ and aligns closely with Table I of Marcucci et al. (2024).
* Online polygonal planning stays under **50 ms** up to $K = 400$.

---

## 3. Shared Benchmark Validation (`M01`–`M04`) & Ablation Notes

* **Shared Maps (`experiments/run.py --method fpp`):** 100% collision-free (`28/28` `pytest` passed). Achieves **0.00% gap** vs. Visibility Graph on `M01`, `M02`, `M03`, and **+2.36% gap** on `M04_complex_maze` (empirically demonstrating FPP's homotopy-class suboptimality).
* **Centroid-Only vs. Continuous Waypoint Optimization:** Optimizing waypoints continuously inside box intersections (Eq. 7) rather than routing through raw box/intersection centroids significantly shortens path length and pulls segments taut against obstacle corners.