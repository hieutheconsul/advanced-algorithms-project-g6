# Advanced Algorithms — Topic Handbook (all 12 topics)

> **Course:** Advanced Algorithms (Giải thuật nâng cao), Thầy Lê Hồng Trang, HCMUT.
> **Source brief:** `Advanced_Algorithms_Project_Topics_EN.pdf`.
> **Team:** 3 members. A = team leader, B, C = integrator / reproducibility. Language: Python.
> **Prepared:** 2026-11-08 with Claude Code (web research by 3 parallel agents). Declare this in the report's AI-use appendix (§5.4).
> **How links were checked:** arXiv API, Crossref/DOI, GitHub API, PyPI JSON. Anything marked *(not verified)* could not be checked.
> **Companion files:** `Topic_Selection_Report.md` (common guidance: report, repo and video structure, week-by-week task tables) and `Session_Context_Log.md`.

**Every topic below uses the same five sections:**

| § | Section | What it gives you |
|---|---|---|
| N.1 | **Ranking** | Difficulty rank and score, criterion breakdown, key risk, grade potential, bonus path |
| N.2 | **Required outputs** | The brief's minimum requirements, plus concrete deliverables (code, tests, metrics, plots, analysis, video) |
| N.3 | **Approach to solve** | Step-by-step pipeline (formulation → baseline → main algorithm → theory → experiments → ablation → bonus) and the A/B/C split |
| N.4 | **Resources to explore** | Papers, code, benchmarks, libraries, tutorials, with links |
| N.5 | **Terminology** | Key terms with one-line definitions |

---

## 0. Overview

### 0.1 Ranking of all topics (1 = hardest)

Each criterion is scored from 1 (easy / low risk) to 5 (hard / high risk). Score = 0.20·**T**heory + 0.25·**I**mplementation + 0.20·**R**esource scarcity + 0.15·**C**ompute + 0.20·**G**rade risk.

| Rank | #   | Topic                                    | PDF level | Score | Verdict                               |
| ---- | --- | ---------------------------------------- | --------- | ----- | ------------------------------------- |
| 1    | 12  | Multi-robot motion planning (continuous) | Hard      | 4.20  | Avoid                                 |
| 2    | 3   | Geometry-guided planning & GCS           | Hard      | 3.85  | Avoid (Drake/Python 3.12 constraints) |
| 2    | 8   | Online CCPP in unknown environments      | Hard      | 3.85  | Avoid (no ε\* code)                   |
| 4    | 10  | Large-scale MAPF (PIBT, LaCAM\*, LNS)    | Hard      | 3.75  | Avoid (1,000 agents in Python)        |
| 5    | 7   | 3D coverage / inspection                 | Hard      | 3.45  | 🥈 Doable "Hard"                      |
| 6    | 5   | Boustrophedon + GTSP                     | Med–Hard  | 3.10  | Possible (geometry risk)              |
| 7    | 9   | CBS / ECBS / EECBS                       | Med–Hard  | 2.95  | 🥉 Strongest proofs                   |
| 7    | 1   | Informed & batch sampling planning       | Med–Hard  | 2.95  | Possible (compute heavy)              |
| 9    | 11  | Multi-robot CCPP (DARP + STC)            | Med–Hard  | 2.65  | 🥇 **Recommended**                    |
| 10   | 2   | Biased sampling for narrow passages      | Med–Hard  | 2.35  | Safe but can look "small"             |
| 11   | 4   | Metaheuristics vs. A\*/Theta\*           | Medium    | 1.80  | Safe; value lies in the analysis      |
| 12   | 6   | Grid CCPP: STC / Wavefront / BA\*        | Medium    | 1.65  | Lowest risk; needs an extension       |

> **Rubric reminder (§6.2):** topic difficulty is **not** graded. The weights are Analysis 20%, Experiments 25%, Video 25%, Implementation 10%, Reproducibility 10%, Overview 10%, plus a bonus of up to +1. **Shortlist: 11 > 7 > 9 > 6 + turn-minimising extension.**

### 0.2 Setup facts that matter for every topic (verified Nov 2026)

- **Python version.** The latest `shapely` (2.2), `networkx` (3.7), `pulp` (4.2) and `cvxpy` (1.9) need Python 3.11 or 3.12+. **Recommendation:** standardise on **Python 3.12**. If you must stay on 3.10, pin `shapely==2.1.2`, `networkx==3.4.2`, `pulp==3.3.2`.
- **OMPL** (`pip install ompl` 2.0.1) has wheels for Linux and macOS 15+ only; no Windows (use WSL2). Version 2.0 rewrote the Python bindings, so old tutorials may break.
- **Drake** (`pip install drake` 1.58) needs Python ≥ 3.12 and runs only on macOS 26+ arm64 or Ubuntu 24.04+.
- **elkai** (LKH TSP solver) has wheels for Windows, Linux and macOS up to Python 3.13. It accepts asymmetric matrices. Its licence is non-commercial.
- **Integrity rule:** reference code is for **cross-checking only**. Write the core algorithm yourselves and credit every borrowed snippet.
- **Shared environment:** one Ubuntu 24.04 + Python 3.12 environment (a laptop or a cloud VM) runs every topic.

---

# GROUP A — Single-robot motion & path planning (Topics 1–4)

## Topic 1 — Informed & batch sampling-based planning

### 1.1 Ranking

| PDF level | Rank (1 = hardest) | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium–Hard | **7 / 12 (tie)** | **2.95** | 3 | 3 | 2 | 4 | 3 | Fair |

- **Key risk:** compute. You need 50–100 runs per planner, cost–time curves, and a Python vs. C++ (OMPL) comparison, which should therefore be made on **collision-check counts**, not just wall time.
- **Easy to max out:** Video (tree growth, shrinking ellipse).
- **Hard to max out:** Experiments.
- **Video:** ★★★★.
- **Bonus path:** BIT\*/EIT\*/FCIT\* via OMPL; 7-DoF Panda through VAMP or MotionBenchMaker.

### 1.2 Required outputs

**Minimum (from the brief):**
- Implement RRT\* and Informed RRT\* (or BIT\*) in R²–R⁴.
- Compare with RRT-Connect (OMPL) on ≥ 3 problem classes, with ≥ 50 runs per planner.
- Report success rate, time to first solution and cost–time curves.

| Kind | Output |
|---|---|
| Code | `core/env.py` (box/sphere worlds, d ∈ {2,3,4}, vectorised collision checks **with call counters**) · `algorithms/rrt.py`, `rrt_star.py` (r_n schedule, k-d tree, rewiring) · `informed_rrt_star.py` (hyperspheroid sampler) · optional `bit_star.py` · `baselines/ompl_rrtconnect.py` (same validity callback) · `bounds/visgraph.py` (exact 2D optimum) · `bench/runner.py` · `analysis/stats.py` |
| Tests | Tree validity (edges collision-free, cost(child) = cost(parent) + ‖edge‖); cost non-increasing over time; informed samples inside the ellipsoid and uniform (χ² on radial shells) |
| Metrics | Success vs. time; time and collision checks to first solution; cost–time curves (median + IQR); final gap to the visibility-graph optimum (2D) or best-known cost; nodes, memory |
| Plots | Cost–time curves per class × dimension; success vs. time; log–log time vs. n; P(sample ∈ informed set) vs. d (analytic + Monte Carlo); ablation bars; profiler pie (collision checking / nearest neighbour) |
| Analysis | Informed-set lemma; hyperspheroid volume; PC vs. AO; the r_n threshold γ\* (Karaman–Frazzoli); O(log n) per iteration |
| Video | RRT\* vs. Informed RRT\* tree growth with the ellipse shrinking; BIT\* batches; live cost–time curve |

### 1.3 Approach to solve

1. **Formulation.**
   - (X_free, x_s, X_goal, c) with cost = length. The general problem is PSPACE-hard (Reif 1979).
   - So the target is PC/AO guarantees. Define almost-sure convergence to c\*.
2. **Environments.**
   - [0,1]^d for d = 2, 3, 4. Three classes: random clutter, wall with a gap, bug-trap/maze.
   - Collision calls are the language-independent cost metric.
3. **Baselines.** RRT and OMPL RRT-Connect, wrapping the **same** Python validity function. Report the wall-time caveat.
4. **RRT\*.**
   - r_n = min(η, γ(log n/n)^{1/d}) with γ > γ\* = 2(1+1/d)^{1/d}(μ(X_free)/ζ_d)^{1/d}, or k-nearest with k > e(1+1/d)·log n.
   - Nearest neighbours: cKDTree rebuilt every √n insertions plus a buffer scan.
5. **Informed RRT\*.** Once c_best < ∞:
   - sample x = C·L·x_ball + x_centre, where L = diag(c_best/2, √(c_best²−c_min²)/2, …) and C is the rotation from the SVD;
   - reject samples outside X;
   - prune nodes with f̂ ≥ c_best.
6. **(Optional) BIT\*.**
   - Informed sample batches form an implicit RGG.
   - Edge queue ordered by g + ĉ + ĥ, with lazy collision checks.
   - Cross-check against PythonRobotics `BatchInformedRRTStar`.
7. **Theory.**
   - (a) Lemma: every improving state lies in X_f̂ = {x : ‖x−x_s‖+‖x_g−x‖ ≤ c_best}, by the triangle inequality.
   - (b) vol(X_f̂) = ζ_d·(c_best/2)·(√(c_best²−c_min²)/2)^{d−1}, so P(hit) collapses as d grows.
   - (c) RRT is not AO; RRT\* is AO for γ > γ\*.
   - (d) O(log n) per iteration, O(n log n) in total.
   - (e) Linear convergence without obstacles (Gammell T-RO 2018).
8. **Experiments.**
   - 3 planners × 3 classes × 3 dimensions × **100 seeds**, with fixed time and collision-check budgets.
   - Log (t, c_best) and interpolate on a common grid.
   - Statistics: Mann–Whitney U (or Wilcoxon when paired) + Holm; Cliff's δ; Wilson CIs for success.
9. **Ablation.** Informed vs. uniform sampling; γ ∈ {0.5, 1, 2, 4}·γ\*; k-nearest vs. radius; goal bias; pruning on/off; k-d tree vs. brute force; edge resolution δ.
10. **Bonus.** BIT\*/ABIT\*/EIT\*/FCIT\* via OMPL 2.0; 7-DoF Panda (VAMP / MotionBenchMaker); FCIT\* time spent on nearest neighbours vs. RRT\*.

**Split:**
- **A (leader):** RRT\*, nearest-neighbour structures, complexity + AO theory.
- **B:** informed sampler, proofs, probability plot, BIT\*.
- **C (integrator):** environments, counters, OMPL wrapper, visibility-graph optimum, runner, statistics, video.

### 1.4 Resources to explore

| Type      | Resource                                                                    | Link                                                                              | Notes                                                                                                                          |
| --------- | --------------------------------------------------------------------------- | --------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| Paper     | Karaman & Frazzoli, Sampling-based optimal motion planning, IJRR 30(7) 2011 | https://arxiv.org/abs/1105.1186                                                   | RRT\*, PRM\*, γ\*, AO proofs                                                                                                   |
| Paper     | Gammell et al., Informed RRT\*, IROS 2014                                   | https://arxiv.org/abs/1404.2334                                                   | Direct ellipsoid sampling                                                                                                      |
| Paper     | Gammell et al., Informed Sampling for AO Planning, T-RO 34(4) 2018          | https://arxiv.org/abs/1706.06454                                                  | **Best theory source**                                                                                                         |
| Paper     | Gammell et al., BIT\*, ICRA 2015                                            | https://arxiv.org/abs/1405.5848                                                   | Batch planner                                                                                                                  |
| Paper     | Strub & Gammell, ABIT\* (ICRA 2020) · AIT\*/EIT\* (IJRR 41(4) 2022)         | https://arxiv.org/abs/2111.01877                                                  | Bonus planners                                                                                                                 |
| Paper     | Wilson et al., FCIT\*, ICRA 2025                                            | https://arxiv.org/abs/2411.17902                                                  | Nearest-neighbour-free planner                                                                                                 |
| Paper     | Thomason et al., VAMP, ICRA 2024                                            | https://arxiv.org/abs/2309.14545                                                  | SIMD collision checking                                                                                                        |
| Paper     | Janson et al., FMT\*                                                        | https://arxiv.org/abs/1306.3532                                                   | Alternative AO baseline                                                                                                        |
| Paper     | Kuffner & LaValle, RRT-Connect, ICRA 2000                                   | DOI 10.1109/ROBOT.2000.844730                                                     | Baseline                                                                                                                       |
| Survey    | Gammell & Strub, AO sampling-based planning, Annu. Rev. CRAS 2021           | https://arxiv.org/abs/2009.10484                                                  | Covers the overview section                                                                                                    |
| Library   | OMPL (`pip install ompl` 2.0.1)                                             | https://ompl.kavrakilab.org/installation.html                                     | Wheels for Linux + macOS 15+, cp310–313; **no Windows** (use WSL2). 2.0 rewrote the Python bindings, so old examples may break |
| Code (Py) | PythonRobotics (RRTStar, InformedRRTStar, BatchInformedRRTStar)             | https://github.com/AtsushiSakai/PythonRobotics                                    | Active; cross-check                                                                                                            |
| Code (Py) | zhm-real/PathPlanning (rrt_2D)                                              | https://github.com/zhm-real/PathPlanning                                          | Good animations; unmaintained since 2023                                                                                       |
| Code      | KavrakiLab/vamp (`vamp-planner`)                                            | https://github.com/KavrakiLab/vamp                                                | Source-only on PyPI (compiles C++); bonus only                                                                                 |
| Benchmark | MotionBenchMaker, RA-L 2022                                                 | https://github.com/KavrakiLab/motion_bench_maker                                  | 7-DoF problems                                                                                                                 |
| Tool      | OMPL benchmarking + Planner Arena                                           | https://ompl.kavrakilab.org/benchmark.html · https://github.com/ompl/plannerarena | Planner Arena is now a separate Python app                                                                                     |
| Book      | LaValle, *Planning Algorithms*, ch. 5                                       | https://lavalle.pl/planning/                                                      | Free                                                                                                                           |

### 1.5 Terminology

| Term                            | Definition                                                                                      |
| ------------------------------- | ----------------------------------------------------------------------------------------------- |
| C-space / X_free                | Set of robot configurations; X_free is the obstacle-free subset                                 |
| Probabilistic completeness (PC) | P(find a solution, given one exists) → 1 as n → ∞                                               |
| Asymptotic optimality (AO)      | Returned cost → c\* almost surely as n → ∞                                                      |
| Random geometric graph (RGG)    | Graph on random samples with edges within radius r_n (or the k nearest)                         |
| Connection radius r_n           | γ(log n/n)^{1/d}; shrinks slowly enough to keep AO                                              |
| γ\* threshold                   | Minimum constant above which RRT\*/PRM\* are AO                                                 |
| Rewiring                        | Re-parenting a neighbour through the new node when that lowers its cost-to-come                 |
| Cost-to-come g(x)               | Tree cost from x_s to x                                                                         |
| Admissible heuristic f̂(x)      | ‖x−x_s‖ + ‖x_g−x‖; lower bound on any path through x                                            |
| Informed set X_f̂               | {x : f̂(x) ≤ c_best}; contains every state that can improve the solution                        |
| Prolate hyperspheroid           | Ellipsoid with foci x_s, x_g, transverse diameter c_best, conjugate diameters √(c_best²−c_min²) |
| c_min                           | ‖x_g − x_s‖, the straight-line lower bound                                                      |
| ζ_d                             | Volume of the unit d-ball, π^{d/2}/Γ(d/2+1)                                                     |
| Batch sampling                  | Add m samples at once and search the implicit graph (BIT\* family)                              |
| Implicit graph                  | Edges not stored; evaluated lazily when needed                                                  |
| Lazy collision checking         | Validate an edge only when it is about to be used                                               |
| Anytime planner                 | Returns a solution quickly, then keeps improving it                                             |
| Pruning                         | Delete nodes with f̂ ≥ c_best                                                                   |
| Homotopy class                  | Paths deformable into one another without crossing obstacles                                    |
| Cost–time curve                 | Median (IQR) of c_best vs. wall time across seeds                                               |

---

## Topic 2 — Biased sampling for narrow passages

### 2.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium–Hard | **10 / 12** | **2.35** | 3 | 2 | 2 | 3 | 2 | Fair |

- **Key risk:** the expansiveness theory is subtle, and the project can look "small". Make up for it with analytic hit-probability results and scaling exponents.
- **Easy to max out:** Experiments (controlled w and d sweeps).
- **Hard to max out:** Overview depth.
- **Video:** ★★★.
- **Bonus path:** CVAE learned sampler, bandit sampler selection.

### 2.2 Required outputs

**Minimum:**
- Implement uniform, Gaussian and bridge-test samplers in PRM (2D, 3D).
- Use passages of decreasing width w.
- Measure samples and collision checks to solution, and success rate vs. w.

| Kind | Output |
|---|---|
| Code | `core/env.py` (two chambers + corridor of width w and length d, 2D/3D, counters) · `algorithms/prm.py` (k-NN/radius, union-find with early stop, lazy edges) · `samplers/{uniform,gaussian,bridge,hybrid}.py` (+ optional obstacle-based, medial-axis) · `bounds/visgraph.py` · `analysis/hit_probability.py` |
| Tests | Union-find invariants; Gaussian sampler as σ → 0; bridge midpoint free and both endpoints in collision; distribution histograms concentrate near the boundary or passage |
| Metrics | Samples and collision checks to solution, time, success under a fixed budget, roadmap size, passage hit rate, path-length gap |
| Plots | Checks vs. w (log–log, median + IQR); success vs. w; analytic vs. empirical bridge-hit probability vs. σ; (σ, p) heat map; 2D vs. 3D; sample scatter plots |
| Analysis | (ε, α, β)-expansiveness bound; completeness of hybrid samplers (p > 0); cost-per-sample vs. hit-rate trade-off; analytic 2D bridge-hit formula |
| Video | Roadmap growth per sampler at the same w; sample density near the corridor |

### 2.3 Approach to solve

1. **Formulation.**
   - Feasibility in C_free is PSPACE-hard.
   - Uniform sampling hits the passage with probability ∝ w·d (2D) or w²·d (3D). That is the narrow-passage problem.
2. **Generator.** w ∈ {0.2, 0.1, 0.05, 0.02, 0.01, 0.005}·L, short and long d; seeded axis-aligned walls (exact checks); 3D tube.
3. **PRM core.**
   - k-NN (cKDTree, k = k_PRM·log n) or radius r_n.
   - Union-find with path compression; stop when find(s) = find(g).
   - The edge resolution δ is shared by all samplers. Count every check.
4. **Samplers.**
   - Uniform.
   - **Gaussian** (Boor 1999): keep the free one of a pair iff exactly one is free.
   - **Bridge test** (Hsu 2003): both endpoints in collision ⇒ test the midpoint.
   - **Hybrid** with uniform fraction p. Optional OBPRM / medial-axis.
5. **Theory.**
   - (a) Expansive C_free ⇒ P(failure) ≤ c·e^{−kn}. Narrow passages make β small.
   - (b) Mixing in p > 0 uniform keeps PC (density ≥ p/vol(X)).
   - (c) Expected checks per useful sample = checks per attempt / P(accept).
   - (d) k-NN costs O(n log n); union-find O(α(n)).
6. **Analytic bridge probability (2D).**
   - Infinite corridor of width w between half-planes: a 1D Gaussian integral over the perpendicular coordinate, as a function of σ.
   - Validate with ≥ 10⁶ Monte Carlo samples. The best σ is ≈ O(w).
7. **Experiments.**
   - 4 samplers × {2D, 3D} × 6 widths × ≥ 50 seeds (100 for the narrowest).
   - Fixed budget (e.g. 10⁵ checks); censored runs count as failures.
   - Kruskal–Wallis, then pairwise Mann–Whitney + Holm; Wilson CIs.
   - **Fit the slope of log(checks) vs. log(w)**: this scaling exponent is the key result.
8. **Ablation.** σ ∈ {0.5, 1, 2, 4}·w; p ∈ {0, 0.1, 0.3, 0.5}; k vs. radius; lazy vs. eager edges; δ.
9. **Bonus.** CVAE learned sampler (Ichter 2018, torch); UCB/EXP3 bandit choosing the sampler online (reward = component merge); compare against OMPL valid-state samplers.

**Split:**
- **A (leader):** PRM, union-find, expansiveness + completeness theory.
- **B:** biased samplers, analytic hit probability, Monte Carlo.
- **C (integrator):** environments, runner, statistics, 3D, scaling fits, extension, video.

### 2.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Kavraki et al., PRM, IEEE T-RA 12(4) 1996 | DOI 10.1109/70.508439 | Core |
| Paper | Hsu, Latombe, Motwani, Expansive configuration spaces, IJCGA 1999 | DOI 10.1142/S0218195999000285 | Main theory source |
| Paper | Hsu, Latombe, Kurniawati, Probabilistic foundations of PRM, IJRR 2006 | DOI 10.1177/0278364906067174 | Analysis section |
| Paper | Boor, Overmars, van der Stappen, Gaussian sampling, ICRA 1999 | DOI 10.1109/ROBOT.1999.772447 | Core |
| Paper | Hsu, Jiang, Reif, Sun, Bridge test, ICRA 2003 | DOI 10.1109/ROBOT.2003.1242285 | Core |
| Paper | Hsu, Sánchez-Ante, Sun, Hybrid PRM sampling, ICRA 2005 | DOI 10.1109/ROBOT.2005.1570712 | Adaptive mixture; bandit idea |
| Paper | Amato et al., OBPRM, WAFR 1998 | DOI 10.1201/9781439863886-19 | Optional sampler |
| Paper | Ichter, Harrison, Pavone, Learning sampling distributions, ICRA 2018 | https://arxiv.org/abs/1709.05448 | CVAE bonus |
| Survey | McMahon et al., ML + sampling-based planning, FnT Robotics 2022 | https://arxiv.org/abs/2211.08368 | Overview |
| Paper | PTOPP (passage-traversing optimal planning), 2025 | https://arxiv.org/abs/2506.23614 | Preprint; venue not verified |
| Library | OMPL valid-state samplers (Gaussian, BridgeTest, ObstacleBased) | https://ompl.kavrakilab.org/samplers.html | C++; Python 2.0 exposure not verified |
| Code (Py) | PythonRobotics ProbabilisticRoadMap | https://github.com/AtsushiSakai/PythonRobotics | Uniform PRM cross-check |
| Book | LaValle ch. 5; Choset et al., *Principles of Robot Motion* ch. 7 | https://lavalle.pl/planning/ | Classic proofs |

### 2.5 Terminology

| Term | Definition |
|---|---|
| Narrow passage | Small-volume region of C_free that is critical for connectivity |
| Expansiveness (ε, α, β) | Visibility sets have volume ≥ ε and every subset's β-lookout has volume ≥ α·its reach; measures how "open" C_free is |
| Visibility set V(q) | Free points reachable from q by a straight collision-free segment |
| β-lookout | Part of a set S that sees ≥ a β fraction of the space outside S |
| PRM | Multi-query planner: sample free configurations, connect nearby pairs |
| Local planner | Straight-line connector checked at resolution δ |
| Collision check | One point-validity query; the cost unit |
| Gaussian sampler | Keeps one sample of a pair straddling an obstacle boundary |
| Bridge test | Keeps the free midpoint of two colliding endpoints; favours narrow gaps |
| σ | Std of the pair offset; best value scales with passage width |
| Hybrid sampler | Mixture with uniform weight p > 0; keeps PC |
| OBPRM | Obstacle-based PRM: pushes samples onto C_obs boundaries |
| Medial-axis sampling | Biases samples toward the maximum-clearance skeleton |
| Union-find | Disjoint-set structure; amortised α(n) per operation |
| Hit probability | P(a sample lands inside the passage) |
| Acceptance rate | Fraction of attempts producing a kept free sample |
| Dispersion | Radius of the largest empty ball among the samples |
| Censored run | Hit the budget without a solution; counted as a failure |
| Scaling exponent | Slope of log(checks to solution) vs. log(w) |

---
## Topic 3 — Geometry-guided planning & Graphs of Convex Sets

### 3.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Hard | **2 / 12 (tie)** | **3.85** | 5 | 4 | 3 | 3 | 4 | Fair |

- **Verdict:** avoid in 6–8 weeks.
- **Key risks:**
  - MICP and convex relaxation theory.
  - **Drake 1.58 needs Python ≥ 3.12 and runs only on macOS 26+ arm64 or Ubuntu 24.04+.** No Windows, no Intel Macs, WSL2 not supported.
  - Licensed MISOCP solvers (Mosek/Gurobi, free for academics).
  - **Mitigation:** the pure-cvxpy route (`fastpathplanning`, `gcsopt`) runs everywhere.
- **Easy to max out:** Analysis (rich).
- **Hard to max out:** Implementation and tooling.
- **Video:** ★★★★.
- **Bonus path:** clique-cover regions, Bézier GCS.

### 3.2 Required outputs

**Minimum:**
- In 2D polygonal environments, implement (a) visibility graph + A\*, (b) convex/box decomposition + shortest path through convex sets (FPP, or GCS via Drake), and (c) PRM\*.
- Report path length, offline and online time, number of regions, and the optimality gap vs. (a).

| Kind | Output |
|---|---|
| Code | `core/polygons.py` (seeded, shapely) · `algorithms/visgraph.py` (naive O(n³) + Lee's O(n² log n) sweep) · `astar.py` · `decompose.py` (boxes / triangulation / IRIS) · `gcs.py` (MICP, relaxation, rounding; pydrake **or** cvxpy/gcsopt) · `fpp.py` · `prm_star.py` · `bench/runner.py` |
| Tests | Visibility graph = naive version; toy optimum = hand-computed; GCS points inside their sets; relaxation ≤ rounded ≤ MICP |
| Metrics | Path length, offline/online time, number of regions/edges, **gap vs. (a)**, **relaxation gap** (rounded − relaxed)/relaxed, MICP time, success rate |
| Plots | Region overlay + paths for (a)/(b)/(c); log–log offline time vs. n; Pareto curve of regions vs. gap; relaxation-tightness histogram |
| Analysis | Vertex-bending lemma; visibility-graph correctness + O(n² log n); GCS NP-hardness; MICP + perspective relaxation + lower-bound certificate; PRM\* AO |
| Video | Sweep building the visibility graph; regions; GCS path; PRM\* growth |

### 3.3 Approach to solve

1. **Formulation.**
   - The 2D Euclidean shortest path is polynomial (visibility graph); in 3D it is NP-hard (Canny–Reif).
   - GCS: each vertex has a convex set X_v and a point x_v, and edge cost is ‖x_u − x_v‖. Choosing a path while choosing points is a mixed-integer problem.
2. **Generator.** Random polygons with total vertex count n ∈ {20 … 500}, plus narrow-gap and maze families; seeded.
3. **(a) Exact baseline.**
   - Visibility graph (naive + Lee's rotational sweep), then A\* with a Euclidean heuristic.
   - Cross-check with `extremitypathfinder`.
4. **(b) Decomposition.**
   - Options: free axis-aligned boxes (greedy maximal rectangles); constrained triangulation merged into convex pieces (Hertel–Mehlhorn); optional IRIS/IrisNp via pydrake.
   - s and g get singleton sets.
5. **(b) Solve.**
   - **MICP** on small graphs (binary y_e, flow conservation, perspective constraints).
   - **Convex relaxation** + randomised rounding + `SolveConvexRestriction`, which gives an LB, a UB and the certified gap UB/LB − 1.
   - **FPP** for boxes (pure cvxpy/clarabel).
6. **(c) PRM\*.** k = k_PRM·log n. Run until it matches the GCS gap, then compare samples and time.
7. **Theory.**
   - Local shortening shows optimal paths bend only at obstacle vertices, so the visibility graph contains the optimum.
   - Rotational sweep complexity.
   - GCS is NP-hard (Marcucci SIAM 2024).
   - The relaxation contains the MICP's feasible set, so relaxed ≤ OPT ≤ rounded.
   - OPT_GCS ≥ OPT_visgraph, with equality only if the regions cover the optimal path.
8. **Experiments.**
   - 5 sizes × 3 families × 30 seeds; median/IQR.
   - Paired Wilcoxon of GCS vs. PRM\* length at equal online time.
   - Slope of log(offline time) vs. log(n).
9. **Ablation.** Number of regions (coarse → fine); box vs. triangle vs. IRIS regions; number of rounded paths ∈ {1, 5, 10, 20}; preprocessing on/off; MICP vs. relaxation.
10. **Bonus.** Bézier GCS with velocity limits (`GcsTrajectoryOptimization`); clique-cover regions (`IrisFromCliqueCover`); a 3D comparison where the visibility graph is no longer exact; `gcsopt`.

**Split:**
- **A (leader):** visibility graph, A\*, geometry proofs.
- **B:** decomposition, GCS, NP-hardness, certificate.
- **C (integrator):** generator, PRM\*, runner, statistics, Pareto study, Drake setup, video.

**Week 1 must-do:**
- Pin Python 3.12 and test Drake on every laptop.
- Keep the cvxpy-only path so the minimum requirement never depends on Drake.

### 3.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Marcucci et al., Motion planning around obstacles with convex optimization, *Science Robotics* 8(84) 2023 | https://arxiv.org/abs/2205.04422 | Main paper |
| Paper | Marcucci, Umenberger, Parrilo, Tedrake, Shortest Paths in GCS, SIAM J. Optim. 34(1) 2024 | https://arxiv.org/abs/2101.11565 | **Theory core**: NP-hardness, relaxation |
| Paper | Marcucci, Nobel, Tedrake, Boyd, FPP: safe boxes, T-RO 2024 | https://arxiv.org/abs/2305.01072 | Box-based fast path |
| Paper | Marcucci et al., Unified & scalable optimisation over GCS (2025) | https://arxiv.org/abs/2510.20184 | Backs `gcsopt` |
| Paper | Werner et al., Clique covers of visibility graphs, ICRA 2024 | https://arxiv.org/abs/2310.02875 | Region generation bonus |
| Paper | Werner et al., Faster convex-polytope growing, ISRR 2024 | https://arxiv.org/abs/2410.12649 | IrisNp2/IrisZo |
| Paper | GPU convex-set computation, RSS 2025 | https://arxiv.org/abs/2504.10783 | Recent |
| Paper | Deits & Tedrake, IRIS, WAFR 2014 | DOI 10.1007/978-3-319-16595-0_7 | Region growing |
| Paper | Lozano-Pérez & Wesley, CACM 1979 | DOI 10.1145/359156.359164 | Origin of the visibility graph |
| Library | Drake (`pip install drake` 1.58: `GraphOfConvexSets`, `GcsTrajectoryOptimization`, `IrisNp`) | https://drake.mit.edu/installation.html | Python ≥ 3.12; macOS 26+ arm64 / Ubuntu 24.04+ |
| Code (Py) | RobotLocomotion/gcs-science-robotics | https://github.com/RobotLocomotion/gcs-science-robotics | Official paper code (the mpetersen94/gcs fork is older) |
| Code (Py) | cvxgrp/fastpathplanning | https://github.com/cvxgrp/fastpathplanning | Pure cvxpy; cross-platform |
| Library | `gcsopt` 0.1.5 | https://github.com/TobiaMarcucci/gcsopt | cvxpy-based GCS; active |
| Library | `extremitypathfinder` 3.0 | https://github.com/jannikmi/extremitypathfinder | Exact 2D shortest-path cross-check (Python ≥ 3.12) |
| Library | cvxpy, shapely, networkx | https://www.cvxpy.org | See the Python-version note |
| Tutorial | Tedrake, *Robotic Manipulation*, motion-planning chapter (GCS) | https://manipulation.csail.mit.edu/trajectories.html | Free notes + notebooks |
| Tutorial | Tedrake, *Underactuated Robotics*, trajopt chapter | https://underactuated.mit.edu/trajopt.html | Free |
| Book | de Berg et al., *Computational Geometry*, ch. 15 | Springer 2008 | Visibility-graph sweep proof |

### 3.5 Terminology

| Term | Definition |
|---|---|
| Graph of Convex Sets (GCS) | Graph whose vertices carry convex sets + continuous points; edge costs are convex in the endpoints |
| SPP-GCS | Choose an s–g path and points in its sets jointly to minimise convex cost; NP-hard |
| MICP | Mixed-integer convex program (binary edge variables + convex constraints) |
| Perspective function | g̃(x, y) = y·g(x/y); couples binaries and continuous variables tightly |
| Convex relaxation | y_e ∈ [0,1] instead of {0,1}; its optimum is a lower bound |
| Rounding | Sample discrete paths from the relaxed flows, then solve each restriction |
| Convex restriction | Convex program over a fixed vertex sequence; gives a feasible upper bound |
| Optimality certificate | UB/LB − 1: provable suboptimality bound |
| Visibility graph | Nodes = obstacle vertices + s, g; edges join mutually visible pairs |
| Rotational sweep (Lee) | Angular sweep per vertex with an ordered edge set; O(n² log n) |
| Taut path | Cannot be locally shortened; bends only at reflex obstacle vertices |
| Convex decomposition | Partition or cover of free space by convex sets |
| IRIS | Iterative ellipsoid/hyperplane growth of large obstacle-free polytopes |
| Safe box | Axis-aligned obstacle-free box (FPP input) |
| H-polyhedron | Polytope {x : Ax ≤ b} |
| Clique cover | Cover the samples' visibility graph with cliques; each clique seeds a region |
| Bézier GCS | GCS over Bézier control points; convex-hull property keeps the curve inside the set |
| PRM\* | PRM with r_n ∝ (log n/n)^{1/d}; AO |
| Offline vs. online time | Decomposition/roadmap build vs. per-query solve |

---

## Topic 4 — Metaheuristics (ACO/GA/PSO) vs. heuristic search (A\*/Theta\*)

### 4.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium | **11 / 12** | **1.80** | 2 | 2 | 1 | 2 | 2 | Good |

- **Key risk:** a popular topic. Its value lies in the analysis: a fair-budget comparison, the NFL framing, the Theta\* counterexample.
- **Easy to max out:** Implementation, experiments.
- **Hard to max out:** Analysis beyond textbook level.
- **Video:** ★★★★.
- **Bonus path:** A\*-guided ACO, multi-objective paths, SPSO for 3D UAV paths.

### 4.2 Required outputs

**Minimum:**
- Implement A\* (8-connected, octile), Theta\* and ≥ 1 metaheuristic (ACO or GA) on MovingAI grids (≥ 2 map families).
- Report path length, optimality gap vs. A\*, runtime, and nodes or objective evaluations.
- Use ≥ 30 runs for metaheuristics.

| Kind | Output |
|---|---|
| Code | `core/grid.py` (MovingAI `.map`/`.scen` loader; 8-connected with **no corner cutting**; Bresenham/supercover LOS) · `algorithms/astar.py` · `theta_star.py` (+ Lazy Theta\*) · optional `jps.py` · `aco.py` (AS/ACS/MMAS, evaluation budget) · optional `ga.py`, `pso.py` · `bounds/anyangle_opt.py` · `bench/runner.py` |
| Tests | A\* length = `.scen` optimum (1e-4) on **100% of scenarios**; path validator (connectivity, corner rule, LOS); Theta\* ≤ A\* length; counterexample grid |
| Metrics | Length; gap vs. A\* and vs. the true any-angle optimum; runtime; expansions / objective evaluations; success; heading changes |
| Plots | Gap distribution per family and bucket; convergence (best-so-far vs. evaluations); α/β/ρ heat maps; runtime vs. length; expansions bars |
| Analysis | A\* optimality (admissible) and single expansion (consistent); octile admissibility; Theta\* not optimal (counterexample); ACO convergence in value; NFL; complexity |
| Video | Expansion animations (A\* vs. JPS vs. Theta\*); pheromone heat map evolving; GA population paths |

### 4.3 Approach to solve

1. **Formulation.**
   - Grid shortest path is in P: A\*/Dijkstra run in O(|E| log |V|). Any-angle paths are a relaxation with a shorter optimum.
   - Use **No Free Lunch** to frame why metaheuristics lose against problem-specific structure here.
2. **Data.** ≥ 2 MovingAI families (mazes, rooms, a game family). Sample scenarios stratified by bucket. `.scen` optima assume √2 diagonals and no corner cutting.
3. **A\*.**
   - Octile h = Δmax + (√2−1)·Δmin; closed set; lazy heap deletion. Validate on all scenarios.
   - Optional JPS: same lengths, far fewer expansions.
4. **Theta\*.**
   - If LOS(parent(s), s′) holds, connect s′ to the grandparent. Lazy Theta\* cuts the number of LOS checks.
   - Compute the true any-angle optimum from the visibility graph over cell corners (small maps), and build an explicit counterexample.
5. **ACO.**
   - P(j) ∝ τ^α·η^β with η = 1/(h(j)+ε). Tabu list + backtracking or a step cap; remove loops.
   - Evaporation ρ, deposit Q/L, elitist or **MMAS** bounds.
   - Budget = objective evaluations **and** a wall-time cap.
   - **GA variant:** waypoint chromosome + LOS repair; crossover at shared cells; fitness = length + penalty.
6. **Theory.**
   - A\* optimality (Hart–Nilsson–Raphael). Consistency ⇒ f is non-decreasing ⇒ each node is expanded once.
   - Theta\* LOS costs O(L) per relaxation.
   - ACO costs O(m·L·Δ) per iteration.
   - Stützle–Dorigo: with τ_min > 0, P(optimum found at least once) → 1. This says nothing about speed.
7. **Fair-comparison experiments.**
   - Deterministic planners: 1 run per scenario.
   - Metaheuristics: ≥ 30 seeds, a matched evaluation budget (e.g. 10⁴) and a wall-time cap = k × the A\* time.
   - Wilcoxon signed-rank (paired by scenario); Friedman + Nemenyi for > 2 methods; Holm; effect size r.
8. **Ablation.**
   - α ∈ {0.5, 1, 2}; β ∈ {0, 1, 2, 5} (β = 0 removes the heuristic); ρ ∈ {0.02, 0.1, 0.5}; ants ∈ {10, 30, 100}.
   - AS vs. elitist vs. MMAS. GA population, mutation, repair on/off. A\* tie-breaking.
9. **Profiling.** cProfile/py-spy; numba for the LOS and ant-step kernels; log–log runtime vs. map size.
10. **Bonus.**
    - A\*-guided ACO: seed pheromone on the A\* path, or use h\* from a reverse Dijkstra as η. Shows how much of ACO's success comes from the heuristic.
    - Multi-objective paths (length + turns + clearance) vs. weighted A\*.
    - SPSO for 3D UAV paths (port the MATLAB code).

**Split:**
- **A (leader):** A\*, JPS, optimality proofs.
- **B:** loader, LOS, Theta\*/Lazy Theta\*, any-angle optimum, counterexample.
- **C (integrator):** ACO/GA, runner, statistics, convergence and sensitivity plots, NFL discussion, video.

### 4.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Hart, Nilsson, Raphael, A\*, IEEE TSSC 1968 | DOI 10.1109/TSSC.1968.300136 | Core |
| Paper | Daniel, Nash, Koenig, Felner, Theta\*, JAIR 39 (2010) | https://arxiv.org/abs/1401.3843 | Core |
| Paper | Nash, Koenig, Tovey, Lazy Theta\*, AAAI 2010 | DOI 10.1609/aaai.v24i1.7566 | Fewer LOS checks |
| Paper | Harabor et al., Anya: optimal any-angle pathfinding, JAIR 2016 | DOI 10.1613/jair.5007 | True any-angle optimum |
| Paper | Uras & Koenig, Empirical comparison of any-angle algorithms, SoCS 2015 | DOI 10.1609/socs.v6i1.18382 | Comparison methodology |
| Paper | Harabor & Grastien, JPS, AAAI 2011 | DOI 10.1609/aaai.v25i1.7994 | Optional |
| Paper | Dorigo & Gambardella, Ant Colony System, IEEE TEC 1997 | DOI 10.1109/4235.585892 | ACO core |
| Paper | Stützle & Hoos, MAX–MIN Ant System, FGCS 2000 | DOI 10.1016/S0167-739X(00)00043-1 | MMAS |
| Paper | Stützle & Dorigo, Convergence proof for ACO, IEEE TEC 2002 | DOI 10.1109/TEVC.2002.802444 | Theory |
| Paper | Wolpert & Macready, No Free Lunch, IEEE TEC 1997 | DOI 10.1109/4235.585893 | Framing |
| Paper | Phung & Ha, SPSO for UAV paths, Appl. Soft Comput. 2021 | https://arxiv.org/abs/2104.10033 | Bonus; code is **MATLAB** (duongpm/SPSO) |
| Benchmark | MovingAI grids + file formats | https://movingai.com/benchmarks/grids.html · https://movingai.com/benchmarks/formats.html | Cite Sturtevant, IEEE TCIAIG 2012 |
| Code (Py) | PythonRobotics (AStar, ThetaStar, PSO) | https://github.com/AtsushiSakai/PythonRobotics | Cross-check |
| Code (Py) | python-motion-planning 2.1 | https://github.com/ai-winter/python_motion_planning | JPS, Theta\*, Lazy Theta\*; ACO/PSO only in tag v1.1.1 |
| Code (Py) | python-pathfinding (`pathfinding`) | https://github.com/brean/python-pathfinding | A\*/IDA\*; no Theta\* |
| Library | `mealpy` / `pygad` / `deap` | https://pypi.org/project/mealpy/ | Cross-check only; avoid stale `pyswarms` |
| Book | Dorigo & Stützle, *Ant Colony Optimization* (MIT Press 2004); Russell & Norvig ch. 3 | — | Proofs |

### 4.5 Terminology

| Term | Definition |
|---|---|
| 8-connected grid | 8 neighbours; straight moves cost 1, diagonals √2 |
| Corner cutting | Diagonal move past a blocked orthogonal neighbour; **forbidden** by MovingAI optima |
| Octile distance | max(Δx,Δy) + (√2−1)·min(Δx,Δy) |
| Admissible heuristic | h(n) ≤ h\*(n); guarantees A\* is optimal |
| Consistent heuristic | h(n) ≤ c(n,n′) + h(n′); each node expanded at most once |
| Node expansion | Pop from OPEN and generate successors; the effort metric |
| Tie-breaking | Rule for equal f (prefer larger g); changes expansions a lot |
| Any-angle path | Segments join any mutually visible points, not only neighbours |
| Line of sight (LOS) | Segment crossing no blocked cell (Bresenham/supercover) |
| Theta\* | A\* variant connecting to the grandparent when LOS holds; not optimal |
| Lazy Theta\* | Defers LOS checks until expansion |
| JPS | Jump Point Search: symmetry pruning on uniform-cost grids; optimal |
| Pheromone τ | Learned edge desirability (deposit + evaporation) |
| Heuristic visibility η | Static desirability (e.g. 1/distance-to-goal), weighted by β |
| Evaporation ρ | Fraction of pheromone removed per iteration |
| MMAS | ACO with pheromone clamped to [τ_min, τ_max] |
| Convergence in value | P(optimum found at least once) → 1 |
| Objective evaluation | One complete candidate path scored; the fair budget unit |
| No Free Lunch | Averaged over all problems, all black-box optimisers are equal |
| Optimality gap | (L_alg − L\*)/L\* |

---

# GROUP B — Coverage path planning (Topics 5–8)

## Topic 5 — Boustrophedon decomposition & CCPP as a GTSP

### 5.1 Ranking

| PDF level | Rank (1 = hardest) | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium–Hard | **6 / 12** | **3.10** | 3 | 4 | 3 | 2 | 3 | Good |

- **Key risk:** decomposing polygons with holes (degenerate vertices, events at the same x). There is still **no pure-Python polygon BCD that handles holes**. Fields2Cover (C++ with Python bindings, built from source) and TrajGenPy (CGAL, Linux x86_64 wheels only) can be used to cross-check.
- **Easy to max out:** Analysis (GTSP reduction, calipers).
- **Hard to max out:** Implementation (geometry).
- **Video:** ★★★★.
- **Bonus path:** your own GTSP metaheuristic, cell merging, real field polygons.

### 5.2 Required outputs

**Minimum (from the brief):**
- Implement boustrophedon decomposition for polygons with holes.
- Order the cells by (a) TSP (greedy + 2-opt) and (b) GTSP with a per-cell sweep direction.
- Report coverage, length, turns, overlap and computation time.

| Kind | Output |
|---|---|
| Code | `core/polygen.py` (seeded polygons with holes) · `algorithms/bcd.py` (sweep line, IN/OUT/middle events) · `algorithms/sweep.py` (zig-zag lanes, turns, rotating calipers) · `algorithms/tsp_order.py` · `algorithms/gtsp.py` (Noon–Bean → ATSP → `elkai`, plus your own GA/LNS) · `bounds/ilp_gtsp.py` · `core/metrics.py` |
| Tests | ∪cells = polygon (`symmetric_difference.area < ε`); pairwise intersection areas ≈ 0; #cells ≤ #critical events + 1; calipers = brute-force angle sweep on rectangles |
| Metrics | Coverage % (lane-buffer union / area), path length, turns, overlap %, time per stage |
| Plots | Cell figures + direction arrows; TSP-vs-GTSP box plots; log–log time vs. n; gap vs. ILP; ablation heat-map |
| Analysis | Cells partition the free space; zig-zag fully covers a cell; minimum width at an edge–vertex antipodal pair; GTSP is NP-hard; Noon–Bean preserves optimality; complexities |
| Video | A: decomposition animation · B: sweeps + calipers · C: GTSP ordering + results |

### 5.3 Approach to solve

1. **Formulation.**
   - Polygon with holes P, n vertices, lane width w, start s. Cost = travel length + turn penalty.
   - Cell ordering is an **E-GTSP**. Each cluster is a cell; each node is a (cell, direction, start corner, end corner) tuple.
   - Edge costs are transitions between lanes, using geodesic distance inside P.
2. **Instances.**
   - Seeded generator: star-shaped outer boundary, k ∈ {0, 1, 3, 5} holes, n ∈ {20 … 400}.
   - Tuning/reporting split. Optionally real field polygons.
3. **BCD.**
   - Sort vertices by x to form the event queue.
   - Classify events as IN (split), OUT (merge) or middle (extend). Keep an active edge list sorted by y at the sweep x.
   - Cost O(n log n). Rotate by a tiny random angle so no two vertices share an x.
4. **Baseline.** One global sweep direction, cells ordered greedily + 2-opt.
5. **Per-cell optimisation.**
   - Candidate directions: the minimum-width direction from rotating calipers (O(h)) plus the cell's edge angles.
   - 4 start/end corner combinations per direction. Turns per cell ≈ ⌈width/w⌉ − 1.
6. **GTSP solvers.**
   - (i) Noon–Bean → ATSP, solved with `elkai`, which accepts asymmetric matrices.
   - (ii) Your own GA or GLNS-style LNS.
   - (iii) ILP bound on ≤ 8 cells with `pulp`, using MTZ.
7. **Theory.**
   - GTSP generalises TSP, so it is NP-hard.
   - Noon–Bean correctness: zero-cost cycles inside each cluster plus a big-M offset.
   - BCD partition correctness by a sweep invariant; #cells = O(n).
   - Calipers: the minimum width has one side flush with a hull edge (Toussaint 1983).
   - 2-opt is O(k²) per pass. BCD gives fewer cells than trapezoidal decomposition.
8. **Experiments.**
   - Sweep n, number of holes and w, with ≥ 30 seeds each.
   - Paired Wilcoxon test (TSP vs. GTSP) with effect sizes; gap to ILP.
   - Try to reproduce Bähnemann's ≈ 14% path-cost reduction (320 maps).
9. **Ablation.**
   - Number of candidate directions (1/2/4/all edges); 2 vs. 4 corners.
   - Euclidean vs. geodesic transitions.
   - Solver: Noon–Bean + LKH vs. GA vs. LNS. Turn-penalty weight.
10. **Bonus.** Merge adjacent cells to cut turns; cross-check against Fields2Cover `BoustrophedonDecomp`; real OSM farm polygons.

**Split:**
- **A (leader):** BCD + validity proofs.
- **B:** sweeps, calipers, metrics.
- **C (integrator):** GTSP, Noon–Bean, ILP, runner, statistics.

### 5.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Choset, Boustrophedon cellular decomposition, *Auton. Robots* 9 (2000) | https://doi.org/10.1023/A:1008958800904 | Defines critical points |
| Paper | Bähnemann et al., Revisiting boustrophedon CPP as a GTSP, FSR 2019 | https://arxiv.org/abs/1907.09224 | Main paper; 14% gain, 320 maps |
| Paper | Noon & Bean, GTSP transformation, *INFOR* 31 (1993) | https://doi.org/10.1080/03155986.1993.11732212 | GTSP → ATSP |
| Paper | Huang, Optimal line-sweep decompositions, ICRA 2001 | https://doi.org/10.1109/ROBOT.2001.932525 | Minimum-altitude (turn) criterion |
| Paper | Gutin & Karapetyan, memetic GTSP, *Natural Computing* 9 | https://doi.org/10.1007/s11047-009-9111-6 | The solver used by the ETH code |
| Paper | Smith & Imeson, GLNS, *Comput. & OR* 87 (2017) | https://doi.org/10.1016/j.cor.2017.05.010 | Model for your LNS |
| Paper | Helsgaun, GLKH for E-GTSP, *Math. Prog. Comp.* 7 (2015) | https://doi.org/10.1007/s12532-015-0080-8 | LKH for GTSP |
| Survey | Galceran & Carreras, CPP survey, *RAS* 61 (2013) | https://doi.org/10.1016/j.robot.2013.09.004 | Overview section |
| Survey | Choset, Coverage for robotics, *AMAI* 31 (2001) | https://doi.org/10.1023/A:1016639210559 | Classic survey |
| Survey | CPP: Classical Foundations, Recent Advances (2026) | https://arxiv.org/abs/2607.10649 | Recent survey |
| Code (C++) | ethz-asl/polygon_coverage_planning | https://github.com/ethz-asl/polygon_coverage_planning | ROS Noetic, GPL-3; handles holes; reference only |
| Code (C++/Py) | Fields2Cover | https://github.com/Fields2Cover/Fields2Cover | BSD-3, active; `BoustrophedonDecomp`; built from source |
| Code (Py) | TrajGenPy | https://github.com/kasperg3/trajgenpy | CGAL wrapper; Linux x86_64 wheels only |
| Code (Py) | samialperen/boustrophedon_cellular_decomposition | https://github.com/samialperen/boustrophedon_cellular_decomposition | Raster (grid) BCD only |
| Code (Julia) | GLNS.jl | https://github.com/stephenlsmith/GLNS.jl | Reference GTSP solver |
| Reference | MathWorks `polygonDecomposition` | https://www.mathworks.com/help/nav/ref/polygondecomposition.html | Example with holes |
| Library | shapely, networkx, elkai, pulp, ortools | PyPI | See the Python-version note in the header |

### 5.5 Terminology

| Term | Definition |
|---|---|
| CCPP | Complete coverage path planning: the tool footprint must cover the whole free space |
| Boustrophedon | Back-and-forth ("ox-turning") lane pattern |
| Critical point | Vertex where the connectivity of the sweep-line slice changes |
| IN / OUT event | Critical point that splits (opens) or merges (closes) cells |
| Cell | Monotone region between consecutive critical events, covered by simple lanes |
| Reeb / adjacency graph | Nodes = cells, edges = cells sharing a boundary |
| Trapezoidal decomposition | Splits at every vertex; BCD merges these trapezoids into fewer cells |
| Lane width w | Spacing between sweep lines, ≤ sensor footprint |
| Polygon width | Minimum distance between two parallel supporting lines |
| Rotating calipers | O(n) scan of antipodal pairs on a convex hull |
| Altitude | Extent perpendicular to the sweep; drives the number of turns |
| GTSP / E-GTSP | Tour visiting (exactly) one node per cluster at minimum cost |
| Cluster | Set of alternative realisations of one cell (direction × corners) |
| Noon–Bean transform | Polynomial GTSP → ATSP reduction using intra-cluster cycles + big-M |
| ATSP | Asymmetric TSP: c(i,j) ≠ c(j,i) |
| 2-opt | Reverse a sub-tour to remove crossing edges; O(k²) per pass |
| MTZ constraints | Miller–Tucker–Zemlin subtour elimination for ILP |
| Overlap % | Area covered more than once / total area |
| Geodesic transition | Shortest obstacle-avoiding path between lane endpoints |

---

## Topic 6 — Grid-based CCPP: STC, Wavefront, BA\* & turn reduction

### 6.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium | **12 / 12 (easiest)** | **1.65** | 2 | 2 | 1 | 1 | 2 | **Excellent** |

- **Verdict:** lowest risk. It needs the turn-minimising extension to stand out, because it is a popular topic.
- **Easy to max out:** Experiments, reproducibility, video.
- **Hard to max out:** Overview (the critical comparison).
- **Video:** ★★★★★.
- **Bonus path:** turn-minimising spanning tree (TMSTC\* idea) + König/ILP bounds.

### 6.2 Required outputs

**Minimum:**
- Implement STC, Wavefront and BA\* on ≥ 2 map types (rooms, mazes) at several resolutions.
- Report coverage, length, turns, overlap and runtime.

| Kind | Output |
|---|---|
| Code | `core/grid.py` (MovingAI loader, downsampling by any-occupied or majority rule) · `core/metrics.py`, `core/validator.py` (4-connected, never enters obstacles) · `algorithms/stc.py` (full + Spiral-STC, partial coarse cells) · `algorithms/wavefront.py` · `algorithms/bastar.py` · `algorithms/tm_stc.py` (extension) · `bounds/konig.py`, `bounds/ilp.py` |
| Metrics | Coverage %, length, turns (90° = 1, 180° = 2), overlap %, runtime, peak memory (`tracemalloc`) |
| Plots | Box plots per map family × resolution; log–log runtime vs. N with slope fit; gap-to-bound bars; turns STC vs. TM-STC; side-by-side mp4 |
| Analysis | STC visits each fine cell exactly once (free coarse cells); bound on cells missed because of partial coarse cells; Wavefront/BA\* completeness on connected grids; milling NP-hardness; König turn bound |
| Video | A: STC + extension · B: Wavefront + bounds · C: BA\* + results |

### 6.3 Approach to solve

1. **Formulation.**
   - Occupancy grid with N free cells and a start s. Find a 4-connected walk visiting every free cell.
   - Objectives: length (≥ N − 1) and turns.
   - Milling with turn cost is NP-hard (Arkin–Fekete–Mitchell 2000).
2. **Maps.**
   - MovingAI "rooms" and "mazes", downsampled to 32², 64² and 128², plus seeded random grids.
   - 70/30 tuning/reporting split.
3. **Baselines.**
   - Grid sweep (PythonRobotics style).
   - **Wavefront:** BFS distance transform from the goal, then greedy descent to the unvisited neighbour with the highest value, with a fixed tie-break.
4. **STC.** 2×2 coarse cells; spanning tree by DFS (Spiral-STC) or Prim; circumnavigate with the tree on the right.
5. **BA\*.**
   - Boustrophedon motion with priority N–S–E–W.
   - Keep a list of backtracking points. At a dead end, A\* (+ smoothing) to the best one; repeat.
6. **Theory.**
   - STC exactness: each coarse edge is traversed twice, so each subcell is visited once, length 4M.
   - Cells missed ≤ 3 × the number of partial coarse cells.
   - Wavefront completeness: always moves to an unvisited cell or backtracks along the distance field.
   - BA\* completeness: the backtracking list strictly shrinks on a finite grid.
   - Complexity: STC O(N); Wavefront O(N) + walk; BA\* O(B·N log N).
7. **Lower bounds.**
   - Length ≥ N − 1.
   - Turns: build the bipartite graph of maximal row segments × column segments. The minimum vertex cover (König, via `networkx` matching) gives the minimum number of segments, and turns ≥ segments − 1.
   - ILP on ≤ 8×8 grids.
8. **Experiments.**
   - ≥ 2 families × ≥ 3 resolutions × ≥ 30 seeds (random start + tie-break).
   - Median + IQR; paired Wilcoxon + Holm. The expected log–log slope is ≈ 1.
9. **Ablation.**
   - Tree type: DFS / BFS / Prim with random weights / Kruskal.
   - Wavefront tie-break. BA\* backtrack selection: Euclidean vs. A\* cost vs. coverage gain.
   - Partial-cell rule.
10. **Extension (strongly recommended).**
    - Turn-minimising STC: edge weights favour collinear continuation (TMSTC\* idea; that paper is multi-robot, so use only its tree idea), or a GA / local search over spanning trees.
    - Compare against plain STC, the König bound and the ILP.

**Split:**
- **A (leader):** STC + TM-STC.
- **B:** Wavefront, NP-hardness, bounds.
- **C (integrator):** BA\*, runner, statistics.

### 6.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Gabriely & Rimon, STC, *AMAI* 31 (2001) | https://doi.org/10.1023/A:1016610507833 | Core |
| Paper | Gabriely & Rimon, Spiral-STC, ICRA 2002 | https://doi.org/10.1109/ROBOT.2002.1013479 | Online variant |
| Paper | Viet et al., BA\*, *Appl. Intell.* 39 (2013) | https://doi.org/10.1007/s10489-012-0406-4 | Core |
| Paper | Zelinsky et al., distance-transform coverage, ICAR 1993 | — | Wavefront origin (no DOI; not verified) |
| Paper | Arkin, Fekete, Mitchell, Lawn mowing & milling, *CGTA* 17 (2000) | https://doi.org/10.1016/S0925-7721(00)00015-8 | NP-hardness |
| Paper | Lu et al., TMSTC\*, RA-L 2023 | https://arxiv.org/abs/2212.02231 | Turn minimisation (multi-robot) |
| Paper | Vandermeulen, Groß, Kolling, Turn-minimizing multirobot coverage, ICRA 2019 | https://doi.org/10.1109/ICRA.2019.8794002 | Segment / rank-partition idea |
| Paper | Bochkarev & Smith, Minimizing turns in CPP, CASE 2016 | https://doi.org/10.1109/COASE.2016.7743548 | Turn bound |
| Survey | Galceran & Carreras 2013; Tan et al., *IEEE Access* 9 (2021) | https://doi.org/10.1109/ACCESS.2021.3108177 | Overview |
| Code (Py) | PythonRobotics coverage (GridSweep, SpiralSTC, Wavefront) | https://atsushisakai.github.io/PythonRobotics/modules/5_path_planning/coverage_path/coverage_path.html | MIT, active; cross-check |
| Code (Py) | 18alantom/CoveragePathPlanning | https://github.com/18alantom/CoveragePathPlanning | STC/DARP/BCD/wavefront notebooks; no licence |
| Code (Py) | jimazeyu/spanning_tree_coverage | https://github.com/jimazeyu/spanning_tree_coverage | Small STC GUI |
| Code (C++) | nobleo/full_coverage_path_planner | https://github.com/nobleo/full_coverage_path_planner | ROS Spiral-STC |
| Code (C++) | CourierLo/TMSTC-Star | https://github.com/CourierLo/TMSTC-Star | Extension reference |
| Benchmark | MovingAI grids (rooms, mazes) | https://movingai.com/benchmarks/grids.html | Downsample |
| Library | numpy, scipy.ndimage, networkx, pulp | PyPI | See the version note |

### 6.5 Terminology

| Term | Definition |
|---|---|
| Occupancy grid | Binary raster of free and occupied cells |
| Coarse cell (mega-cell) | 2×2 block of fine cells used by STC |
| Partially occupied coarse cell | Coarse cell with 1–3 blocked subcells; plain STC drops it |
| Spanning tree | Acyclic subgraph connecting all free coarse cells |
| Circumnavigation | Walking around the tree on one side, visiting each subcell once |
| Spiral-STC | Online STC that grows the tree by DFS with a local sensor |
| Wavefront / distance transform | BFS distance from the goal to every free cell |
| Wavefront descent | Move to the unvisited neighbour with the highest distance value |
| Boustrophedon motion | Zig-zag along one axis until blocked |
| Backtracking point | Covered cell next to uncovered free cells, where a new sweep can start |
| Critical point (BA\*) | Position where no sweeping direction is free |
| Milling | Covering with a cutter confined to the region; NP-hard |
| Turn | Heading change: 90° = 1, 180° = 2 |
| Overlap ratio | Revisits / free cells |
| Maximal segment | Longest axis-parallel run of free cells |
| König's theorem | Bipartite graphs: maximum matching = minimum vertex cover |
| Optimality gap | (cost − LB) / LB |

---

## Topic 7 — 3D coverage / inspection: viewpoints + set cover + TSP

### 7.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Hard | **5 / 12** | **3.45** | 3 | 4 | 3 | 3 | 4 | Good |

- **Verdict:** 🥈 the most doable "Hard" topic.
- **Key risk:** 3D visibility and ray-casting speed. Install `embreex` or use Open3D `RaycastingScene`. Cross-check against trimesh's non-Embree backend (known Embree bug after `apply_scale`). The reference code is old C++/ROS.
- **Easy to max out:** Analysis (set cover H(n), TSP approximations).
- **Hard to max out:** Implementation (3D).
- **Video:** ★★★★★.
- **Bonus path:** joint GA/ACO over viewpoint subsets, Bircher-style resampling, FC-Planner idea.

### 7.2 Required outputs

**Minimum:**
- Use a small mesh or voxel model + a camera with a field of view, and random candidate viewpoints.
- Solve set cover by greedy and by ILP.
- Build the tour by nearest neighbour + 2-opt and by LKH.
- Report coverage, number of viewpoints, tour length and time.

| Kind | Output |
|---|---|
| Code | `core/mesh.py` (load, sample faces or Poisson points) · `core/camera.py` (range, FOV cone, incidence) · `core/visibility.py` (sparse boolean matrix, batched rays) · `algorithms/sampler.py` · `algorithms/setcover.py` (lazy-heap greedy + ILP) · `algorithms/tour.py` (NN + 2-opt, `networkx` Christofides, `elkai`) · `algorithms/joint.py` (bonus) |
| Tests | Cube with a known number of visible faces; occluder test |
| Metrics | Coverage % (area-weighted), number of viewpoints + greedy/ILP ratio, tour length, runtime per stage |
| Plots | Coverage heat-map on the mesh; scaling vs. number of candidates; tour-comparison bars; incidence ablation; `open3d` fly-through mp4 |
| Analysis | Greedy set cover ≤ H(n); double-tree ≤ 2, Christofides ≤ 1.5; 2-opt cost per pass; example showing the two-stage approach is suboptimal |
| Video | A: 3D visibility · B: set cover + proofs · C: tours + results |

### 7.3 Approach to solve

1. **Formulation.**
   - Surface elements U (|U| = n), candidate viewpoints V, visibility sets S_v ⊆ U.
   - Pick C ⊆ V covering U (set cover, NP-hard), then the shortest tour through C (metric TSP, NP-hard).
   - The joint problem is TSPN / covering salesman.
2. **Models.** Primitives from `trimesh.creation` (box, cylinder, L-bracket "bridge"), then the Stanford Bunny/Dragon.
3. **Camera model.** Element f is visible from (p, d) if all of these hold:
   - d_min ≤ ‖c_f − p‖ ≤ d_max;
   - angle(d, c_f − p) ≤ FOV/2;
   - incidence angle(n_f, p − c_f) ≤ θ_max;
   - the first ray hit from p is f itself (occlusion).
4. **Candidates.**
   - p = c_f + δ·n_f, looking at −n_f.
   - Reject points inside the mesh or within the safety radius.
   - ≥ 30 seeded candidate sets.
5. **Set cover.**
   - Lazy-heap greedy baseline.
   - ILP: min Σx_v subject to Σ_{v ∋ u} x_v ≥ 1 (`pulp`/HiGHS or CP-SAT), plus the LP-relaxation bound.
6. **Tour.**
   - Euclidean distance if the segment is collision-free, otherwise A\* on `mesh.voxelized`.
   - Compare NN + 2-opt vs. Christofides vs. LKH (`elkai`).
7. **Theory.**
   - Chvátal's H(n) proof by pricing; ln n hardness (Feige 1998, cite only).
   - Double-tree factor 2; Christofides 1.5 (the odd-vertex matching costs ≤ OPT/2).
   - 2-opt O(k²) per pass.
   - Visibility cost: O(|V|·n·ray cost), with O(log F) per ray using a BVH.
8. **Experiments.**
   - Sweep candidates (100–2,000), θ_max and sampling density, with ≥ 30 seeds.
   - Greedy vs. ILP: Wilcoxon. Tour methods: Friedman + Nemenyi.
9. **Ablation.**
   - Occlusion on/off.
   - Incidence threshold.
   - Euclidean vs. collision-aware distances.
   - 95% vs. 100% coverage (partial set cover).
10. **Bonus.**
    - Joint objective solved by GA, or Bircher-style iterative resampling.
    - Quantify the two-stage gap. Optionally reproduce the FC-Planner skeleton idea on a simple shape.

**Split:**
- **A (leader):** mesh, camera, visibility, 3D demo.
- **B:** set cover, proofs, joint bonus.
- **C (integrator):** tours, runner, statistics.

### 7.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Bircher et al., 3D coverage via viewpoint resampling, *Auton. Robots* 40 (2016) | https://doi.org/10.1007/s10514-015-9517-1 | Main paper |
| Paper | Englot & Hover, 3D coverage for underwater inspection, *IJRR* 2013 | https://doi.org/10.1177/0278364913490046 | Canonical "set cover → TSP" pipeline |
| Paper | Feng et al., FC-Planner, ICRA 2024 | https://arxiv.org/abs/2309.13882 | Skeleton-guided; input is a point cloud |
| Paper | Cao et al., Hierarchical 3D CPP, ICRA 2020 | https://doi.org/10.1109/ICRA40945.2020.9196575 | Related work |
| Paper | Jing et al., Path-primitive sampling for inspection, IROS 2019 | https://doi.org/10.1109/IROS40897.2019.8967969 | Related work |
| Paper | Fu et al., IRIS asymptotically-optimal inspection, RSS 2019 / IJRR 2023 | https://doi.org/10.15607/RSS.2019.XV.057 | Related work |
| Paper | Chvátal, Greedy set cover, *Math. OR* 4(3) (1979) | https://doi.org/10.1287/moor.4.3.233 | H(n) proof |
| Theory | Christofides 1976 (CMU report 388); Vazirani ch. 2–3; CLRS ch. 35 | — | Approximation proofs |
| Code (C++) | ethz-asl/StructuralInspectionPlanner | https://github.com/ethz-asl/StructuralInspectionPlanner | ROS Indigo, 2015, unmaintained; check meshes |
| Code (C++) | HKUST-Aerial-Robotics/FC-Planner | https://github.com/HKUST-Aerial-Robotics/FC-Planner | GPL-3, active; bundles LKH |
| Benchmark | Stanford 3D Scanning Repository | https://graphics.stanford.edu/data/3Dscanrep/ | Bunny, Dragon |
| Benchmark | Open3D datasets (`o3d.data.BunnyMesh`, …) | Open3D docs | (not verified) |
| Library | trimesh 5.2 + embreex 4.4, open3d 0.20 (`RaycastingScene`), pyvista | PyPI | Ray casting, rendering |
| Library | pulp / highspy / ortools, networkx (Christofides), elkai (LKH) | PyPI | ILP, TSP |
| Survey | Viewpoint selection survey, *Entropy* 20(5):370 (2018) | https://doi.org/10.3390/e20050370 | Author not checked |

### 7.5 Terminology

| Term | Definition |
|---|---|
| Inspection planning | Path whose sensor views cover a known structure's surface |
| Surface element | Face or sampled point that must be seen |
| Viewpoint | Camera pose (position + orientation) |
| Visibility matrix | A[v,u] = 1 if viewpoint v sees element u |
| Frustum / FOV | Cone or pyramid of directions the camera images |
| Incidence angle | Angle between the surface normal and the viewing ray; bounded for image quality |
| Occlusion | Line of sight blocked by another surface; detected by ray casting |
| BVH | Bounding-volume hierarchy; O(log F) ray–mesh queries |
| Set cover | Minimum number of sets whose union is U; NP-hard |
| Harmonic number H(n) | Σ 1/i ≤ ln n + 1; the greedy set cover factor |
| LP relaxation | x_v ∈ [0,1]; lower bound for the ILP |
| Metric TSP | TSP whose costs satisfy the triangle inequality |
| Christofides | MST + minimum perfect matching on odd-degree vertices + shortcut; ≤ 1.5·OPT |
| Double-tree | MST walk with shortcuts; ≤ 2·OPT |
| LKH | Lin–Kernighan–Helsgaun k-opt TSP heuristic |
| TSPN | TSP with neighbourhoods: visit one point in each region |
| Two-stage decomposition | Cover first, then tour; generally suboptimal for the joint objective |
| Viewpoint resampling | Re-optimise viewpoints given the tour order (Bircher) |
| Partial set cover | Cover a fraction ≥ α of the elements |

---

## Topic 8 — Online CCPP in unknown environments

### 8.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Hard | **2 / 12 (tie)** | **3.85** | 4 | 4 | 4 | 3 | 4 | Good |

- **Verdict:** avoid in 6–8 weeks with Python.
- **Key risk:** you write your own simulator, and there is **no public ε\* code**. The one GitHub repo is an empty skeleton; the only sources are the paper, the preprint, the slides and patent US 11243540. Competitive analysis is subtle.
- **Easy to max out:** Video.
- **Hard to max out:** Analysis (competitive ratio) and implementation.
- **Video:** ★★★★★.
- **Bonus path:** simplified C\*, ε\*+ energy constraint, an RL (PPO) agent.

### 8.2 Required outputs

**Minimum:**
- Simulate a grid with a sensor of radius r.
- Implement online boustrophedon + backtracking and ε\* (simplified).
- Run on ≥ 20 random maps.
- Report coverage over time, length, overlap, turns and time per step.

| Kind | Output |
|---|---|
| Code | `sim/world.py` (hidden ground truth) · `sim/belief.py` (unknown/free/obstacle/covered) · `sim/sensor.py` (disc radius r, optional Bresenham line of sight) · `sim/logger.py` · `algorithms/online_ba.py` (BA\*/BSA) · `algorithms/eps_star.py` (ETM + MAPS) · `algorithms/online_stc.py` · `bounds/offline.py` · `maps/adversarial.py` (comb, spiral, room chain) · optional gymnasium environment |
| Tests | The sensor reveals exactly the cells within r; never enters unknown or obstacle cells; 100% coverage on connected maps |
| Metrics | Coverage–time curves (median + IQR), coverage AUC, length, overlap %, turns, time per step (mean, p95), online/offline ratio |
| Plots | Coverage curves; ratio violin plots; adversarial maps; sensitivity to r; belief + path animation |
| Analysis | Complete coverage + termination; Spiral-STC competitive bound; lower-bound construction for the competitive ratio; per-step complexity |
| Video | A: simulator + BA\* · B: ε\* · C: competitive analysis + results |

### 8.3 Approach to solve

1. **Formulation.**
   - Unknown connected grid; sensor radius r; cover every reachable free cell.
   - Competitive ratio = sup over environments E of ALG(E)/OPT_offline(E).
   - The offline problem is NP-hard, so use a lower bound (N − 1, or the offline STC length).
2. **Simulator.**
   - Step-synchronous loop: sense → update belief → plan → move one cell.
   - Seeded generators for random maps, rooms and corridors (MovingAI rooms also work).
   - Same r and start for every method.
3. **Baselines.** Random walk; greedy frontier (nearest uncovered cell by BFS).
4. **Online BA\*/BSA.**
   - Boustrophedon motion over known-free cells, with a backtracking list.
   - At a dead end, A\* through known-free cells to a backtracking point. Stop when the list is empty.
5. **Simplified ε\*.**
   - MAPS level 0 holds potentials: −1 for obstacles, 0 for covered, a boustrophedon bias field B for uncovered/unknown.
   - Levels l = 1 … L aggregate uncovered cells in 2^l blocks.
   - The ETM takes the highest-potential neighbour. At a local extremum it climbs levels until a positive cell appears, then plans to it.
6. **Reference.**
   - Online Spiral-STC (Gabriely & Rimon 2003, competitive bound for grids; quote the exact model from the paper).
   - Offline STC/BA\* on the full map, as the ratio's denominator.
7. **Theory.**
   - Completeness and termination: every revealed uncovered cell next to a covered cell enters the list, the list is bounded by N, cells are never re-added, and the grid is connected.
   - Per step: O(r²) sensing + A\* O(N log N) at backtracks + O(r²·L) incremental MAPS update.
   - Comb maps force Θ(N) backtracking for a fixed-priority boustrophedon.
8. **Experiments.**
   - ≥ 20 maps × 3 families × ≥ 10 starts; r ∈ {1, 2, 4, 8}.
   - Paired Wilcoxon/Friedman tests; coverage AUC as a scalar.
9. **Ablation.**
   - Backtracking-point rule (Euclidean / A\* cost / BA\* priority).
   - Number of MAPS levels L.
   - Line of sight on/off.
   - Turn-penalised A\*.
10. **Bonus.**
    - ε\*+ with return-to-charge.
    - Simplified C\* rapidly covering graph.
    - PPO agent (`stable-baselines3`) in the style of Jonnarth et al.

**Split:**
- **A (leader):** simulator + online BA\*/BSA.
- **B:** ε\* + ablations + RL bonus.
- **C (integrator):** Spiral-STC, offline reference, competitive analysis, runner, statistics.

### 8.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Song & Gupta, ε\*, *T-RO* 34(2) (2018) | https://doi.org/10.1109/TRO.2017.2780259 | Main paper |
| Preprint | ε\* preprint (UConn LINKS lab) | https://linkslab.engr.uconn.edu/wp-content/uploads/sites/246/2018/11/e_star_Preprint.pdf | MAPS/ETM details |
| Slides | ε\* presentation | https://linkslab.engr.uconn.edu/wp-content/uploads/sites/246/2020/09/EpsilonStar_Presentation.pdf | Figures for the video |
| Patent | US 11243540, complete coverage of unknown environments | — | Most detailed public description of ε\* |
| Paper | Shen, Song, Gupta, ε\*+ energy-constrained, OCEANS 2020 | https://arxiv.org/abs/2008.13041 | Bonus |
| Paper | Shen, Wilson, Gupta, C\*, *T-RO* 42 (2026) | https://arxiv.org/abs/2505.13782 | No code |
| Paper | Gabriely & Rimon, Competitive online coverage of grids, *CGTA* 24 (2003) | https://doi.org/10.1016/S0925-7721(02)00110-4 | Competitive bound |
| Paper | Viet et al., BA\*, *Appl. Intell.* 39 (2013) | https://doi.org/10.1007/s10489-012-0406-4 | Core baseline |
| Paper | González et al., BSA, ICRA 2005 (IROS 2003 earlier version) | https://doi.org/10.1109/ROBOT.2005.1570413 | Core baseline |
| Paper | Acar & Choset, Incremental Morse decompositions, *IJRR* 2002 | https://doi.org/10.1177/027836402320556368 | Sensor-based coverage |
| Paper | Hassan & Liu, PPCPP, *T-RO* 2020 | https://doi.org/10.1109/TRO.2019.2946891 | Alternative baseline |
| Paper | Jonnarth et al., Deep RL coverage, ICML 2024 | https://arxiv.org/abs/2306.16978 | RL bonus |
| Paper | TRACE, hierarchical coverage tree (2026 preprint) | https://arxiv.org/abs/2609.21777 | Recent related work |
| Code | vinnnyr/epsilon-star-coverage-path-planner | https://github.com/vinnnyr/epsilon-star-coverage-path-planner | **Empty skeleton**: do not rely on it |
| Code (Py) | PythonRobotics Spiral-STC | https://atsushisakai.github.io/PythonRobotics/modules/5_path_planning/coverage_path/coverage_path.html | Offline cross-check |
| Benchmark | MovingAI rooms and mazes | https://movingai.com/benchmarks/grids.html | Map families |
| Book | Borodin & El-Yaniv, *Online Computation and Competitive Analysis* (1998) | — | Competitive analysis |
| Library | numpy, scipy.ndimage, gymnasium 1.4, stable-baselines3 2.9 | PyPI | Simulator, RL |

### 8.5 Terminology

| Term | Definition |
|---|---|
| Online CCPP | Coverage when the map is revealed only by onboard sensing during execution |
| Belief map | The robot's current knowledge of each cell (unknown/free/obstacle/covered) |
| Sensor radius r | Range within which cells are revealed each step |
| Frontier | Known-free cell adjacent to unknown cells |
| Backtracking point | Covered cell bordering uncovered free cells; restarts a sweep |
| Dead end | State where the local sweep cannot continue |
| BSA | Backtracking Spiral Algorithm: spiral filling + backtracking |
| ε\* | Online CPP using an ETM over MAPS; achieves ε-coverage |
| ETM | Exploratory Turing Machine: supervisor that climbs MAPS levels to escape local extrema |
| MAPS | Multiscale Adaptive Potential Surfaces: hierarchy of coarsened potential fields |
| ε-coverage | Cover all but at most an ε fraction of the area |
| Local extremum | Cell whose neighbours all have non-positive potential |
| Competitive ratio | sup over environments of ALG / OPT_offline |
| Adversarial map | Environment built to maximise an online algorithm's ratio (comb, spiral) |
| Online Spiral-STC | Online spanning-tree coverage with a proven competitive bound |
| Coverage–time curve / AUC | Fraction covered vs. steps; the area under it (higher = faster) |
| Overlap ratio | (path length − covered cells) / covered cells |
| Morse decomposition | Cell decomposition from critical points of a Morse function, built online |
| Rapidly Covering Graph (C\*) | Incrementally sampled graph guiding online coverage |

---

# GROUP C — Multi-agent planning & multi-robot coverage (Topics 9–12)

## Topic 9 — Optimal & bounded-suboptimal MAPF: CBS, ECBS, EECBS

### 9.1 Ranking

| PDF level | Rank (1 = hardest) | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium–Hard | **7 / 12** | **2.95** | 3 | 3 | 2 | 4 | 3 | Good |

- **Verdict:** 🥉 shortlist. It has the strongest correctness proofs of any topic.
- **Key risk:** Python runtime under the 60 s timeout. Mitigate with `numba`, `multiprocessing` and early stopping per agent-count level.
- **Easy to max out:** Analysis.
- **Hard to max out:** Experiments, because of the compute budget (about 37 h worst case).
- **Video:** ★★★★.
- **Bonus path:** WDG heuristic, symmetry reasoning, k-robust CBS.
- **Update (Nov 2026):** Python reference code now exists. `pymapf` (MIT, active) has CBS, weighted CBS, PP, PIBT, LaCAM and LNS. `EECBS-py` is an unmaintained port with no licence. Both are for cross-checking only.

### 9.2 Required outputs

**Minimum (from the brief):**
- Implement CBS (space-time A\*) and ECBS or EECBS (w = 1.01–1.2).
- Use MovingAI MAPF (≥ 3 maps) with increasing agent counts and 25 scenarios per level.
- Report success rate (60 s timeout), runtime, sum of costs and suboptimality.

**Deliverables:**

| Kind | Output |
|---|---|
| Code | `core/mapf_io.py` (.map/.scen loader) · `core/validate.py` (vertex, edge and goal-holding conflicts) · `algorithms/st_astar.py` · `algorithms/cbs.py` (+ ICBS: PC, bypass) · `algorithms/ecbs.py` · optional `eecbs.py` · `scripts/run_mapf.py` (multiprocessing, hard 60 s kill, CSV) |
| Tests | Brute-force optimality check for ≤ 4 agents on a 4×4 grid; the validator on every output |
| Metrics | Success rate, runtime, SoC, makespan, CT nodes, low-level expansions, SoC/LB, peak memory |
| Plots | Success rate vs. k per map; runtime CDF (instances solved within t); SoC/LB vs. w; CT nodes vs. k (log scale); profiler split between low and high level |
| Analysis | NP-hardness (cite); CBS soundness, completeness and optimality; focal bound ≤ w·C\*; CT-size complexity; node-count comparison with EECBS C++ |
| Video | CT growth animation and agent animation on `random-32-32-20` |

### 9.3 Approach to solve

1. **Formulation.**
   - Graph G = (V, E) with k agents (s_i, g_i).
   - Conflicts: vertex, edge/swap and goal-holding.
   - Objective: SoC (makespan as a variant), following Stern et al. 2019.
2. **Baselines.**
   - Independent shortest paths give LB = Σ dist(s_i, g_i).
   - Prioritised planning is an incomplete baseline.
3. **Low level: space-time A\*.**
   - Uses a constraint table and a BFS heuristic per goal.
   - The goal test requires that no later constraint exists at the goal.
   - SIPP is optional.
4. **CBS.**
   - The high level is best-first on SoC. Take the first conflict, create 2 children, and add one constraint to each.
   - Then add ICBS: conflict prioritisation (cardinal > semi-cardinal > non-cardinal, using MDDs) and bypass.
5. **ECBS and EECBS.**
   - ECBS uses focal search at both levels. OPEN is ordered by LB; FOCAL holds nodes with LB ≤ w·LB_min and is ordered by the number of conflicts.
   - EECBS uses EES at the high level, with CLEANUP, OPEN and FOCAL lists and online-learned cost correction.
6. **Theory.**
   - Optimal MAPF is NP-hard (Yu & LaValle 2013).
   - CBS is complete and optimal: every valid solution satisfies at least one child's constraints, and best-first order keeps the node cost a lower bound. CBS does not terminate on unsolvable instances.
   - ECBS bound: cost ≤ w·LB ≤ w·C\*.
   - The worst-case CT is exponential in the number of conflicts. The low level searches a space-time graph of size |V|·T.
7. **Experiments.**
   - Maps: `empty-32-32`, `random-32-32-20`, `warehouse-10-20-10-2-1` (+ `room-32-32-4`).
   - Agent counts k = 10, 20, … until the success rate reaches 0.
   - 25 random scenarios per level, 60 s timeout.
   - Tune on "even" scenarios and report on "random" ones.
   - Statistics: Wilson 95% CI for success; Wilcoxon signed-rank with Holm correction on commonly solved instances.
8. **Ablation.**
   - w ∈ {1.01, 1.02, 1.05, 1.1, 1.2};
   - PC on/off, bypass on/off;
   - FOCAL heuristic: number of conflicts vs. number of conflicting agents vs. conflicting pairs.
9. **Bonus.** WDG (IJCAI 2019); rectangle/corridor symmetry reasoning (AIJ 2021); k-robust CBS; FEECBS.

**Split:**
- **A (leader):** space-time A\*, CBS + ICBS, CBS proofs.
- **B:** ECBS/EECBS, w-bound proof, w ablation.
- **C (integrator):** I/O, validator, parallel runner, statistics, plots, EECBS C++ harness, animations.

### 9.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Sharon et al., CBS, AIJ 219 (2015) | https://doi.org/10.1016/j.artint.2014.11.006 | Completeness and optimality proofs |
| Paper | Barer et al., ECBS, SoCS 2014 | https://doi.org/10.1609/socs.v5i1.18315 | Focal search; w-bound |
| Paper | Li, Ruml, Koenig, EECBS, AAAI 2021 | https://arxiv.org/abs/2010.01367 | Main reference |
| Paper | Stern et al., MAPF definitions & benchmarks, SoCS 2019 | https://arxiv.org/abs/1906.08291 | Terminology, conflict types |
| Paper | Yu & LaValle, AAAI 2013 | https://doi.org/10.1609/aaai.v27i1.8541 | NP-hardness |
| Paper | Boyarski et al., ICBS, IJCAI 2015 | https://doi.org/10.1609/socs.v6i1.18343 (SoCS short version) | Conflict prioritisation, bypass |
| Paper | Li et al., WDG heuristics, IJCAI 2019 | https://doi.org/10.24963/ijcai.2019/63 | Bonus |
| Paper | Li et al., symmetry reasoning, AIJ 301 (2021) | https://doi.org/10.1016/j.artint.2021.103574 | Bonus |
| Code (C++) | Jiaoyang-Li/EECBS, CBSH2-RTC | https://github.com/Jiaoyang-Li/EECBS | Reference numbers and baseline binary |
| Code (Py) | openplan-labs/pymapf (`pip install pymapf`) | https://github.com/openplan-labs/pymapf | MIT, active; cross-check only |
| Code (Py) | zimufengyan/EECBS-py | https://github.com/zimufengyan/EECBS-py | Unmaintained, no licence: read only |
| Code (Py) | gloriyo/MAPF-ICBS · Stepan-Makarenko/…-CBS-ICBS · GavinPHR/Space-Time-AStar | https://github.com/gloriyo/MAPF-ICBS | Teaching implementations |
| Benchmark | MovingAI MAPF | https://movingai.com/benchmarks/mapf/index.html | 33 maps; 25 even + 25 random scenarios per map |
| Tracker | MAPF Tracker | https://tracker.pathfinding.ai | Best known solutions and LBs, for the optimality gap |
| Tutorial | mapf.info | http://mapf.info | Tutorials, workshop talks |
| Tool | Kei18/mapf-visualizer | https://github.com/Kei18/mapf-visualizer | Animation |

### 9.5 Terminology

| Term | Definition |
|---|---|
| MAPF | Find k conflict-free paths from starts to goals on a graph |
| Vertex conflict | Two agents occupy the same vertex at the same timestep |
| Edge (swap) conflict | Two agents traverse the same edge in opposite directions in the same timestep |
| Goal-holding conflict | An agent that has arrived is hit later by another agent |
| Sum of costs (SoC) | Σ of each agent's final arrival time |
| Makespan | Max over agents of arrival time |
| Constraint tree (CT) | CBS high-level binary tree; each node holds constraints, paths and a cost |
| Constraint ⟨i, v, t⟩ | A ban on agent i being at v (or traversing an edge) at time t |
| Space-time A\* | A\* over (vertex, time) states with wait actions |
| MDD | Multi-valued decision diagram of all optimal-cost paths of one agent |
| Cardinal conflict | Both children's costs increase |
| Bypass | Adopt a child's paths if the cost is equal and there are fewer conflicts, without branching |
| Focal list | Subset of OPEN with f ≤ w·f_min, ordered by a secondary heuristic |
| w-suboptimal | Solution cost ≤ w·C\* |
| EES | Explicit Estimation Search: uses an admissible h, an inadmissible ĥ and a distance-to-go d̂ |
| CLEANUP list | EECBS list ordered by the admissible LB; keeps the bound |
| WDG heuristic | Admissible CT heuristic from the minimum vertex cover of a weighted dependency graph |
| Lower bound (LB) | Σ individual shortest-path costs ≤ C\* |
| Success rate | Fraction of instances solved within the time limit |

---

## Topic 10 — Large-scale MAPF: PIBT, LaCAM\* and Large Neighborhood Search

### 10.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Hard | **4 / 12** | **3.75** | 4 | 4 | 2 | 5 | 4 | Good |

- **Verdict:** avoid in 6–8 weeks with Python.
- **Key risk:** 100–1,000 agents in Python, and the comparison against EECBS in C++.
- **Easy to max out:** Video (1,000 agents).
- **Hard to max out:** Experiments and implementation.
- **Video:** ★★★★★.
- **Bonus path:** lifelong MAPF, a new destroy heuristic.

### 10.2 Required outputs

**Minimum:**
- Implement PIBT plus LaCAM or a simplified LNS.
- Compare with EECBS on ≥ 2 maps with 100–1,000 agents.
- Report success rate, runtime, SoC/LB, and solution quality over time.

| Kind | Output |
|---|---|
| Code | `core/dist_table.py` (lazy BFS) · `algorithms/pibt.py` (numba optional) · `algorithms/lacam.py` (LaCAM → LaCAM\*) · `algorithms/lns.py` (PP repair; random, agent-based and map-based destroy; ALNS) · `baselines/eecbs_runner.py` (subprocess) · validator |
| Metrics | Success rate, time to first solution, SoC/LB, makespan, LNS iterations, configuration-node count, memory |
| Plots | Success vs. k (100–1,000); anytime SoC/LB vs. time; destroy-heuristic weights over time; log–log runtime vs. k |
| Analysis | PIBT incompleteness counterexample; PIBT reachability theorem; LaCAM completeness; LaCAM\* eventual optimality; complexity |
| Video | 1,000-agent warehouse animation |

### 10.3 Approach to solve

1. **Formulation.** One-shot MAPF at scale. The optimal version is NP-hard; feasibility is polynomial (Kornhauser et al. 1984).
2. **Distance tables.** BFS per goal, computed lazily, since 1,000 agents × 256² cells is about 260 MB.
3. **PIBT.**
   - Per timestep, agents act in priority order with priority inheritance and backtracking.
   - Priorities grow while an agent is away from its goal.
   - Cost per step is O(k·Δ). Reimplement it from scratch, using `pypibt` only to cross-check.
4. **LaCAM.**
   - DFS over configurations. Each node has a lazily expanded low-level constraint tree; PIBT generates the successors.
   - Revisited configurations are tracked in an explored table.
5. **LaCAM\*.** After the first solution, keep searching and rewire g-values Dijkstra-style.
6. **LNS.**
   - Start from the PIBT/LaCAM solution.
   - Destroy N agents (random, agent-based or map-based) and repair with prioritised space-time A\* or SIPP.
   - Accept if SoC does not get worse. Pick the destroy heuristic with ALNS roulette.
7. **Theory.**
   - PIBT reachability: on graphs where adjacent vertices lie on a simple cycle (e.g. biconnected), every agent reaches its goal. PIBT is incomplete for one-shot MAPF.
   - LaCAM is complete: the constraint trees enumerate all successors and the configuration space is finite (|V|^k).
   - LaCAM\* is eventually optimal.
   - LNS gives a monotone non-increasing SoC.
8. **Experiments.**
   - Maps: `warehouse-20-40-10-2-1`, `random-64-64-20`, `den520d` or `Berlin_1_256`.
   - k ∈ {100, 200, 400, 600, 800, 1000}, 25 random scenarios each.
   - Time limits: 60 s for success, 300 s for anytime curves.
   - EECBS baseline (C++, w = 1.2); state the language gap.
   - Wilcoxon test on SoC/LB at fixed times.
9. **Ablation.**
   - LNS neighbourhood size N ∈ {4, 8, 16, 32};
   - fixed vs. adaptive destroy;
   - PIBT tie-breaking;
   - LaCAM with PIBT vs. with random successors.
10. **Bonus.** Lifelong MAPF with throughput as the metric (League of Robot Runners start kit, LLLG SoCS 2026), or a new destroy heuristic (LNS re-evaluation paper, SoCS 2025).

**Split:**
- **A:** PIBT + counterexample + reachability.
- **B (leader):** LaCAM/LaCAM\* + proofs.
- **C (integrator):** LNS, EECBS harness, runner, anytime plots.

### 10.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Okumura et al., PIBT, AIJ 310 (2022); IJCAI 2019 | https://arxiv.org/abs/1901.11282 | DOI 10.1016/j.artint.2022.103752 |
| Paper | Okumura, LaCAM, AAAI 2023 | https://arxiv.org/abs/2211.13432 | Complete algorithm |
| Paper | Okumura, LaCAM\*, IJCAI 2023 | https://arxiv.org/abs/2305.03632 | Eventually optimal |
| Paper | Okumura, Engineering LaCAM\*, AAMAS 2024 | https://arxiv.org/abs/2308.04292 | lacam3 tricks |
| Paper | Li et al., Anytime MAPF via LNS, IJCAI 2021 | https://doi.org/10.24963/ijcai.2021/568 | Destroy heuristics, ALNS |
| Paper | Li et al., MAPF-LNS2, AAAI 2022 | https://doi.org/10.1609/aaai.v36i9.21266 | LNS for repair |
| Paper | Tan et al., Reevaluation of LNS for MAPF, SoCS 2025 | https://arxiv.org/abs/2407.09451 | Unified Python benchmark |
| Paper | Arita et al., LLLG, SoCS 2026 | https://arxiv.org/abs/2605.16855 | Lifelong bonus |
| Code (Py) | Kei18/pypibt | https://github.com/Kei18/pypibt | Official minimal implementation, MIT |
| Code (Py) | Kei18/pylacam (formerly py-lacam) | https://github.com/Kei18/pylacam | Random successors; teaching quality, not performance |
| Code (Py) | openplan-labs/pymapf | https://github.com/openplan-labs/pymapf | PIBT, LaCAM, LNS in pure Python |
| Code (C++) | Kei18/lacam3 · Jiaoyang-Li/MAPF-LNS2 · EECBS | https://github.com/Kei18/lacam3 | Baseline binaries |
| Benchmark | MovingAI MAPF | https://movingai.com/benchmarks/mapf/index.html | Random scenarios have ≤ 1,000 agents |
| Benchmark | MAPF-Competition Start-Kit | https://github.com/MAPF-Competition/Start-Kit | Lifelong bonus |
| Library | pogema (`pip install pogema`) | https://github.com/Cognitive-AI-Systems/pogema | Optional Python environment |
| Slides | kei18.github.io/lacam3 | https://kei18.github.io/lacam3/ | Visuals for the video |

### 10.5 Terminology

| Term | Definition |
|---|---|
| Configuration | Tuple of all agents' vertices at one timestep |
| PIBT | Greedy one-step planner with priority inheritance and backtracking |
| Priority inheritance | A blocked lower-priority agent temporarily takes the pusher's priority |
| Backtracking (PIBT) | The child returns valid/invalid so the parent can try another candidate |
| Reachability | Every agent reaches its goal at some time; weaker than all agents being at their goals together |
| Complete | Returns a solution if one exists and reports failure otherwise |
| Eventually optimal | Converges to the optimum given unlimited time |
| Lazy constraint addition | LaCAM generates successor constraints only when needed |
| Successor generator | Produces the next configuration (PIBT in LaCAM) |
| LNS | Repeatedly destroy a subset of paths and repair it |
| Destroy heuristic | Rule choosing the neighbourhood (random, agent-based, map-based) |
| ALNS | Adaptive LNS: picks heuristics by roulette weights updated from improvements |
| Prioritised planning (PP) | Agents plan in sequence around higher-priority agents' paths |
| SIPP | Safe-interval path planning; fast space-time single-agent search |
| Anytime curve | Solution quality vs. elapsed time |
| Distance table | Per-goal BFS distances used as heuristic and tie-breaker |
| Lifelong MAPF | Agents get new goals on arrival; the metric is throughput |
| Biconnected graph | Stays connected after removing any one vertex |

---

## Topic 11 — Multi-robot CCPP: partitioning + STC and min-max tree cover ⭐ recommended

### 11.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Medium–Hard | **9 / 12** | **2.65** | 3 | 3 | 2 | 2 | 3 | **Excellent** |

- **Verdict:** 🥇 best balance of ambition and feasibility.
- **Key risk:** DARP may not converge; the MIP bound only works on small grids.
- **Easy to max out:** Video and analysis.
- **Hard to max out:** Optimality gap at scale.
- **Video:** ★★★★★.
- **Bonus path:** ALNS partition refinement, LS-MCPP.

### 11.2 Required outputs

**Minimum:**
- Implement DARP + STC and a partitioning baseline (Voronoi or k-means).
- Use k = 2–8 robots on ≥ 3 maps.
- Report makespan, total length, workload balance, coverage, turns and runtime.

| Kind | Output |
|---|---|
| Code | `core/grid.py` (load and downsample to 2×2 coarse cells) · `core/metrics.py` · `algorithms/partition_baselines.py` (geodesic Voronoi; k-means + connectivity repair) · `algorithms/darp.py` · `algorithms/stc.py` · `bounds/lb.py`, `bounds/mmrtc_mip.py` · `algorithms/als_refine.py` (extension) |
| Tests | Regions disjoint, connected and complete; STC gives an exact cover |
| Metrics | Makespan, total length, max/mean and std, coverage %, turns, runtime, DARP iterations + converged flag, gap to LB/MIP |
| Plots | Box plots of makespan vs. k per method; DARP convergence curves; log–log runtime vs. N; gap table; before/after for the extension |
| Analysis | NP-hardness of MMRTC from Partition; 2× tree-tour lemma; 4-approximation idea of Even et al.; DARP convergence and failure modes; complexity |
| Video | Coloured multi-robot coverage animation |

### 11.3 Approach to solve

1. **Formulation.**
   - A grid of 2×2 coarse cells with k root cells. Find k closed walks that cover every cell and minimise the longest one.
   - This reduces to MMRTC plus STC circumnavigation (Tang & Ma 2023).
2. **Instances.**
   - LS-MCPP `data/instances/*.mcpp`: floor and terrain, MovingAI-derived maps, and "real".
   - Plus downsampled MovingAI maps.
   - ≥ 30 seeded start sets per (map, k).
3. **Baselines.**
   - Geodesic Voronoi: multi-source BFS, O(N).
   - k-means on cell coordinates, plus connectivity repair (reassign disconnected components to an adjacent region).
4. **DARP.**
   - Assign each cell to argmin_i m_i·E_i.
   - Update m_i ← m_i + c·(|A_i| − N/k).
   - A connectivity matrix C_i pulls fragments back.
   - Iteration cap with random-perturbation restarts. Log balance error and iteration count.
5. **STC per region.**
   - Build a spanning tree on each region's coarse cells (DFS/BFS or Kruskal with random or turn-aware weights).
   - Circumnavigate it at fine resolution from the robot's cell. Each fine cell is visited exactly once.
6. **Theory.**
   - MMRTC is NP-hard by reduction from Partition (gadget with 2 roots).
   - Tree-tour lemma: tour length ≤ 2·w(T).
   - Even et al. 2004 give a 4-approximation for rooted min-max tree cover; MFC (Zheng et al. 2010) applies it to coverage.
   - DARP has no general convergence guarantee. Show failure cases: narrow corridors, robots clustered together.
7. **Bounds.**
   - LB = max(⌈N_free/k⌉ − 1, max_c min_i d(r_i, c)).
   - Exact MMRTC MIP on grids up to 12×12 with k ≤ 3; cross-check with MIP_MCPP.
8. **Experiments.**
   - k ∈ {2, 3, 4, 6, 8}, ≥ 3 maps, 30 seeds.
   - Paired Wilcoxon with Holm correction (DARP vs. Voronoi vs. k-means).
   - Median + IQR; log–log runtime vs. N.
9. **Ablation.** DARP step size c, connectivity weight and cap; partition method; DFS vs. turn-aware (TMSTC-style) tree; coarse resolution.
10. **Extension.**
    - ALNS boundary-cell moves from the region with the largest makespan to a neighbour, keeping connectivity.
    - Partly reproduce the LS-MCPP operators (grow, deduplicate, exchange).
    - Heterogeneous robot speeds.

**Split:**
- **A (leader):** DARP + convergence.
- **B:** baselines, NP-hardness, approximation, LB/MIP.
- **C (integrator):** STC, metrics, runner, extension, animation.

### 11.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Kapoutsis et al., DARP, JIRS 86 (2017) | https://doi.org/10.1007/s10846-016-0461-x | Core partitioning |
| Paper | Gabriely & Rimon, STC, AMAI 31 (2001) | https://doi.org/10.1023/A:1016610507833 | Spanning-tree coverage |
| Paper | Even et al., Min–max tree covers, ORL 32 (2004) | https://doi.org/10.1016/j.orl.2003.11.010 | 4-approximation |
| Paper | Zheng, Koenig et al., Multirobot forest coverage, T-RO 26 (2010) | https://doi.org/10.1109/TRO.2010.2072271 | MFC |
| Paper | Tang & Ma, MIP for time-optimal MCPP, RA-L 2023 | https://arxiv.org/abs/2306.17609 | MMRTC MIP |
| Paper | Tang & Ma, LS-MCPP, AAAI 2024 | https://arxiv.org/abs/2312.10797 | Local search |
| Paper | Tang, Mao, Ma, LS-MCPP + deconfliction, T-RO 41 (2025) | https://arxiv.org/abs/2411.01707 | DOI 10.1109/TRO.2025.3567476 |
| Paper | Tang et al., MSTC\*, ICRA 2021 | https://doi.org/10.1109/ICRA48506.2021.9561371 | Code: reso1/MSTC_Star |
| Paper | Lu et al., TMSTC\*, RA-L 8 (2023) | https://arxiv.org/abs/2212.02231 | Turn minimisation |
| Code (Py) | reso1/LS-MCPP | https://github.com/reso1/LS-MCPP | GPL-3.0, active, instances included |
| Code (Py) | reso1/MIP_MCPP | https://github.com/reso1/MIP_MCPP | Needs Gurobi; precomputed solutions |
| Code (Py) | alice-st/DARP | https://github.com/alice-st/DARP | Python port with STC |
| Code (Java) | athakapo/DARP | https://github.com/athakapo/DARP | Original author's code |
| Code (Py) | oelin/darpy · 18alantom/CoveragePathPlanning | https://github.com/oelin/darpy | Unmaintained notebooks |
| Benchmark | MovingAI grids | https://movingai.com/benchmarks/grids.html | Downsample them yourselves |
| Project | LS-MCPP site | https://sites.google.com/view/lsmcpp | Videos, figures |
| Library | networkx, scikit-learn, scipy, pulp/ortools | — | MST, k-means, distance transforms, MIP |

### 11.5 Terminology

| Term | Definition |
|---|---|
| CCPP | Complete coverage path planning: path(s) visiting every free cell |
| MCPP / mCPP | Multi-robot CCPP |
| Makespan | Longest robot path length (or time) |
| Coarse cell (mega-cell) | 2×2 block of fine cells used by STC |
| STC | Circumnavigate a spanning tree of coarse cells so each fine cell is covered exactly once |
| Circumnavigation | Walk keeping the tree on one side; crosses each tree edge twice |
| MMRTC | Rooted min-max tree cover: k rooted trees covering V, minimising the heaviest |
| DARP | Iterative cell assignment by scaled distance matrices with a connectivity correction |
| Connectivity matrix C_i | DARP penalty pulling disconnected fragments toward the robot's main component |
| Geodesic Voronoi partition | Cell assigned to the robot nearest by obstacle-aware BFS distance |
| Workload balance | max/mean (or std) of region or path sizes |
| Approximation ratio | Worst-case ALG/OPT |
| Partition problem | NP-complete problem: split a multiset into two equal-sum halves |
| Tree-tour lemma | Tour length ≤ 2·w(T) |
| Turn count | Number of heading changes; proxy for real-robot time |
| Path deconfliction | Removing inter-robot collisions on shared cells |
| Boundary-cell move | Local-search operator reassigning a cell between adjacent regions |
| Optimality gap | (ALG − LB)/LB |

---

## Topic 12 — Multi-robot motion planning in continuous space

### 12.1 Ranking

| PDF level | Rank | Score | T | I | R | C | G | 3-way split |
|---|---|---|---|---|---|---|---|---|
| Hard | **1 / 12 (hardest)** | **4.20** | 5 | 4 | 4 | 4 | 4 | Fair |

- **Verdict:** avoid.
- **Key risk:** PSPACE-hardness, dRRT\* over the product space, little Python code. The ST-GCS bonus needs Drake + a Mosek licence.
- **Easy to max out:** Video.
- **Hard to max out:** Nearly everything.
- **Video:** ★★★★.
- **Bonus path:** ST-GCS, K-CBS, MMD.

### 12.2 Required outputs

**Minimum:**
- Use a 2D environment with disc-shaped robots, 2–8 robots.
- Implement prioritised planning (fixed and random order) and dRRT or dRRT\*.
- Use ≥ 30 runs.
- Report success rate, SoC/makespan and runtime vs. number of robots.

| Kind | Output |
|---|---|
| Code | `core/collision.py` (shapely disc–polygon; closed-form continuous disc–disc check) · `algorithms/prm.py` (PRM\* + cKDTree) · `algorithms/st_search.py` (space-time A\*/SIPP on the roadmap) · `algorithms/prioritized.py` · `algorithms/drrt.py` (dRRT → dRRT\*) · `envs/` (random, corridor, swap; seeded) |
| Metrics | Success rate, SoC, makespan, runtime, minimum inter-robot clearance, cost/LB, collision-check count |
| Plots | Success vs. k; dRRT\* cost vs. time; log runtime vs. k; profiler pie chart |
| Analysis | PSPACE-hardness; counterexample to prioritised planning; well-formed infrastructure theorem; dRRT probabilistic completeness and dRRT\* asymptotic optimality; tensor-roadmap complexity |
| Video | Swap counterexample: prioritised planning fails, dRRT\* succeeds |

### 12.3 Approach to solve

1. **Formulation.**
   - k discs of radius r in a polygonal workspace. The composite C-space is C = Π C_i.
   - Constraints: no robot–obstacle overlap and ‖x_i − x_j‖ ≥ 2r.
   - PSPACE-hard (Hopcroft, Schwartz & Sharir 1984).
2. **Collision checking.**
   - Static: shapely buffers + STRtree.
   - Continuous disc–disc: minimise ‖Δp + tΔv‖² over t ∈ [0, 1] in closed form.
3. **Roadmaps.** PRM\* per robot with connection radius ∝ (log n / n)^{1/d}.
4. **Baseline: prioritised planning.**
   - Space-time A\*/SIPP on each roadmap. Higher-priority trajectories are dynamic obstacles; a robot holds its goal after arriving.
   - Fixed order vs. random order with restarts. OMPL ST-RRT\* is an option.
5. **dRRT / dRRT\*.**
   - Implicit tensor roadmap Ĝ = G_1 × … × G_k. Sample, find the nearest node, and use the direction oracle to pick the next move.
   - dRRT\* adds informed expansion (Σ dist_i) and rewiring.
6. **Theory.**
   - Prioritised planning is incomplete: corridor-swap counterexample.
   - Čáp et al. 2015: on well-formed infrastructures, revised/decentralised prioritised planning is complete.
   - dRRT is probabilistically complete (Solovey et al. 2016). dRRT\* is AO if the per-robot roadmaps are AO.
   - |Ĝ| = n^k.
7. **Experiments.**
   - Scenarios: random, corridor, swap.
   - k ∈ {2, 3, 4, 6, 8}, 50 seeds, equal 60 s budget.
   - LB = Σ individual shortest paths.
   - Wilson CI for success; Mann–Whitney or Wilcoxon for cost.
8. **Ablation.** Roadmap size n; priority strategy; dRRT\* rewiring on/off; informed vs. uniform expansion.
9. **Profiling.** Collision checks will likely dominate, so vectorise with numpy.
10. **Bonus.** ST-GCS (reso1/stgcs: Drake + Mosek); K-CBS or CCBS; MMD (needs a GPU); SSSP (Julia).

**Split:**
- **A:** collision, PRM, prioritised planning, counterexample.
- **B (leader):** dRRT/dRRT\* + proofs.
- **C (integrator):** scenario generator, runner, statistics, animation, bonus setup.

### 12.4 Resources to explore

| Type | Resource | Link | Notes |
|---|---|---|---|
| Paper | Hopcroft, Schwartz, Sharir, IJRR 3(4) (1984) | https://doi.org/10.1177/027836498400300405 | PSPACE-hardness |
| Paper | Čáp et al., prioritised planning, IEEE T-ASE 2015 | https://arxiv.org/abs/1409.2399 | Well-formed infrastructures |
| Paper | Solovey, Salzman, Halperin, dRRT, IJRR 35 (2016) | https://arxiv.org/abs/1305.2889 | Implicit tensor roadmap |
| Paper | Shome et al., dRRT\*, Autonomous Robots 44 (2020) | https://arxiv.org/abs/1903.00994 | DOI 10.1007/s10514-019-09832-9 |
| Paper | Grothe et al., ST-RRT\*, **ICRA 2022** | https://arxiv.org/abs/2203.02176 | Space-time planner; in OMPL |
| Paper | Kottinger et al., K-CBS, IROS 2022 | https://arxiv.org/abs/2207.00576 | Kinodynamic CBS |
| Paper | Andreychuk et al., Improving CCBS, AAAI 2021 | https://arxiv.org/abs/2101.09723 | Continuous-time CBS (C++) |
| Paper | Tang et al., ST-GCS, IROS 2025 | https://arxiv.org/abs/2503.00583 | Convex-set planning in space-time |
| Paper | Shaoul et al., MMD, ICLR 2025 | https://arxiv.org/abs/2410.03072 | Diffusion + MAPF |
| Code (Py) | urastogi885/drrt-star | https://github.com/urastogi885/drrt-star | 2D dRRT, dRRT\*; MIT; unmaintained since 2021 |
| Code (Py) | reso1/stgcs | https://github.com/reso1/stgcs | GPL-3.0; Drake + Mosek |
| Code (Py) | yoraish/mmd | https://github.com/yoraish/mmd | PyTorch, GPU |
| Library | OMPL (`pip install ompl` 2.0.1), STRRTstar | https://ompl.kavrakilab.org/classompl_1_1geometric_1_1STRRTstar.html | Linux/macOS wheels |
| Library | drake 1.58, shapely 2.x, scipy cKDTree | https://drake.mit.edu | Geometry, GCS |
| Book | LaValle, *Planning Algorithms*, ch. 7 | http://lavalle.pl/planning/ | Coupled vs. decoupled (URL not verified) |

### 12.5 Terminology

| Term | Definition |
|---|---|
| Composite (product) C-space | Cartesian product of the robots' C-spaces; dimension Σ d_i |
| Coupled planner | Plans in the composite space; can be complete or optimal but scales exponentially |
| Decoupled planner | Plans robots separately, then coordinates them |
| Prioritised planning | Robots plan in order, treating earlier robots as moving obstacles |
| Well-formed infrastructure | Every robot's start and goal can be avoided by the others' paths; prioritised planning is complete there |
| Tensor-product roadmap Ĝ | Implicit graph whose vertices are tuples of per-robot roadmap vertices |
| Direction oracle | Picks the Ĝ neighbour most aligned with a sample without enumerating Ĝ |
| dRRT / dRRT\* | RRT over Ĝ / informed, rewiring, AO version |
| Probabilistic completeness | P(finding a solution) → 1 as iterations → ∞ |
| Asymptotic optimality (AO) | Cost converges to the optimum with probability 1 |
| PRM\* | PRM with connection radius ∝ (log n / n)^{1/d}; AO |
| Continuous collision check | Test over the whole motion segment, not only at sampled states |
| ST-RRT\* | Bidirectional AO planner in space × time with a velocity limit |
| GCS / ST-GCS | Shortest path through a graph of convex sets by convex relaxation; ST-GCS adds time |
| PSPACE-hard | At least as hard as any polynomial-space decision problem |
| Swap instance | Robots must exchange positions; the canonical hard case for decoupled methods |

---

# Appendix A — Corrections to `Topic_Selection_Report.md` found during research

| Topic | Correction |
|---|---|
| All | Recent shapely/networkx/pulp/cvxpy releases dropped Python 3.10. Use 3.12 or pin older versions (§0.2) |
| 1 | Venues: Informed RRT\* is IROS 2014; BIT\* is ICRA 2015; Informed Sampling is T-RO 34(4) 2018; Karaman–Frazzoli is IJRR 30(7) 2011. The official OMPL install page is ompl.kavrakilab.org. Planner Arena moved to its own repo; OMPL.app is archived |
| 3 | Drake needs Python ≥ 3.12 and macOS 26+ arm64 / Ubuntu 24.04+. The official GCS code is RobotLocomotion/gcs-science-robotics. Pure-cvxpy alternatives: `fastpathplanning`, `gcsopt` |
| 4 | `duongpm/SPSO` is MATLAB. `pythetastar` and `heuristic_search_any_angle` are weak references. Prefer `mealpy`/`pygad`/`deap` over the stale `pyswarms` |
| 5 | There is still no pure-Python polygon BCD that handles holes. Fields2Cover (built from source) or TrajGenPy (Linux only) can cross-check. The ETH planner uses the GK memetic GTSP solver, not LKH |
| 6 | TMSTC\* is a multi-robot method (RA-L 2023, title differs from arXiv); for one robot use only its tree idea |
| 7 | StructuralInspectionPlanner is ROS Indigo (2015). FC-Planner takes point clouds. Use `embreex` or Open3D `RaycastingScene` for speed |
| 8 | There is still no public ε\* code; the GitHub repo is an empty skeleton. C\* is T-RO 42 (2026), with no code |
| 9 | Python options now exist: `pymapf` (CBS, PP, PIBT, LaCAM, LNS; no ECBS) and `EECBS-py` (unmaintained port, no licence). ICBS is IJCAI 2015 |
| 10 | `Kei18/py-lacam` was renamed `pylacam`; it uses random successors and is not a performance baseline |
| 11 | The original DARP code is athakapo/DARP (Java); alice-st/DARP is a Python port. LS-MCPP is AAAI 2024 + T-RO 41 (2025) |
| 12 | ST-RRT\* is **ICRA 2022** (not IROS). dRRT\* is Autonomous Robots 44 (2020). ST-GCS (IROS 2025) needs Drake + a Mosek licence |

# Appendix B — Next steps

- [ ] The team picks a topic from the shortlist (11, 7, 9, 6 + extension), using §N.1 and §N.2.
- [ ] Assign A/B/C as in the topic's §N.3 split.
- [ ] Week 1: fix the Python version (3.12), check that every laptop installs the stack, then write `docs/plan.md` and create the shared Git repo.
- [ ] Read the core papers in §N.4 and agree on the §N.5 terminology in the report's notation section.
- [ ] Check the remaining *(not verified)* items before citing them.
