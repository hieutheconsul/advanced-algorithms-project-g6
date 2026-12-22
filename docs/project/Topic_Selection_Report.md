# Advanced Algorithms — Course Project: Topic Selection & Execution Guide

> Source: `Advanced_Algorithms_Project_Topics_EN.pdf` (12 topics, 3 groups, 6–8 weeks).
> Team: **3 members** (A = team leader, B, C = integrator), language: **Python 3.10+**.
> Prepared: 2026-11-08. Links come from the PDF or were checked on that date. I give classic papers by citation only.

**How to read this file**
- **Part 1** has the TL;DR, the difficulty ranking of all 12 topics, and grade potential.
- **Part 2** has the common guidance that applies to every topic: resource strategy, Python stack, approach, report/repo/video structure, and a generic task template.
- **Part 3** has one section per topic, each with the same four parts:
  1. **Finding resources**
  2. **Approach**
  3. **Assignment structure**
  4. **Tasks & recommended outputs**
- **Part 4** is the submission checklist.

---

# PART 1 — Overview & Ranking

## 1.1 TL;DR

> **The difficulty label does not cap the grade.** The rubric (§6.2) has no weight for topic difficulty. It scores analysis (20%), experiments (25%), video (25%), implementation (10%), reproducibility (10%) and overview (10%), plus a bonus of up to +1 for extensions. A harder topic gives more room for deep analysis but raises the risk of missing the *minimum requirements*.

| Goal | Topic | Why |
|---|---|---|
| **🥇 Best balance (recommended)** | **11: Multi-robot CCPP** (Med–Hard) | Rich theory (NP-hardness from Partition, constant-factor approximation, MIP bound). Python reference code exists (DARP, LS-MCPP). Splits perfectly across 3 people. Very visual video |
| 🥈 A "Hard" label that is still doable | **7: 3D inspection** (Hard) | Classic, clean theory (greedy set cover H(n), TSP approximations). Python tools: `trimesh` + `pulp` + `elkai`. The main risk is 3D visibility code |
| 🥉 Strongest proofs | **9: CBS / ECBS** (Med–Hard) | Best-documented MAPF topic with rich correctness proofs. The risk is Python runtime |
| Lowest risk | **6: Grid CCPP + turn-minimizing extension** (Medium) | Easiest topic. The extension (TMSTC\* idea) pushes it beyond Medium and earns the bonus |
| Avoid in 6–8 weeks with Python | 12, 3, 8, 10 | High risk of missing the minimum requirements |

## 1.2 Hard ranking (multi-criteria)

Each criterion is scored from **1 (easy / low risk) to 5 (hard / high risk)**.

| Code | Criterion | Weight |
|---|---|---|
| **T** | Theory / proof difficulty: the §3.2 analysis and the topic's "Algorithm analysis" row | 20% |
| **I** | Implementation effort: core code the team writes itself (geometry, 3D, simulators, solvers) | 25% |
| **R** | Resource scarcity in Python: missing reference code, libraries, tutorials, benchmarks | 20% |
| **C** | Compute / benchmark burden: required runs, timeouts, scale, Python slowness | 15% |
| **G** | Grade risk: difficulty of maxing Experiments, Video and Analysis; overlap with other teams | 20% |

Score = 0.20·T + 0.25·I + 0.20·R + 0.15·C + 0.20·G.

| Rank (1 = hardest) | # | Topic | PDF level | T | I | R | C | G | **Score** | 3-way split | Key risk |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 12 | Multi-robot motion planning (continuous) | Hard | 5 | 4 | 4 | 4 | 4 | **4.20** | Fair | PSPACE-hardness, dRRT\* over product space, little Python code |
| 2 | 3 | Geometry-guided planning & GCS | Hard | 5 | 4 | 3 | 3 | 4 | **3.85** | Fair | MICP / convex relaxation; Drake runs on Linux/macOS only |
| 2 | 8 | Online CCPP in unknown environments | Hard | 4 | 4 | 4 | 3 | 4 | **3.85** | Good | Own simulator; no public ε\* code; competitive analysis |
| 4 | 10 | Large-scale MAPF (PIBT, LaCAM\*, LNS) | Hard | 4 | 4 | 2 | 5 | 4 | **3.75** | Good | 100–1,000 agents in Python; comparison with EECBS (C++) |
| 5 | 7 | 3D coverage / inspection | Hard | 3 | 4 | 3 | 3 | 4 | **3.45** | Good | 3D visibility and ray casting; reference code is C++/ROS |
| 6 | 5 | Boustrophedon + GTSP | Med–Hard | 3 | 4 | 3 | 2 | 3 | **3.10** | Good | Decomposing polygons with holes is fiddly geometry |
| 7 | 9 | CBS / ECBS / EECBS | Med–Hard | 3 | 3 | 2 | 4 | 3 | **2.95** | Good | Python runtime under the 60 s timeout; no Python ECBS |
| 7 | 1 | Informed & batch sampling planning | Med–Hard | 3 | 3 | 2 | 4 | 3 | **2.95** | Fair | 50–100 runs per planner; cost–time curves |
| 9 | 11 | Multi-robot CCPP (DARP + STC) | Med–Hard | 3 | 3 | 2 | 2 | 3 | **2.65** | **Excellent** | DARP may stall; MIP bound only on small grids |
| 10 | 2 | Biased sampling for narrow passages | Med–Hard | 3 | 2 | 2 | 3 | 2 | **2.35** | Fair | Subtle expansiveness theory; can look "small" |
| 11 | 4 | Metaheuristics vs. A\*/Theta\* | Medium | 2 | 2 | 1 | 2 | 2 | **1.80** | Good | Popular topic; value lies in the analysis |
| 12 | 6 | Grid CCPP: STC / Wavefront / BA\* | Medium | 2 | 2 | 1 | 1 | 2 | **1.65** | **Excellent** | Popular topic; needs an extension to stand out |

## 1.3 Grade potential vs. risk

| # | Easy to max out | Hard to max out | Video demo | Bonus path |
|---|---|---|---|---|
| 1 | Video (tree growth) | Experiments (many runs, cost–time curves) | ★★★★ | EIT\*/FCIT\* on Panda 7-DoF |
| 2 | Experiments (controlled w, d sweeps) | Overview depth | ★★★ | CVAE sampler, bandit selection |
| 3 | Analysis (rich) | Implementation, tooling | ★★★★ | Clique cover, Bézier GCS |
| 4 | Implementation, experiments | Analysis beyond textbook level | ★★★★ | SPSO 3D UAV, A\*-guided ACO |
| 5 | Analysis (GTSP, calipers) | Implementation (geometry) | ★★★★ | Metaheuristic GTSP, real fields |
| 6 | Experiments, reproducibility, video | Overview (critical comparison) | ★★★★★ | Turn-minimizing spanning tree |
| 7 | Analysis (set cover, TSP) | Implementation (3D) | ★★★★★ | Joint GA/ACO, FC-Planner |
| 8 | Video | Analysis (competitive ratio), implementation | ★★★★★ | C\*, RL agent |
| 9 | Analysis | Experiments (compute) | ★★★★ | WDG, symmetry reasoning |
| 10 | Video (1,000 agents) | Experiments, implementation | ★★★★★ | Lifelong MAPF, new destroy heuristic |
| 11 | Video, analysis | Optimality gap at scale | ★★★★★ | ALNS partition refinement, LS-MCPP |
| 12 | Video | Nearly everything | ★★★★ | ST-GCS, K-CBS, MMD |

---

# PART 2 — Common Guidance (applies to every topic)

## 2.1 Generic resource strategy

1. **The PDF's "Key references" and "Code" rows** are the papers to reproduce. Read the abstract, introduction and experiments first.
2. **arXiv → Semantic Scholar / Google Scholar.** Use *"Cited by"* to find follow-ups and *"References"* to find the classic proofs.
3. **Surveys** give the "Overview & problem understanding" 10% almost for free.
4. **Code search** on GitHub (`<algorithm> python`, and topics such as `mapf`, `coverage-path-planning`, `motion-planning`) and Papers with Code.
5. **Benchmarks:** [MovingAI grids](https://movingai.com/benchmarks/grids.html), [MovingAI MAPF](https://movingai.com/benchmarks/mapf/index.html), OMPL Planner Arena, MotionBenchMaker, and the authors' repos.
6. **Proofs:** LaValle *Planning Algorithms* (free online), Choset et al. *Principles of Robot Motion*, CLRS, Vazirani *Approximation Algorithms*, and university lecture notes.
7. **Conference talks** on YouTube (ICRA, IROS, AAAI, SoCS) give the key idea in 10 minutes and inspire the video.
8. **AI tools** are allowed, but you must declare them in the appendix (§5.4). Each member must be able to explain their own part.

> ⚠️ **Integrity (§5.3, §7.1):** the authors' code is for **cross-checking only**. The core algorithm must be written by the team. Credit every borrowed snippet.

## 2.2 Python stack

| Need | Library |
|---|---|
| Arrays, grids, distance fields, kd-tree | `numpy`, `scipy` (`ndimage`, `spatial.cKDTree`) |
| Graphs, MST, matching, Christofides | `networkx` |
| 2D geometry (polygons with holes) | `shapely` |
| 3D meshes, ray casting | `trimesh`, `open3d` |
| ILP / MIP (lower bounds, optimality gap) | `pulp` (CBC/HiGHS), `ortools` (CP-SAT, routing) |
| TSP / LKH | [`elkai`](https://github.com/fikisipi/elkai) (pip wheels for Win/Linux/macOS, non-commercial licence), [`lkh`](https://pypi.org/project/lkh/) (needs the LKH-3 binary) |
| Sampling-based planners | [OMPL, `pip install ompl`](https://docs.ros.org/en/jazzy/p/ompl/doc/markdown/installation.html) (Linux/macOS) |
| Convex optimisation / GCS | `pip install drake` (pydrake, Linux/macOS), `cvxpy` |
| Statistics | `scipy.stats` (`wilcoxon`, `mannwhitneyu`), `pandas` |
| Profiling / memory | `cProfile` + `snakeviz`, `line_profiler`, `py-spy`, `tracemalloc` |
| Speed | `numba`, `heapq`, `multiprocessing` |
| Plots / animation | `matplotlib` (+ `animation` → mp4), `seaborn` |
| Config / tests | `pyyaml` or `hydra`, `pytest` |

## 2.3 Common approach

The course goal is **Reproduce → Evaluate → Analyse & design**.

1. **Freeze the problem (Week 1).** Write the formal definition. Pick one main paper, one baseline, the metrics (§3.1) and the benchmarks. Split the instances into a **tuning set** and a **reporting set**.
2. **Shared infrastructure first.** Build the loaders, representation, metrics, validity checker, experiment runner and plotting, all with unit tests.
3. **Baseline first.** Get a simple, correct algorithm working end-to-end to validate the pipeline.
4. **Theory in parallel with code.** Each owner writes the proof and complexity for their own algorithm.
5. **Reproduce the paper's main result** and explain any gap.
6. **Scale, ablate, bound:** log–log runtime vs. theory with profiling; ≥ 1 ablation and sensitivity sweep; optimality gap on small instances.
7. **Experimental hygiene (§3.3):**
   * Fixed seeds.
   * ≥ 30 runs for randomized methods (50–100 for sampling planners).
   * Median + IQR or mean ± 95% CI.
   * Wilcoxon / Mann–Whitney for every comparison.
   * Equal budgets for all methods.
   * Record hardware, library versions, runtime and peak memory.
8. **Extension only after the minimum is done (Week 5+).** One well-analysed extension beats three shallow ones.
9. **Clean-machine re-run** from the README before submission.

## 2.4 Common structure

### Report (PDF, LaTeX, no page limit; follows §6.1)

| § | Section | Must contain | Rubric |
|---|---|---|---|
| 1 | Introduction | Motivation, contributions | Overview 10% |
| 2 | Related work | Comparison table (guarantee, complexity, pros and cons) | Overview 10% |
| 3 | Problem formulation & complexity | **§3.2-(1)** formal definition + complexity class | Analysis 20% |
| 4 | Algorithms | Pseudocode, data structures | Impl. 10% |
| 5 | Algorithm analysis | **(2)** correctness / guarantee type; **(3)** time and space complexity | Analysis 20% |
| 6 | Experimental setup | Benchmarks, split, seeds, budgets, hardware, versions | Experiments 25% |
| 7 | Results | Metrics, statistics, **(4)** scaling + profiling, **(5)** ablation, **(6)** optimality gap, comparison with the paper | Experiments 25% |
| 8 | Extensions (optional) | Idea + analysis + experiments | +1 bonus |
| 9 | Conclusion & limitations | Threats to validity | — |
| A | Appendix | Section owners, contribution %, **AI-use declaration** | Individual factor |

### Repository

```
project/
├── README.md                 # setup + one command per table/figure
├── requirements.txt          # pinned versions
├── src/<pkg>/{maps,core,algorithms,bounds,viz}/
├── experiments/configs/      # YAML: seeds, budgets, instances
├── scripts/                  # run_all.sh, make_tables.py, make_figures.py
├── tests/                    # pytest for core + each algorithm
├── data/                     # fetch script (large files not committed)
└── results/                  # raw CSV → regenerable tables and figures
```

Commits must come from every member's own account (branches + PRs).

### Video (15–20 min, ≥ 5 min per member, name on screen, 25% of the grade)

Each topic section below gives the speaker split. The default is:

| Part | Time |
|---|---|
| Intro + complexity | 2 min |
| A's part | 5 min |
| B's part | 5 min |
| C's part + experiments | 5 min |
| Wrap-up | 1–2 min |

## 2.5 Generic task template

Each topic section below specialises this template.

| Week | Task | Output |
|---|---|---|
| 1 | Plan: paper, baseline, metrics, benchmarks, split | `docs/plan.md` |
| 1–2 | Repo skeleton, loaders, metrics, validity checker, CI | `src/core`, `tests/`, README skeleton |
| 2–3 | Survey + formal definition + complexity class | Report §2–3 |
| 2–3 | Baseline end-to-end | Module + tests + first table |
| 3–5 | Main algorithms (one owner each) + proofs | Modules + tests + report §4–5 |
| 3–4 | Experiment runner with statistics | `scripts/*`, CSV output |
| 4–6 | Main experiments, scaling, profiling, ablation, optimality gap | Tables + figures (report §7) |
| 5–7 | Extension (bonus) | Report §8 |
| 6–7 | Animations | mp4 / gif |
| 7–8 | Report, video, clean re-run, LMS submission (≥ 2 days before the exam) | Deliverables |

---

# PART 3 — Per-Topic Guides

---

## Topic 1 — Informed & batch sampling-based planning

> PDF: **Medium–Hard** · Score **2.95** (rank 7) · Verdict: feasible. Compute-heavy because of 50–100 runs per planner.

**Minimum requirements:**
- Implement RRT\* and Informed RRT\* (or BIT\*) in R²–R⁴.
- Compare with RRT-Connect (OMPL) on ≥ 3 problem classes, with ≥ 50 runs per planner.
- Report success rate, time to first solution and cost–time curves.

### 1.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Karaman & Frazzoli, IJRR 2011 ([arXiv:1105.1186](https://arxiv.org/abs/1105.1186)): RRT\*, PRM\*, the r_n radius · Informed RRT\* ([arXiv:1404.2334](https://arxiv.org/abs/1404.2334)) · BIT\* ([arXiv:1405.5848](https://arxiv.org/abs/1405.5848)) |
| State of the art | AIT\*/EIT\* IJRR 2022 ([arXiv:2111.01877](https://arxiv.org/abs/2111.01877)) · VAMP ICRA 2024 ([arXiv:2309.14545](https://arxiv.org/abs/2309.14545)) · FCIT\* ICRA 2025 ([arXiv:2411.17902](https://arxiv.org/abs/2411.17902)) |
| Code to cross-check | [ompl/ompl](https://github.com/ompl/ompl) · [KavrakiLab/vamp](https://github.com/KavrakiLab/vamp) · [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (`PathPlanning/RRTStar`, `PathPlanning/BatchInformedRRTStar` = BIT\*) |
| Baseline tool | OMPL Python wheels (`pip install ompl`) for RRT-Connect |
| Benchmarks | OMPL + Planner Arena; MotionBenchMaker; your own R²–R⁴ box/sphere worlds |
| Theory help | LaValle, *Planning Algorithms* ch. 5; Gammell's thesis and talks on informed sampling |

### 1.2 Approach

1. **Environment:** a point robot in [0,1]^d (d = 2, 3, 4) with axis-aligned box or sphere obstacles. Use a vectorised collision checker that **counts calls**, which gives a language-independent metric.
2. **Problem classes (≥ 3):**
   * random clutter;
   * a "wall with gap" (single homotopy);
   * a bug-trap or maze with many homotopy classes.
3. **RRT\*:**
   * Near radius r_n = γ(log n / n)^(1/d), with γ above the theoretical threshold.
   * Nearest neighbours via kd-tree. `cKDTree` is static, so rebuild it periodically or use a grid hash, and document the choice.
4. **Informed RRT\*:** after the first solution, sample uniformly in the prolate hyperspheroid (foci = start and goal, transverse diameter c_best) using the rotation-to-world frame (via SVD) and unit-ball sampling.
5. **Optional BIT\*.** Use PythonRobotics for cross-checking only.
6. **Baseline:** OMPL RRT-Connect with the same collision model, compared by **collision checks** and wall time (state that the languages differ).
7. **Reference optimum:** in 2D polygonal worlds, the exact shortest path from a visibility graph. In higher dimensions, the best cost over many long runs.
8. **Ablation:** informed vs. uniform sampling after the first solution; the γ multiplier; goal bias; kd-tree vs. brute-force nearest neighbour.

### 1.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Optimal motion planning: (X_free, x_s, X_g, cost). Note that the general problem is PSPACE-hard (Reif 1979; Canny 1988), so planners give probabilistic and asymptotic guarantees |
| §5 Correctness | **Proof** that the informed set {x : ‖x−x_s‖ + ‖x_g−x‖ ≤ c_best} contains every state that can improve the solution (triangle inequality). Probabilistic completeness vs. asymptotic optimality |
| §5 Complexity | Per iteration: nearest neighbour O(log n) expected (kd-tree), near set of size O(log n), so O(log n) collision checks per iteration. Total memory O(n) |
| §5 Analysis | **P(uniform sample ∈ informed set)** = vol(hyperspheroid) / vol(X) = ζ_d · c_best · (c_best² − c_min²)^((d−1)/2) / (2^d · vol(X)). Plot it vs. d to show it drops quickly as d grows |
| §7 Experiments | Success rate vs. time; time to first solution; **cost–time curves (median + IQR band)**; collision checks; log–log time vs. n; ablation; gap to the visibility-graph optimum |

**Experiment matrix:** 3 planners × 3 classes × d ∈ {2, 3, 4} × 50–100 seeds.

**Video:** A = RRT\* + complexity · B = informed sampling + proof + probability plot · C = benchmarks, cost–time curves, OMPL comparison.

### 1.4 Tasks & recommended outputs

**Owners:**
- **A** RRT\* + kd-tree + complexity.
- **B** Informed RRT\* (+ BIT\*) + informed-set proofs.
- **C** Environments, OMPL baseline, runner, statistics, visibility-graph optimum.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; environment spec for 3 classes × 3 dims | All | `docs/plan.md`, `configs/*.yaml` |
| 1–2 | Collision checker with counters; environment generator (seeded); visualiser | C | `core/env.py`, `tests/test_collision.py`, environment PNGs |
| 2–3 | RRT\* with the r_n schedule and kd-tree | A | `algorithms/rrt_star.py` + tests (tree validity, cost monotonicity) |
| 2–3 | OMPL RRT-Connect wrapper with the same environments | C | `baselines/ompl_rrtconnect.py` |
| 3–4 | Informed RRT\* hyperspheroid sampler (+ test that samples land inside the ellipsoid) | B | `algorithms/informed_rrt_star.py`, `tests/test_informed_sampler.py` |
| 3–4 | Proofs: informed set; probability vs. d; PC vs. AO | B | Report §5 + analytic plot |
| 3–4 | Complexity derivation; kd-tree vs. brute-force benchmark | A | Report §5, log–log figure |
| 4–5 | Visibility-graph optimum for 2D cases | C | `bounds/visgraph.py`, gap table |
| 4–6 | Main runs (50–100 seeds); cost–time curves; Mann–Whitney tests | C (+A, B) | `results/*.csv`, curve figures, p-value table |
| 5–6 | Ablation: informed on/off, γ, goal bias; profiling (share of time in collision checks) | A, B | Ablation table, profiler chart |
| 5–7 | *Bonus:* BIT\* or EIT\*, or collision-time share on MotionBenchMaker | B | Report §8 |
| 6–8 | Tree-growth animations; report; video; clean re-run | All | mp4, PDF, video |

---

## Topic 2 — Biased sampling for narrow passages

> PDF: **Medium–Hard** · Score **2.35** (rank 10) · Verdict: feasible and very controllable. Needs strong analysis to look substantial.

**Minimum requirements:**
- Implement uniform, Gaussian and bridge-test samplers in PRM (2D, 3D).
- Use passages of decreasing width w.
- Measure samples and collision checks until a solution is found, and success rate vs. w.

### 2.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Kavraki et al. 1996 (PRM) · Hsu, Latombe & Motwani 1999 (expansiveness) · Boor, Overmars & van der Stappen, ICRA 1999 (Gaussian sampling) · Hsu et al., ICRA 2003 (bridge test) · Amato et al. 1998 (OBPRM) |
| Learned samplers | Ichter et al., ICRA 2018 ([arXiv:1709.05448](https://arxiv.org/abs/1709.05448)) · ML + sampling-based planning survey ([arXiv:2211.08368](https://arxiv.org/abs/2211.08368)) · PTOPP 2025 ([arXiv:2506.23614](https://arxiv.org/abs/2506.23614)) |
| Code to cross-check | OMPL Gaussian / BridgeTest / ObstacleBased valid-state samplers (`pip install ompl`) |
| Python | `numpy`, `scipy.spatial.cKDTree`, union-find (write your own), `torch` (CVAE extension) |
| Benchmarks | Your own passages parameterised by (w, d); OMPL narrow-passage problems |

### 2.2 Approach

1. **Environment generator:** two free chambers joined by a corridor of width **w** and length **d**, in 2D and 3D. Sweep w from wide to very narrow.
2. **PRM core:** k-nearest or radius connection; **union-find** to detect start–goal connectivity as soon as it happens; count samples and collision checks.
3. **Samplers:**
   * uniform;
   * Gaussian: q1 uniform, q2 ~ N(q1, σ²I); keep the free one when exactly one is free;
   * bridge test: q1 and q2 both in collision, keep the midpoint if it is free;
   * a hybrid that mixes a fraction p of uniform samples.
4. **Validate the theory empirically:** Monte Carlo estimates of the bridge-test hit probability vs. your analytic formula.
5. **Optimality gap:** path length vs. the exact 2D shortest path from a visibility graph (narrow passages mainly test feasibility, but §3.2.6 still applies).
6. **Ablation:** σ, mix ratio p, connection radius / k.

### 2.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Path feasibility in C_free; complexity of general motion planning (PSPACE-hard); why the hit probability is proportional to volume |
| §5 Correctness | (ε, α, β)-expansiveness and the PRM failure-probability bound; why **uniform samples must be mixed in** to keep probabilistic completeness |
| §5 Complexity | Cost per sample (1 vs. 2 vs. 3 collision checks) vs. hit rate; PRM connection O(n log n) with a kd-tree; union-find with near-constant amortised cost |
| §5 Analysis | **Analytic 2D probability** that a bridge test hits a corridor of width w as a function of σ; compare with uniform sampling (∝ w·d) |
| §7 Experiments | Samples and collision checks to solution vs. w (log scale); success rate vs. w under a fixed budget; 2D vs. 3D; σ and p sensitivity heat map |

**Experiment matrix:** 4 samplers × {2D, 3D} × ~6 widths × ≥ 50 seeds.

**Video:** A = PRM and expansiveness theory · B = Gaussian and bridge test + analytic vs. empirical hit rate · C = environments, results, 3D, extension.

### 2.4 Tasks & recommended outputs

**Owners:**
- **A** PRM + union-find + expansiveness.
- **B** Biased samplers + hit-probability analysis.
- **C** Environments (2D/3D), runner, statistics, extension.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; (w, d) grid; budgets | All | `docs/plan.md` |
| 1–2 | Passage generator (2D/3D, seeded); collision checker with counters | C | `core/env.py`, tests, environment figures |
| 2–3 | PRM + union-find + early stop; uniform sampler | A | `algorithms/prm.py`, `tests/test_unionfind.py` |
| 2–4 | Gaussian, bridge-test, hybrid samplers | B | `samplers/*.py` + tests (distribution sanity) |
| 3–4 | Expansiveness bound write-up; completeness argument for the mix | A | Report §5 |
| 3–5 | Analytic bridge-test probability (2D) + Monte Carlo validation | B | Report §5 + "analytic vs. empirical" figure |
| 4–6 | Main sweep over w; Wilcoxon tests; 2D vs. 3D | C | Tables, log-scale plots |
| 5–6 | Ablation over σ and p; visibility-graph gap; profiling | A, B | Heat map, gap table |
| 5–7 | *Bonus:* CVAE learned sampler or bandit sampler selection (UCB) | C | Report §8 |
| 6–8 | Roadmap animations; report; video; re-run | All | Deliverables |

---

## Topic 3 — Geometry-guided planning & Graphs of Convex Sets

> PDF: **Hard** · Score **3.85** (rank 2) · Verdict: high risk. Pick it only if someone in the team is comfortable with convex optimisation.

**Minimum requirements:** in 2D polygonal environments, implement
- (a) visibility graph + A\*;
- (b) convex or box decomposition + shortest path through convex sets (FPP, or GCS via Drake);
- (c) PRM\*.

Report path length, offline and online time, number of regions, and the optimality gap vs. (a).

### 3.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | GCS motion planning, Science Robotics 2023 ([arXiv:2205.04422](https://arxiv.org/abs/2205.04422)) · Shortest paths in GCS ([arXiv:2101.11565](https://arxiv.org/abs/2101.11565)) · FPP ([arXiv:2305.01072](https://arxiv.org/abs/2305.01072)) · Clique cover ([arXiv:2310.02875](https://arxiv.org/abs/2310.02875)) · GPU convex sets ([arXiv:2504.10783](https://arxiv.org/abs/2504.10783)) |
| Classic geometry | de Berg et al., *Computational Geometry* (visibility graphs, O(n² log n) rotational sweep) · Lozano-Pérez & Wesley 1979 |
| Code / tools | [drake.mit.edu](https://drake.mit.edu) (`pip install drake`; `GraphOfConvexSets`, with a `convex_relaxation` option) · [mpetersen94/gcs](https://github.com/mpetersen94/gcs) · [cvxgrp/fastpathplanning](https://github.com/cvxgrp/fastpathplanning) |
| Python | `shapely`, `networkx`, `cvxpy`, `pydrake` |
| Benchmarks | Your own generated 2D polygons; Drake / gcs examples |

### 3.2 Approach

1. **Environment generator:** random non-overlapping polygons inside a box (seeded), with n = total vertex count as the size parameter.
2. **(a) Visibility graph:** nodes are obstacle vertices + start + goal; edges via the rotational sweep (O(n² log n)), with a naive O(n³) version for cross-checking; A\* on top. This gives the exact optimum.
3. **(b) Convex decomposition:** axis-aligned "safe boxes" (FPP style), or a triangulation/trapezoidal decomposition. Build the GCS (vertex = convex set, edge = overlap). Solve the shortest path with **(i)** the MICP on small instances, **(ii)** the convex relaxation (lower bound) + rounding. Use pydrake or cvxpy.
4. **(c) PRM\*** with r_n = γ(log n / n)^(1/d).
5. **Metrics:** path length, offline time (decomposition / roadmap), online query time, number of regions, **gap vs. (a)**, and the relaxation gap (relaxed vs. rounded).
6. **Ablation:** number of regions vs. path quality; box vs. triangle decomposition; rounding strategy.

### 3.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Euclidean shortest path among polygons (polynomial in 2D); **shortest path in a GCS is NP-hard** (MICP); the structure of the formulation |
| §5 Correctness | Why shortest paths bend only at obstacle vertices (local-shortening argument); the relaxation gives a **lower bound**, so it certifies the gap; certifying infeasibility |
| §5 Complexity | Visibility graph O(n² log n) + A\*; GCS problem size vs. number of regions; PRM\* O(n log n) |
| §7 Experiments | Length / time / regions tables; gap vs. visibility graph; relaxation tightness; log–log offline time vs. n |

**Video:** A = visibility graph + proof · B = GCS formulation, NP-hardness, relaxation · C = PRM\*, comparison, region-count study.

### 3.4 Tasks & recommended outputs

**Owners:**
- **A** Visibility graph + A\*.
- **B** Decomposition + GCS (MICP / relaxation / rounding).
- **C** PRM\*, generator, runner, statistics.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; install and test pydrake on every machine (Linux/macOS) | All | Environment check log |
| 1–2 | Polygon generator + `shapely` collision; plotting | C | `core/polygons.py`, tests |
| 2–3 | Rotational-sweep visibility graph + naive cross-check + A\* | A | `algorithms/visgraph.py`, tests (exact path on toy maps) |
| 2–4 | Box / triangle decomposition + GCS graph construction | B | `algorithms/decompose.py`, region figures |
| 3–5 | GCS MICP + relaxation + rounding (pydrake or cvxpy) | B | `algorithms/gcs.py`, tightness table |
| 3–4 | PRM\* | C | `algorithms/prm_star.py` |
| 3–5 | Proofs: vertex-bending lemma, O(n² log n), NP-hardness of GCS, lower-bound certificate | A, B | Report §3, §5 |
| 4–6 | Main experiments; gap table; log–log offline time | C | Results tables and figures |
| 5–6 | Ablation: number of regions vs. quality | B | Pareto plot |
| 5–7 | *Bonus:* Bézier GCS with velocity limits or clique cover | B/A | Report §8 |
| 6–8 | Report, video, re-run | All | Deliverables |

---

## Topic 4 — Metaheuristics (ACO/GA/PSO) vs. heuristic search

> PDF: **Medium** · Score **1.80** (rank 11) · Verdict: safe. The grade depends on a critical, well-tested analysis.

**Minimum requirements:**
- Implement A\* (8-connected, octile), Theta\* and ≥ 1 metaheuristic (ACO or GA) on MovingAI grids (≥ 2 map families).
- Report path length, optimality gap vs. A\*, runtime, and nodes or objective evaluations.
- Use ≥ 30 runs for metaheuristics.

### 4.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Hart, Nilsson & Raphael 1968 (A\*) · Theta\* JAIR 2010 ([arXiv:1401.3843](https://arxiv.org/abs/1401.3843)) · JPS: Harabor & Grastien AAAI 2011 · Stützle & Dorigo, IEEE TEC 2002 (ACO convergence) · Wolpert & Macready 1997 (No Free Lunch) · SPSO ASOC 2021 ([arXiv:2104.10033](https://arxiv.org/abs/2104.10033)) |
| Code to cross-check | [PyThetaStar](https://pypi.org/project/pythetastar/) · [heuristic_search_any_angle](https://github.com/machine-solution/heuristic_search_any_angle) (A\*, Theta\*, Lazy Theta\*, Anya) · [duongpm/SPSO](https://github.com/duongpm/SPSO) |
| Benchmarks | [MovingAI grids](https://movingai.com/benchmarks/grids.html): `.map` + `.map.scen`. The scenario files list the **optimal octile lengths**, which validate your A\* for free |
| Theory | Russell & Norvig ch. 3 (A\* proofs); Dorigo & Stützle, *Ant Colony Optimization* (book) |

### 4.2 Approach

1. **MovingAI loader** (`.map`, `.scen`); 8-connected moves with corner-cutting rules matching MovingAI; octile heuristic.
2. **A\*** with a binary heap; validate against the scenario optimal lengths (it must match exactly).
3. **Theta\*** with Bresenham / supercover line-of-sight. Compute the **true any-angle optimum** with a visibility graph on small maps to show Theta\* is not optimal.
4. **JPS** (optional) to show the expansion savings.
5. **ACO** (and/or GA): ants build paths on the grid graph guided by pheromone and the heuristic η = 1/h; handle dead ends; budget = number of objective evaluations. GA variant: path encoding as a waypoint list, with repair.
6. **Fair comparison:** equal wall-time or evaluation budget; ≥ 30 seeds; report the **gap vs. A\*** and the success rate (metaheuristics can fail).
7. **Ablation:** α, β, ρ, number of ants; with vs. without the heuristic term; elitist vs. MMAS update.

### 4.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Grid shortest path (in P, O(\|E\| log \|V\|)); any-angle path; why metaheuristics are "unnecessary" for P problems, framed via **No Free Lunch** |
| §5 Correctness | A\* optimality with an admissible heuristic; at most one expansion per node with a consistent heuristic; **counterexample grid where Theta\* is not optimal**; ACO "convergence in value" (Stützle–Dorigo) vs. practical behaviour |
| §5 Complexity | A\* O(\|E\| log \|V\|); Theta\* adds line-of-sight cost O(L) per relaxation; ACO per generation O(m · L · deg) |
| §7 Experiments | Length, gap, runtime, expansions / evaluations on ≥ 2 families (e.g. mazes + rooms or game maps); convergence curves; parameter sensitivity; Wilcoxon tests |

**Video:** A = A\* (+ JPS) and proofs · B = Theta\* and counterexample · C = ACO/GA, convergence, NFL, results.

### 4.4 Tasks & recommended outputs

**Owners:**
- **A** A\* + JPS + proofs.
- **B** Theta\* + any-angle optimum + counterexample.
- **C** ACO/GA + runner + statistics.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; choose ≥ 2 map families; download maps | All | `docs/plan.md`, `data/fetch.sh` |
| 1–2 | MovingAI loader, grid graph, line-of-sight, path validator | B | `core/grid.py`, tests |
| 2–3 | A\* + validation vs. `.scen` optimal lengths | A | `algorithms/astar.py`, validation report (100% match) |
| 2–3 | Theta\* + visibility-graph optimum (small maps) | B | `algorithms/theta_star.py`, `bounds/anyangle_opt.py` |
| 3–4 | ACO (and/or GA) with an evaluation budget | C | `algorithms/aco.py`, tests |
| 3–4 | Proofs: A\* optimality, consistency, Theta\* counterexample figure | A, B | Report §5 |
| 4–5 | JPS (optional) + expansion comparison | A | `algorithms/jps.py` |
| 4–6 | Main experiments (30 seeds); gap table; convergence curves; Wilcoxon | C | Results tables and figures |
| 5–6 | Ablation α, β, ρ, ants; log–log runtime; profiling | C, A | Sensitivity heat maps |
| 5–7 | *Bonus:* A\*-guided ACO hybrid, or SPSO on a 3D DEM | C/B | Report §8 |
| 6–8 | Search animations (expanded nodes, ants); report; video; re-run | All | Deliverables |

---

## Topic 5 — Boustrophedon decomposition & CCPP as a GTSP

> PDF: **Medium–Hard** · Score **3.10** (rank 6) · Verdict: good theory. The geometry implementation is the main risk.

**Minimum requirements:**
- Implement boustrophedon decomposition for polygons with holes.
- Order the cells with (a) TSP (greedy + 2-opt) and (b) GTSP with a per-cell sweep direction.
- Report coverage, length, turns, overlap and computation time.

### 5.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Choset, Autonomous Robots 2000 (boustrophedon decomposition) · Galceran & Carreras, RAS 2013 (survey) · Bähnemann et al., FSR 2019 ([arXiv:1907.09224](https://arxiv.org/abs/1907.09224)) · CPP survey 2026 ([arXiv:2607.10649](https://arxiv.org/abs/2607.10649)) · Noon & Bean 1993 (GTSP → ATSP) · Toussaint 1983 (rotating calipers) |
| Code to cross-check | [ethz-asl/polygon_coverage_planning](https://github.com/ethz-asl/polygon_coverage_planning) (C++/ROS, ships test polygons) · [TrajGenPy](https://awesome.ecosyste.ms/projects/github.com%2Fkasperg3%2Ftrajgenpy) (Python bindings of that code) · [MathWorks polygonDecomposition](https://www.mathworks.com/help/nav/ref/polygondecomposition.html) (algorithm reference) |
| Python | `shapely`, `networkx`, `elkai` / `lkh` (LKH handles ATSP), `ortools` routing, `pulp` (ILP bound) |
| Benchmarks | Random polygons with holes (seeded); polygon_coverage_planning data |

**Gap:** I found no pure-Python boustrophedon decomposition that handles holes, so it has to be written.

### 5.2 Approach

1. **Polygon generator** with holes (seeded); n = number of vertices.
2. **Boustrophedon decomposition:** a sweep line over **critical points** (IN / OUT / middle events at vertices where connectivity changes), O(n log n) with a sorted event queue. Validate that the union of the cells equals the polygon and the cells don't overlap.
3. **Per-cell coverage:** zig-zag lanes spaced at the sensor width; count turns. Find the **optimal sweep direction** = perpendicular to the minimum width (rotating calipers on the convex hull, O(n)).
4. **Ordering (a):** TSP over the cells with a fixed direction; greedy + 2-opt.
5. **Ordering (b):** GTSP. Each cell is a cluster of candidate sweeps (directions × start corners). Use the **Noon–Bean transform → ATSP → LKH**, plus your own GA or LNS solver.
6. **Lower bounds:** ILP / Held–Karp for GTSP on small instances (≤ ~8 cells).
7. **Reproduction target:** the ~14% cost reduction of E-GTSP vs. single-direction sweeping reported by Bähnemann et al.
8. **Ablation:** number of candidate directions per cell; lane width; ordering solver.

### 5.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | CCPP on a polygon with holes; GTSP definition; **GTSP is NP-hard** (generalises TSP); Noon–Bean reduction |
| §5 Correctness | Decomposition validity (cells partition the free space); completeness of zig-zag coverage per cell; correctness of the minimum-width direction |
| §5 Complexity | Sweep line O(n log n); number of cells O(n); rotating calipers O(n); 2-opt O(k²) per pass; transformed ATSP size |
| §7 Experiments | Coverage, length, turns, overlap, time; TSP vs. GTSP; gap vs. ILP on small instances; log–log time vs. n |

**Video:** A = decomposition · B = sweep patterns and calipers · C = GTSP ordering and results.

### 5.4 Tasks & recommended outputs

**Owners:**
- **A** Sweep-line decomposition.
- **B** Per-cell sweep + rotating calipers + coverage metrics.
- **C** TSP/GTSP ordering + Noon–Bean + ILP bound + runner.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; polygon generator spec | All | `docs/plan.md` |
| 1–2 | Polygon generator + metrics (coverage via `shapely` buffer union, overlap, turns) | B | `core/metrics.py`, tests |
| 2–4 | Boustrophedon decomposition with holes + validation tests | A | `algorithms/bcd.py`, `tests/test_bcd.py`, cell figures |
| 2–3 | Zig-zag generator + rotating calipers | B | `algorithms/sweep.py`, tests |
| 3–4 | TSP ordering (greedy + 2-opt) | C | `algorithms/tsp_order.py` |
| 3–5 | GTSP model + Noon–Bean → ATSP → LKH; own GA/LNS | C | `algorithms/gtsp.py` |
| 3–5 | Proofs and complexity (sweep, calipers, GTSP NP-hard, Noon–Bean) | A, B, C | Report §3, §5 |
| 4–6 | Main experiments; ILP gap on small instances; reproduce the ~14% | C | Tables + figures |
| 5–6 | Ablation: number of directions, lane width; profiling | B | Ablation table |
| 5–7 | *Bonus:* compare metaheuristic GTSP solvers, or real field polygons | C/A | Report §8 |
| 6–8 | Coverage animations; report; video; re-run | All | Deliverables |

---

## Topic 6 — Grid-based CCPP: STC, Wavefront, BA\* & turn reduction

> PDF: **Medium** · Score **1.65** (rank 12, the easiest) · Verdict: lowest risk. **Add the turn-minimizing extension** so it stands out.

**Minimum requirements:**
- Implement STC, Wavefront and BA\* on ≥ 2 map types (rooms, mazes) at several resolutions.
- Report coverage, length, turns, overlap and runtime.

### 6.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Gabriely & Rimon, AMAI 2001 (STC, Spiral-STC) · Zelinsky et al. 1993 (wavefront / distance-transform coverage) · Viet et al., Applied Intelligence 2013 (BA\*) · Arkin, Fekete & Mitchell, Comput. Geom. 2000 (milling NP-hard; approximation) · TMSTC\* RA-L 2023 ([arXiv:2212.02231](https://arxiv.org/abs/2212.02231)) · Galceran & Carreras 2013 (survey) |
| Python code to cross-check | [PythonRobotics coverage planners](https://atsushisakai.github.io/PythonRobotics/modules/5_path_planning/coverage_path/coverage_path.html) (Spiral-STC, wavefront, grid sweep) · [18alantom/CoveragePathPlanning](https://github.com/18alantom/CoveragePathPlanning) · [jimazeyu/spanning_tree_coverage](https://relatedrepos.com/gh/jimazeyu/spanning_tree_coverage) |
| C++ reference | [CourierLo/TMSTC-Star](https://github.com/CourierLo/TMSTC-Star) |
| Benchmarks | [MovingAI grids](https://movingai.com/benchmarks/grids.html): rooms, mazes (downsampled) · floor plans · seeded random grids |
| Python | `numpy`, `scipy.ndimage`, `networkx` (MST, bipartite matching), `pulp` / `ortools` |

### 6.2 Approach

1. **Maps:** MovingAI room and maze maps downsampled to 32², 64², 128² (+ seeded random grids). Split the instances into tuning and reporting sets.
2. **Shared metrics:**
   * coverage %;
   * path length;
   * **turns** (90° = 1, 180° = 2, or report both);
   * overlap % (revisits / free cells);
   * runtime; peak memory.

   Add a path validator (4-connected moves, never entering obstacles).
3. **STC:** coarsen to 2×2 cells; build a spanning tree on the free coarse cells (DFS / Prim); circumnavigate it. Handle **partially occupied coarse cells** by marking them blocked and counting the missed fine cells.
4. **Wavefront:** BFS distance transform from the goal; greedy descent to the unvisited neighbour with the highest distance; explicit tie-break policy.
5. **BA\*:** boustrophedon motion until blocked; detect backtracking points; A\* to the best backtracking point; repeat until none are left.
6. **Lower bounds for the optimality gap:**
   * Length ≥ #free cells − 1.
   * **Turns:** a lower bound from the minimum number of axis-parallel segments covering all free cells (bipartite min vertex cover via König → `networkx` matching).
   * An ILP for minimum length and turns on ≤ 8×8 grids.
7. **Scenarios with randomness:** STC and Wavefront are deterministic, so randomise the start cell and tie-breaks (≥ 30 seeds) to get distributions.
8. **Extension (strongly recommended):** a **turn-minimizing spanning tree** (TMSTC\* idea: weight tree edges to favour straight runs, or run a GA over spanning trees). Compare turns against plain STC.

### 6.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Grid CCPP (input: occupancy grid, start; output: closed or open walk; objectives: length, turns); **milling / lawn mowing is NP-hard** (Arkin et al. 2000) and the approximation idea |
| §5 Correctness | **STC covers every cell exactly once** (proof via circumnavigation of the spanning tree); characterisation of the cells missed with partial coarse cells; Wavefront and BA\* completeness on connected grids |
| §5 Complexity | STC O(N); Wavefront O(N) BFS + O(N) walk; BA\* = number of backtracks × A\* cost O(N log N) |
| §5 Design | How the spanning-tree structure determines the number of turns: the motivation for the extension |
| §7 Experiments | Metrics per map family and resolution; log–log runtime vs. N (expected slope ≈ 1); gap to bounds; ablation (tree type, tie-break, backtrack selection); Wilcoxon tests |

**Video:** A = STC + proof + turns · B = problem, NP-hardness, Wavefront, bounds · C = BA\* + experiments.

### 6.4 Tasks & recommended outputs

**Owners:**
- **A** (leader) STC + turn-minimizing extension.
- **B** Wavefront + NP-hardness + lower bounds/ILP.
- **C** (integrator) BA\* + runner + statistics + reproducibility.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; download and downsample maps; tuning/reporting split | All | `docs/plan.md`, `maps/`, `data/fetch.sh` |
| 1–2 | Metrics + path validator + unit tests on hand-made 4×4 grids | C | `core/metrics.py`, `tests/test_metrics.py` |
| 2–3 | STC (coarse grid, tree, circumnavigation, partial cells) | A | `algorithms/stc.py`, tests (each cell exactly once) |
| 2–3 | Wavefront (distance transform, descent, tie-break) | B | `algorithms/wavefront.py`, tests |
| 2–4 | BA\* (boustrophedon motion + backtracking + A\*) | C | `algorithms/bastar.py`, tests |
| 2–3 | Report §3: formulation, NP-hardness of milling | B | Report draft §3 |
| 3–4 | Proofs: STC exact cover + missed cells; complexity of all three | A, B, C | Report §5 |
| 3–4 | Lower bounds (length, König segment bound) + ILP on ≤ 8×8 | B | `bounds/`, gap table |
| 4–5 | Main experiments (≥ 2 families × ≥ 3 resolutions × ≥ 30 seeds) | C | `results/main.csv`, box plots, p-values |
| 5 | Scaling log–log + profiling | C | Scaling figure, profiler table |
| 5–6 | Ablations: tree type, tie-break, backtrack rule | A, B, C | Ablation tables |
| 5–7 | **Extension:** turn-minimizing spanning tree (TMSTC\* idea / GA over trees) | A | Report §8, "turns: STC vs. TM-STC" figure |
| 6–7 | Side-by-side coverage animations | All | mp4 per algorithm |
| 7–8 | Report, video, clean re-run, submit | All | Deliverables |

---

## Topic 7 — 3D coverage / inspection: viewpoints + set cover + TSP

> PDF: **Hard** · Score **3.45** (rank 5) · Verdict: **the most doable "Hard" topic**. The theory is classic. The risk is 3D visibility code.

**Minimum requirements:**
- Use a small mesh or voxel model + a camera with a field of view, and random candidate viewpoints.
- Solve set cover by greedy and by ILP.
- Build the tour by nearest neighbour + 2-opt and by LKH.
- Report coverage, number of viewpoints, tour length and time.

### 7.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Bircher et al., Autonomous Robots 2016 (structural inspection planner) · FC-Planner ICRA 2024 ([arXiv:2309.13882](https://arxiv.org/abs/2309.13882)) · Chvátal 1979 (greedy set cover H(n)) · Christofides 1976 · Helsgaun, LKH-3 ([webhotel4.ruc.dk/~keld/research/LKH-3](http://webhotel4.ruc.dk/~keld/research/LKH-3/)) |
| Code to cross-check | [ethz-asl/StructuralInspectionPlanner](https://github.com/ethz-asl/StructuralInspectionPlanner) (C++/ROS, ships meshes) · [HKUST-Aerial-Robotics/FC-Planner](https://github.com/HKUST-Aerial-Robotics/FC-Planner) (C++) |
| Python | `trimesh` (mesh loading, ray casting), `open3d` (visualisation), `pulp` / `ortools` (ILP set cover), `elkai` (LKH), `networkx` (Christofides, MST) |
| Benchmarks | Structures shipped with StructuralInspectionPlanner and FC-Planner; simple primitives (box, cylinder, bridge) for debugging |
| Theory | Vazirani, *Approximation Algorithms* ch. 2 (set cover) and ch. 3 (TSP); CLRS ch. 35 |

### 7.2 Approach

1. **Model:** load a small mesh; sample surface points (or use faces) as the elements to cover. Start with primitives, then use a benchmark structure.
2. **Camera model:** range [d_min, d_max], FOV cone, maximum incidence angle, **occlusion via ray casting** (`trimesh.ray`).
3. **Candidate viewpoints:** random positions offset along the surface normals, collision-free (not inside the mesh), oriented toward the surface. This builds the **visibility matrix** (viewpoint × element).
4. **Set cover:** greedy (H(n)-approximation) vs. **ILP** (optimal on small instances) with `pulp`.
5. **Tour:** distances (Euclidean if the segment is collision-free, otherwise A\* in a voxel grid); nearest neighbour + 2-opt vs. Christofides vs. LKH (`elkai`).
6. **Two-stage error:** compare the two-stage result with a joint heuristic, e.g. a coverage-aware tour cost or a GA over the selection + tour, to estimate the cost of separating the stages (vs. TSP with neighbourhoods).
7. **Ablation:** number of candidates, incidence-angle threshold, sampling density.

### 7.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Inspection = set cover (choose viewpoints) + TSP (connect them); **both NP-hard**; TSP with neighbourhoods |
| §5 Correctness | **Greedy set cover ≤ H(n) ≤ ln n + 1** (proof); metric TSP approximations: double tree ≤ 2, Christofides ≤ 1.5; the 2-opt local optimum |
| §5 Complexity | Visibility matrix O(V · E · ray-cast cost); greedy O(V · E) naive or with a lazy heap; 2-opt O(n²) per pass |
| §5 Analysis | Error from the two-stage split vs. a joint formulation |
| §7 Experiments | Coverage %, number of viewpoints (greedy vs. ILP gap), tour length (NN + 2-opt vs. LKH vs. Christofides), time; scaling vs. number of candidates; Wilcoxon over random candidate sets (≥ 30 seeds) |

**Video:** A = visibility model + 3D demo · B = set cover proofs + ILP gap · C = TSP tours + overall results.

### 7.4 Tasks & recommended outputs

**Owners:**
- **A** Mesh, camera, visibility, candidates, coverage evaluation.
- **B** Set cover (greedy + ILP) + proof.
- **C** Tour (NN + 2-opt, Christofides, LKH) + runner + statistics.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; pick 2–3 meshes; test `trimesh` ray casting | All | `docs/plan.md`, mesh list |
| 1–3 | Camera model + occlusion + candidate sampler + visibility matrix | A | `core/visibility.py`, tests on a cube (known visibility) |
| 2–3 | Greedy set cover + ILP | B | `algorithms/setcover.py`, tests |
| 2–4 | Distance matrix (collision-aware) + NN + 2-opt + Christofides + LKH | C | `algorithms/tour.py`, tests |
| 3–4 | Proofs: H(n), TSP approximations, 2-opt complexity | B, C | Report §5 |
| 4–6 | Main experiments; greedy vs. ILP gap; tour comparison; scaling | C | Tables + figures |
| 5–6 | Ablation: number of candidates, incidence angle; profiling (ray casting dominates?) | A | Ablation table, profiler chart |
| 5–7 | *Bonus:* joint GA/ACO over viewpoints + tour, or partially reproduce FC-Planner | B | Report §8 |
| 6–8 | 3D fly-through animation (`open3d` / `matplotlib`); report; video; re-run | All | Deliverables |

---

## Topic 8 — Online CCPP in unknown environments

> PDF: **Hard** · Score **3.85** (rank 2) · Verdict: high risk. You need a simulator plus competitive analysis.

**Minimum requirements:**
- Simulate a grid with a sensor of radius r.
- Implement online boustrophedon + backtracking and ε\* (simplified).
- Run on ≥ 20 random maps.
- Report coverage over time, length, overlap, turns and time per step.

### 8.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Song & Gupta, T-RO 2018 (ε\*) · Viet et al. 2013 (BA\*) · Gabriely & Rimon, Comput. Geom. 2003 (online STC and its competitive result) · C\* T-RO 2026 ([arXiv:2505.13782](https://arxiv.org/abs/2505.13782)) · TRACE 2026 ([arXiv:2609.21777](https://arxiv.org/abs/2609.21777)) · Jonnarth et al., ICML 2024 ([arXiv:2306.16978](https://arxiv.org/abs/2306.16978)) |
| Theory | Borodin & El-Yaniv, *Online Computation and Competitive Analysis* (competitive ratio basics) |
| Code | No public ε\* code. Offline STC in [PythonRobotics](https://atsushisakai.github.io/PythonRobotics/modules/5_path_planning/coverage_path/coverage_path.html) for cross-checking the offline reference |
| Python | `numpy`, `scipy.ndimage`, `gymnasium` + `stable-baselines3` (RL extension) |
| Benchmarks | Seeded random maps + indoor maps (MovingAI rooms); identical sensor settings for all methods |

### 8.2 Approach

1. **Simulator:** a hidden ground-truth grid; the robot's belief map (unknown / free / obstacle / covered); a sensor of radius r reveals cells each step; a step-time profiler.
2. **Online boustrophedon + backtracking (BA\*-style)** on the known part of the map; A\* through known free cells to the next backtracking point.
3. **ε\* (simplified):** a multi-resolution potential field over unknown and uncovered cells; the robot follows the highest-potential target.
4. **Baseline / reference:** online Spiral-STC (it has a known competitive result) and the **offline optimum reference** (offline STC/BA\* on the known map), used to compute the online/offline ratio.
5. **Adversarial maps:** construct maps that force long backtracking (e.g. comb or spiral shapes) to illustrate worst-case ratios.
6. **Metrics:** coverage vs. time curves (median + IQR), length, overlap, turns, time per step, on ≥ 20 maps × several seeds.
7. **Ablation:** sensor radius r; backtracking-point selection rule; ε\* resolution levels.

### 8.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Online CCPP; competitive ratio definition; the offline problem is NP-hard (milling) |
| §5 Correctness | **Proof of complete coverage on a finite connected grid** (backtracking list shrinks; termination); the online STC competitive result |
| §5 Complexity | Per-step update cost (sensor update O(r²), backtracking search, A\*); worst-case total |
| §5 Analysis | Adversarial maps and the observed vs. theoretical ratio |
| §7 Experiments | Coverage over time; online/offline ratio distribution; turns and overlap; per-step time; sensitivity to r |

**Video:** A = simulator + online BA\* · B = ε\* · C = competitive analysis, adversarial maps, results.

### 8.4 Tasks & recommended outputs

**Owners:**
- **A** Simulator + online boustrophedon/backtracking.
- **B** ε\* simplified.
- **C** Online Spiral-STC + offline reference + competitive analysis + runner.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; simulator API spec | All | `docs/plan.md` |
| 1–2 | Simulator (hidden map, belief, sensor, logging) + tests | A | `sim/`, `tests/test_sim.py` |
| 2–4 | Online boustrophedon + backtracking + A\* | A | `algorithms/online_ba.py` |
| 2–4 | ε\* (multi-resolution potential) | B | `algorithms/eps_star.py` |
| 3–4 | Online Spiral-STC + offline reference | C | `algorithms/online_stc.py`, `bounds/offline.py` |
| 3–5 | Completeness proof; competitive analysis; adversarial maps | C, A | Report §5 + adversarial map figures |
| 4–6 | Main experiments on ≥ 20 maps; coverage-time curves; ratio stats | C | Tables + figures |
| 5–6 | Ablation r and backtracking rule; per-step profiling | B | Ablation table |
| 5–7 | *Bonus:* RL agent (`stable-baselines3`) or energy constraints (ε\*+) | B | Report §8 |
| 6–8 | Exploration animations (belief + path); report; video; re-run | All | Deliverables |

---

## Topic 9 — Optimal & bounded-suboptimal MAPF: CBS, ECBS, EECBS

> PDF: **Medium–Hard** · Score **2.95** (rank 7) · Verdict: the best topic for proofs. Plan the compute budget early.

**Minimum requirements:**
- Implement CBS (space-time A\*) and ECBS or EECBS (w = 1.01–1.2).
- Use MovingAI MAPF (≥ 3 maps) with increasing agent counts and 25 scenarios per level.
- Report success rate (60 s timeout), runtime, sum of costs and suboptimality.

### 9.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Sharon et al., AIJ 2015 (CBS) · Barer et al., SoCS 2014 (ECBS) · EECBS AAAI 2021 ([arXiv:2010.01367](https://arxiv.org/abs/2010.01367)) · Stern et al., SoCS 2019 ([arXiv:1906.08291](https://arxiv.org/abs/1906.08291)): definitions and benchmark · Yu & LaValle 2013 (NP-hardness) · Boyarski et al. 2015 (ICBS: prioritising conflicts, bypass) · Li et al. 2019 (WDG heuristic), 2021 (symmetry reasoning) |
| Python code to cross-check | [Stepan-Makarenko/Multi-agent-pathfinding-CBS-ICBS](https://www.github.com/Stepan-Makarenko/Multi-agent-pathfinding-CBS-ICBS) (reads MovingAI files) · [kunaal-gupta/Multiagent-Pathfinding-CBS](https://github.com/kunaal-gupta/Multiagent-Pathfinding-CBS) |
| C++ reference | [Jiaoyang-Li/EECBS](https://github.com/Jiaoyang-Li/EECBS) (use its numbers for comparison) |
| Benchmarks | [MovingAI MAPF](https://movingai.com/benchmarks/mapf/index.html): 33 maps in 7 families (empty, random, maze, room, warehouse, game, city), **25 "even" + 25 "random" scenarios per map**, bulk zips (`mapf-map.zip`, `mapf-scen-*.zip`) |
| Python | `heapq`, `numba` (low-level inner loop), `multiprocessing` (scenarios in parallel) |

**Gap:** I found no maintained Python ECBS, so the team writes its own.

### 9.2 Approach

1. **Loader** for `.map` + `.scen`; the first k rows of a scenario give k agents.
2. **Space-time A\*** with vertex and edge constraints, a reservation table, goal-holding constraints and a precomputed true-distance heuristic (BFS per goal).
3. **CBS:** the high-level constraint tree (best-first on sum of costs); conflict detection; splitting on the first conflict. Then add **conflict prioritisation and bypass** (ICBS) as a design ablation.
4. **ECBS:** focal search at both levels with weight w (secondary heuristic = number of conflicts). Optionally **EECBS** with explicit estimation.
5. **Experiments:**
   * ≥ 3 maps (e.g. `empty-32-32`, `random-32-32-20`, `warehouse-10-20-10-2-1`);
   * agent counts increased in steps;
   * 25 scenarios per level;
   * 60 s timeout.
6. **Compute plan:** worst case ≈ 25 scenarios × ~10 levels × 3 maps × 3 configs × 60 s ≈ 37 h, so run in parallel with `multiprocessing` and stop a level once its success rate reaches 0.
7. **Lower bound:** the sum of individual shortest paths, or the root-node LB of CBS. Suboptimality = cost / LB.
8. **Ablation:** w ∈ {1.01, 1.05, 1.1, 1.2}; ICBS enhancements on/off.

### 9.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | MAPF (graph, k agents, vertex and edge conflicts, sum of costs / makespan); **optimal MAPF is NP-hard** (Yu & LaValle 2013) |
| §5 Correctness | CBS completeness and optimality (constraint splitting preserves optimal solutions); **why focal search gives cost ≤ w · optimal** |
| §5 Complexity | Constraint-tree size (exponential in the number of conflicts); low-level A\* in the space-time graph; memory |
| §5 Design | Enhancements (prioritisation, bypass, symmetry) as algorithm-design techniques |
| §7 Experiments | Success rate vs. k; runtime CDF; sum of costs; suboptimality vs. w; comparison with the EECBS paper using language-independent metrics (high-level node counts) |

**Video:** A = space-time A\* + CBS + proofs · B = ECBS/EECBS + w bound · C = benchmark pipeline, results, ablation.

### 9.4 Tasks & recommended outputs

**Owners:**
- **A** Space-time A\* + CBS (+ ICBS).
- **B** ECBS / EECBS.
- **C** Loader, validator, parallel runner, statistics, ablation.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; download maps and scenarios; compute budget | All | `docs/plan.md`, `data/fetch.sh` |
| 1–2 | Loader + solution validator (conflict checker) + tests | C | `core/mapf_io.py`, `core/validate.py`, tests |
| 2–3 | Space-time A\* with constraints + BFS heuristic | A | `algorithms/st_astar.py` + tests |
| 3–4 | CBS (+ prioritisation, bypass) | A | `algorithms/cbs.py`, tests (optimal on tiny instances, checked by brute force) |
| 3–5 | ECBS focal search (both levels); EECBS optional | B | `algorithms/ecbs.py` |
| 3–5 | Proofs: NP-hardness citation, CBS optimality, w bound | A, B | Report §3, §5 |
| 3–4 | Parallel runner with a 60 s timeout, CSV logging | C | `scripts/run_mapf.py` |
| 4–6 | Main runs (3 maps × levels × 25 scenarios); success curves | C | Tables + figures |
| 5–6 | Ablation: w sweep, ICBS on/off; profiling (low level vs. high level) | B, A | Ablation table, profiler chart |
| 5–7 | *Bonus:* WDG heuristic or symmetry reasoning; k-robust variant | A | Report §8 |
| 6–8 | Agent animations; report; video; re-run | All | Deliverables |

---

## Topic 10 — Large-scale MAPF: PIBT, LaCAM\* and Large Neighborhood Search

> PDF: **Hard** · Score **3.75** (rank 4) · Verdict: high compute risk in Python.

**Minimum requirements:**
- Implement PIBT plus LaCAM or a simplified LNS.
- Compare with EECBS on ≥ 2 maps with 100–1,000 agents.
- Report success rate, runtime, sum of costs / lower bound, and solution quality over time.

### 10.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | PIBT AIJ 2022 ([arXiv:1901.11282](https://arxiv.org/abs/1901.11282)) · LaCAM\* IJCAI 2023 ([arXiv:2305.03632](https://arxiv.org/abs/2305.03632)) · Engineering LaCAM\* AAMAS 2024 · MAPF-LNS2 AAAI 2022 · Li et al. IJCAI 2021 (MAPF-LNS) · LLLG 2026 ([arXiv:2605.16855](https://arxiv.org/abs/2605.16855)) |
| Python code to cross-check | [Kei18/pypibt](https://github.com/Kei18/pypibt) (minimal Python PIBT) · `Kei18/py-lacam` (minimal Python LaCAM\*) |
| C++ reference | [Kei18/lacam3](https://github.com/Kei18/lacam3) · [Jiaoyang-Li/MAPF-LNS2](https://github.com/Jiaoyang-Li/MAPF-LNS2) · [Jiaoyang-Li/EECBS](https://github.com/Jiaoyang-Li/EECBS) (run as an external binary for the baseline) |
| Benchmarks | [MovingAI MAPF](https://movingai.com/benchmarks/mapf/index.html): warehouse, game and city maps (up to ~1,000 agents per scenario) |
| Python | `numpy` (distance tables), `numba`, `multiprocessing` |

### 10.2 Approach

1. **Distance tables:** BFS per goal as a `numpy` array (memory = agents × cells; analyse it).
2. **PIBT:** priority + priority inheritance + backtracking, one timestep at a time. Show a **counterexample where PIBT fails** (incompleteness).
3. **LaCAM:** lazy search over configurations with PIBT as the successor generator and low-level constraint trees. **LaCAM\***: keep searching to refine (anytime, eventually optimal).
4. **Simplified LNS:** initial solution from PIBT or prioritised planning; destroy strategies (random agents, agent-based, map-based); repair with prioritised space-time A\*; **adaptive destroy selection** (ALNS roulette).
5. **Baseline:** the EECBS C++ binary on the same instances. Compare via language-independent measures and state the language difference.
6. **Lower bound:** sum of individual shortest paths; report sum of costs / LB over time.
7. **Ablation:** LNS neighbourhood size; destroy-heuristic mix; PIBT tie-breaking.

### 10.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | MAPF at scale; NP-hardness of the optimal version; feasibility is polynomial on graphs (Kornhauser et al. 1984) |
| §5 Correctness | PIBT reachability (with conditions) and why it is **incomplete**; **LaCAM completeness**; LaCAM\* eventual optimality |
| §5 Complexity | PIBT per step O(k · deg) + backtracking; LaCAM configuration search; LNS neighbourhood size vs. cost per iteration |
| §7 Experiments | Success rate vs. k (100–1,000); runtime; SoC/LB vs. time (anytime curves); comparison with EECBS |

**Video:** A = PIBT · B = LaCAM / LaCAM\* · C = LNS + large-scale results.

### 10.4 Tasks & recommended outputs

**Owners:**
- **A** PIBT + incompleteness counterexample.
- **B** LaCAM / LaCAM\* + completeness proof.
- **C** LNS + EECBS harness + runner.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; build and test the EECBS binary; download maps | All | `docs/plan.md` |
| 1–2 | Loader, distance tables, validator | C | `core/`, tests |
| 2–3 | PIBT (+ numba) | A | `algorithms/pibt.py`, tests |
| 3–5 | LaCAM, then LaCAM\* | B | `algorithms/lacam.py` |
| 3–5 | LNS with adaptive destroy | C | `algorithms/lns.py` |
| 3–5 | Proofs: PIBT incompleteness, LaCAM completeness, LaCAM\* optimality | A, B | Report §5 |
| 4–6 | Main experiments, 100–1,000 agents; anytime curves | C | Tables + figures |
| 5–6 | Ablation: neighbourhood size, destroy mix; profiling | C, A | Ablation tables |
| 5–7 | *Bonus:* lifelong MAPF (throughput) or a new destroy heuristic | A/B | Report §8 |
| 6–8 | Large-swarm animations; report; video; re-run | All | Deliverables |

---

## Topic 11 — Multi-robot CCPP: partitioning + STC and min-max tree cover ⭐ recommended

> PDF: **Medium–Hard** · Score **2.65** (rank 9) · Verdict: **best balance of ambition and feasibility.**

**Minimum requirements:**
- Implement DARP + STC and a partitioning baseline (Voronoi or k-means).
- Use k = 2–8 robots on ≥ 3 maps.
- Report makespan, total length, workload balance, coverage, turns and runtime.

### 11.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Kapoutsis et al., JIRS 2017 (DARP) · Gabriely & Rimon 2001 (STC) · Even et al., ORL 2004 (min-max tree cover; constant-factor approximation) · Tang & Ma, RA-L 2023 ([arXiv:2306.17609](https://arxiv.org/abs/2306.17609)) · LS-MCPP ([arXiv:2411.01707](https://arxiv.org/abs/2411.01707)) · TMSTC\* ([arXiv:2212.02231](https://arxiv.org/abs/2212.02231)) |
| Python code to cross-check | [alice-st/DARP](https://github.com/alice-st/DARP) (official Python) · [oelin/darpy](https://github.com/oelin/darpy) (bug-fixed, refactored fork) · [reso1/LS-MCPP](https://github.com/reso1/LS-MCPP) (**Python**; `data/` holds grid maps and MCPP instances) · [18alantom/CoveragePathPlanning](https://github.com/18alantom/CoveragePathPlanning) (STC + DARP) |
| Benchmarks | LS-MCPP instances · downsampled [MovingAI grids](https://movingai.com/benchmarks/grids.html) · seeded random start positions |
| Python | `numpy`, `scipy` (distance transforms, `cdist`), `scikit-learn` (k-means), `networkx` (MST, connectivity), `pulp` / `ortools` (MIP lower bound) |

### 11.2 Approach

1. **Maps:** ≥ 3 maps (e.g. empty, rooms, maze or warehouse), downsampled. Start positions are seeded (≥ 30 seeds per (map, k)).
2. **Baseline partitions:**
   * **Voronoi** by geodesic (BFS) distance from each robot;
   * **k-means** on free cells, plus a **connectivity repair** step (reassign disconnected fragments).
3. **DARP:** iterative re-weighting of the distance matrices until the regions are balanced and connected. Track convergence (iterations, balance error); handle non-convergence with a cap + fallback. Implement it yourselves; use alice-st/darpy only to cross-check.
4. **STC per region:** coarse 2×2 grid inside each region; spanning tree; circumnavigation; each robot's path starts at its position.
5. **Metrics:**
   * makespan (max path length);
   * total length;
   * **balance** (max/mean, std);
   * coverage %;
   * turns;
   * runtime;
   * remaining conflicts (overlaps between regions).
6. **Lower bound for the optimality gap:** makespan ≥ max(⌈free cells / k⌉ − 1, max over cells of the minimum distance to the nearest robot). Add a **MIP for min-max rooted tree cover** on small grids (≤ 12×12, k ≤ 3).
7. **Ablation:** DARP parameters (step size, connectivity weight); partition method; STC tree type (DFS vs. turn-aware).
8. **Extension:** local search / ALNS that moves boundary cells between regions to reduce makespan; partly reproduce LS-MCPP; heterogeneous robot speeds.

### 11.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Multi-robot CCPP (grid, k start cells; min-max objective); **min-max (rooted) tree cover is NP-hard by reduction from Partition** (give the sketch) |
| §5 Correctness | **The tour around a tree has length ≤ 2 × the tree weight**; the constant-factor approximation idea (Even et al. 2004); STC per-region coverage; DARP convergence conditions and failure modes |
| §5 Complexity | DARP per iteration O(k · N); number of iterations empirically; STC O(N); Voronoi O(k · N) BFS |
| §7 Experiments | Makespan, total length, balance, coverage, turns, runtime vs. k = 2–8 on ≥ 3 maps; gap vs. LB / MIP; log–log runtime vs. N; DARP convergence statistics; Wilcoxon (DARP vs. Voronoi vs. k-means) |

**Video:** A = problem, NP-hardness, DARP · B = baselines + approximation theory + bounds · C = STC + results + extension.

### 11.4 Tasks & recommended outputs

**Owners:**
- **A** (leader) DARP + convergence analysis.
- **B** Voronoi/k-means baselines + NP-hardness + approximation + bounds/MIP.
- **C** (integrator) STC per region + metrics + runner + extension.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; choose ≥ 3 maps; download LS-MCPP instances; seeds | All | `docs/plan.md`, `data/fetch.sh` |
| 1–2 | Grid loader/downsampler; metrics (makespan, balance, coverage, turns, overlap); path validator | C | `core/`, `tests/test_metrics.py` |
| 2–3 | Voronoi (geodesic) + k-means + connectivity repair | B | `algorithms/partition_baselines.py`, tests (regions connected, disjoint, complete) |
| 2–4 | DARP (own implementation) + convergence logging | A | `algorithms/darp.py`, tests, convergence plots |
| 2–3 | STC per region (reuses the coarse-grid logic) | C | `algorithms/stc.py`, tests (exact cover) |
| 3–4 | NP-hardness reduction from Partition; 2× tree-tour lemma; approximation idea | B | Report §3, §5 |
| 3–4 | DARP complexity and convergence conditions | A | Report §5 |
| 4–5 | Lower bounds + MIP for small instances | B | `bounds/`, gap table |
| 4–6 | Main experiments: k = 2–8 × ≥ 3 maps × ≥ 30 seeds | C | `results/*.csv`, box plots, Wilcoxon table |
| 5–6 | Scaling log–log; profiling (DARP iterations dominate?); ablations | A, C | Figures + ablation tables |
| 5–7 | **Extension:** ALNS boundary-cell refinement (or partial LS-MCPP) | C (+A) | Report §8, before/after makespan |
| 6–7 | Multi-robot coverage animations (one colour per robot) | All | mp4 |
| 7–8 | Report, video, clean re-run, submit | All | Deliverables |

---

## Topic 12 — Multi-robot motion planning in continuous space

> PDF: **Hard** · Score **4.20** (rank 1, the hardest) · Verdict: avoid unless the team already knows sampling-based planning well.

**Minimum requirements:**
- Use a 2D environment with disc-shaped robots, 2–8 robots.
- Implement prioritised planning (fixed and random order) and dRRT or dRRT\*.
- Use ≥ 30 runs.
- Report success rate, sum of costs / makespan and runtime vs. number of robots.

### 12.1 Finding resources

| Type | Resource |
|---|---|
| Core papers | Hopcroft, Schwartz & Sharir 1984 (PSPACE-hardness) · Čáp et al. 2015 (prioritised planning, well-formed infrastructures) · dRRT\* Autonomous Robots 2020 ([arXiv:1903.00994](https://arxiv.org/abs/1903.00994)) · ST-RRT\* IROS 2022 ([arXiv:2203.02176](https://arxiv.org/abs/2203.02176)) · ST-GCS ([arXiv:2503.00583](https://arxiv.org/abs/2503.00583)) · Search-based ST-GCS 2026 ([arXiv:2607.00444](https://arxiv.org/abs/2607.00444)) · MMD ICLR 2025 ([arXiv:2410.03072](https://arxiv.org/abs/2410.03072)) |
| Code / tools | OMPL (includes ST-RRT\*; `pip install ompl`) · [sites.google.com/view/stgcs](https://sites.google.com/view/stgcs) · `pip install drake` (ST-GCS extension) |
| Python | `numpy`, `shapely`, `scipy.spatial.cKDTree`, `networkx` |
| Benchmarks | Your own 2D environments: random obstacles, corridors, **position swaps** (seeded) |

### 12.2 Approach

1. **Environment and collision:** disc robots; robot–obstacle checks via `shapely`; **robot–robot continuous collision** between two linearly moving discs (closed-form minimum distance).
2. **Per-robot roadmaps** (PRM) shared by both methods.
3. **Prioritised planning:** each robot plans in space-time (ST-RRT\* via OMPL, or your own space-time A\* on the roadmap) against the trajectories of higher-priority robots; fixed vs. random order (with restarts).
4. **dRRT / dRRT\*:** an implicit tensor-product roadmap; expansion via the direction oracle; dRRT\* rewiring for asymptotic optimality.
5. **Scenarios:** random obstacles, narrow corridors, swaps; 2–8 robots; ≥ 30 seeds.
6. **Lower bound:** the sum of individual shortest paths (ignoring the other robots), giving a gap for sum of costs and makespan.
7. **Incompleteness demo:** a corridor-swap instance where every fixed priority order fails but dRRT succeeds.
8. **Ablation:** roadmap size; priority-order strategy; dRRT\* rewiring on/off.

### 12.3 Assignment structure

| Report part | Topic-specific content |
|---|---|
| §3 Formulation | Multi-robot motion planning in the product C-space; **PSPACE-hard** (Hopcroft, Schwartz & Sharir 1984); the product space grows exponentially |
| §5 Correctness | **Counterexample: prioritised planning is incomplete**; the **well-formed** condition (Čáp et al. 2015) under which it is complete; why dRRT\* is asymptotically optimal **without building the product graph** |
| §5 Complexity | Product roadmap size n^k (implicit); per-iteration cost of dRRT; prioritised planning with k sequential space-time searches |
| §7 Experiments | Success rate vs. number of robots; sum of costs / makespan; runtime; minimum safety distance; gap vs. LB |

**Video:** A = collision + prioritised planning + counterexample · B = dRRT/dRRT\* · C = scenarios + results.

### 12.4 Tasks & recommended outputs

**Owners:**
- **A** Collision + PRM + prioritised planning.
- **B** dRRT / dRRT\*.
- **C** Scenario generator, runner, statistics, counterexample instances.

| Week | Task | Owner | Output |
|---|---|---|---|
| 1 | Plan; scenario spec | All | `docs/plan.md` |
| 1–2 | Disc collision (static + continuous) + tests | A | `core/collision.py`, tests |
| 2–3 | Per-robot PRM | A | `algorithms/prm.py` |
| 2–4 | Prioritised planning (fixed and random order, space-time search) | A | `algorithms/prioritized.py` |
| 3–5 | dRRT, then dRRT\* | B | `algorithms/drrt.py` |
| 2–3 | Scenario generator (random, corridor, swap) | C | `envs/`, figures |
| 3–5 | Proofs: PSPACE citation, incompleteness counterexample, well-formed condition, dRRT\* AO | A, B | Report §3, §5 |
| 4–6 | Main experiments; success vs. k; gap vs. LB | C | Tables + figures |
| 5–6 | Ablation; profiling (collision checks dominate?) | B, C | Ablation table |
| 5–7 | *Bonus:* ST-GCS (Drake) or K-CBS | B | Report §8 |
| 6–8 | Multi-robot animations; report; video; re-run | All | Deliverables |

---

# PART 4 — Submission Checklist

**Minimum requirements**
- [ ] Every item in the chosen topic's "Minimum requirements" is met

**Six mandatory analysis points (§3.2)**
- [ ] (1) Formal definition + complexity class (citation or reduction sketch)
- [ ] (2) Pseudocode, invariants, termination, guarantee type
- [ ] (3) Time and space complexity tied to the data structures
- [ ] (4) Log–log runtime vs. size compared with theory, plus profiling
- [ ] (5) ≥ 1 ablation + parameter sensitivity
- [ ] (6) Optimality gap vs. optimum or lower bound on small instances

**Experimental standards (§3.3)**
- [ ] Fixed seeds; tuning instances separate from reporting instances
- [ ] ≥ 30 runs for randomized methods (50–100 for sampling planners); median + IQR or mean ± 95% CI
- [ ] Wilcoxon / Mann–Whitney for every "A beats B" claim
- [ ] Equal budgets; parameter space reported
- [ ] Hardware, library versions, runtime and peak memory recorded

**Code (§5.3)**
- [ ] Python 3.10+; one shared repo; commits from every member's own account
- [ ] Core algorithm written by the team; borrowed code credited
- [ ] Unit tests for core components
- [ ] README reproduces every table and figure; pinned requirements
- [ ] Language-independent metrics when comparing against C++ results

**Deliverables (§6.1)**
- [ ] PDF report with all sections + appendix (owners, contribution %, AI-use declaration)
- [ ] Video of 15–20 min; each member ≥ 5 min with their name on screen; demo/animation; link viewable without login
- [ ] Source code / repo link with README
- [ ] Submitted by the leader via the LMS **≥ 2 days before the final exam** (−10% per day late, up to 3 days)

---

## Sources

- Course brief: `Assignments/Advanced_Algorithms_Project_Topics_EN.pdf` (all arXiv IDs and repos marked as key references or code)
- [OMPL installation (pip wheels)](https://docs.ros.org/en/jazzy/p/ompl/doc/markdown/installation.html) · [pyompl](https://pypi.org/project/pyompl/)
- [MovingAI MAPF benchmarks](https://movingai.com/benchmarks/mapf/index.html) · [MovingAI grids](https://movingai.com/benchmarks/grids.html)
- [Kei18/pypibt](https://github.com/Kei18/pypibt) · [Kei18 GitHub](https://github.com/Kei18)
- [Stepan-Makarenko CBS/ICBS](https://www.github.com/Stepan-Makarenko/Multi-agent-pathfinding-CBS-ICBS) · [kunaal-gupta CBS](https://github.com/kunaal-gupta/Multiagent-Pathfinding-CBS)
- [elkai](https://www.github.com/fikisipi/elkai) · [lkh (PyLKH)](https://pypi.org/project/lkh)
- [PythonRobotics coverage planners](https://atsushisakai.github.io/PythonRobotics/modules/5_path_planning/coverage_path/coverage_path.html) · [18alantom/CoveragePathPlanning](https://github.com/18alantom/CoveragePathPlanning) · [jimazeyu/spanning_tree_coverage](https://relatedrepos.com/gh/jimazeyu/spanning_tree_coverage)
- [alice-st/DARP](https://github.com/alice-st/DARP) · [oelin/darpy](https://github.com/oelin/darpy) · [reso1/LS-MCPP](https://github.com/reso1/LS-MCPP)
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (RRT\*, Informed RRT\*, BIT\*)
- [PyThetaStar](https://pypi.org/project/pythetastar/) · [heuristic_search_any_angle](https://github.com/machine-solution/heuristic_search_any_angle)
- [Drake GraphOfConvexSets options](https://drake.mit.edu/doxygen_cxx/structdrake_1_1geometry_1_1optimization_1_1_graph_of_convex_sets_options.html)
- [MathWorks polygonDecomposition](https://www.mathworks.com/help/nav/ref/polygondecomposition.html) · [TrajGenPy](https://awesome.ecosyste.ms/projects/github.com%2Fkasperg3%2Ftrajgenpy)
