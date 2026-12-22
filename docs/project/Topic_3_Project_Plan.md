# Topic 3: Geometry-guided Planning & Graphs of Convex Sets. Team Project Plan

> **Context.** This is a Master-level Advanced Algorithms course at HCMUT with a team of 3 members (A = team leader, B, C = integrator/reproducibility). The team has already chosen **Topic 3**. This document turns the course brief (`Evaluation_Framework_Topic_3_and_Implementation_Guide.md`) into a plan that a new member can follow without other context. It covers what the project is, how to read the requirements, what to read, who does what each week, what to deliver, and how to maximise the score.
> **Constraints decided so far:** about 8 weeks until the deadline. Mixed OS (some members use Windows), so the core code must not depend on Drake. Language: Python. Research date: 2026-11-20. Library versions were checked on PyPI that day.
> Saved as `Assignments/Topic_3_Project_Plan.md`. Prepared with Claude Code (Claude Opus 5.5) and web research; declare this in the AI-use appendix.

---

## 0. How to use this document

| If you are… | Read first |
|---|---|
| A new member on day 1 | §1 (what the project is) → §2 (requirements) → §3 (glossary) → your role in §7 |
| Member A / B / C | Your reading path in §5, then **your rows in each week of §7.2** (what to do → required output → acceptance check) |
| Writing the report (LaTeX) | §9.1 (LaTeX layout, conventions, per-section content, key theorems, checklist) + §4 (theory crib sheet) + §10 (how to score) |
| Recording the video | §9.2 |
| Doing the final check | §11 (checklists) |

---

## 1. What is the project about?

### 1.1 The problem in plain words
A point robot must travel from a **start** to a **goal** in a 2D map full of **polygonal obstacles**, using the **shortest collision-free path**. We solve it with three families of algorithms and compare them:

| Family | Idea | Guarantee | Role in the project |
|---|---|---|---|
| **(a) Visibility graph + A\*** | The shortest path only bends at obstacle corners. So we connect every pair of corners that "see" each other and run A\*. | **Exact optimum** in 2D (polynomial: O(n² log n)) | **Ground truth**: every other method is measured against it |
| **(b) Convex decomposition + Graph of Convex Sets (GCS)** | Cut free space into convex pieces (triangles, trapezoids, boxes, IRIS regions). Inside one convex piece, any straight segment is collision-free. Choose *which pieces to traverse* (discrete) and *where to put the points* (continuous) together as a mixed-integer convex program. Solve its **convex relaxation** (fast, gives a lower bound) and **round** it to a feasible path. | NP-hard in general. The relaxation gives a **certified lower bound**, hence a certified optimality gap. | **The main algorithm of the topic** (the papers we reproduce) |
| **(c) PRM\*** | Sample random points, connect neighbours within radius r(n) = γ(log n / n)^{1/d}, then search the roadmap. | Probabilistically complete, **asymptotically optimal** | Sampling-based baseline |

### 1.2 Why it is interesting (the story the report tells)
- Classical geometry solves the 2D problem **exactly** but does not scale to high-dimensional robot configuration spaces (C-space). Sampling (PRM\*) scales but gives jagged, non-optimal paths with no certificate.
- **GCS** (Marcucci et al., 2023–2024) is the modern middle ground. It uses convex optimisation over a graph of safe convex regions. It is fast, the paths are smooth, and it comes with a **lower bound that certifies quality**. It is the basis of recent MIT/Toyota Research Institute robot planners (7-DoF KUKA iiwa arm: clique cover needs about 46 regions to cover 70% of C-space, against about 483 for the earlier method).
- In 2D we can **measure exactly** how good GCS is, because the visibility graph gives the true optimum. That is the core experimental contribution.

### 1.3 Pipeline at a glance
```
 Instance generator (seeded polygons, mazes)
          │
          ├──► (a) Visibility graph (rotational sweep) ──► A* ──► OPTIMAL length L*
          │
          ├──► (b) Decomposition (triangle / trapezoid / Hertel–Mehlhorn / boxes / IRIS)
          │         └─► region graph ─► GCS: MICP (small) | relaxation (LB) + rounding (UB)
          │                                  └─► length L_gcs, gap vs L*, gap vs LB
          │
          └──► (c) PRM* (kd-tree, r(n)) ──► Dijkstra/A* ──► length L_prm, gap vs L*
                           │
                           ▼
   Metrics: path length · offline time · online time · #regions · gaps · success
            · collision checks / expanded nodes · peak memory  → stats + plots
```
**Offline** means work that does not depend on the query: the visibility graph build, the decomposition plus GCS graph, and the PRM\* roadmap. **Online** means the per-query work: connecting start and goal, then the search or solve.

---

## 2. How to understand the project requirements

The brief has five layers of requirements. Every one must map to a concrete artifact. This **traceability matrix** is our contract. Keep it updated in `docs/requirements_matrix.md` in the repo.

### 2.1 Topic-specific minimum requirements (mandatory)
| ID | Requirement (from the brief) | How we satisfy it | Owner | Evidence |
|---|---|---|---|---|
| M1 | 2D polygonal environments | Seeded generator: random convex and non-convex polygons, mazes (same as the GCS/FPP papers), plus a few hand-made "trap" maps | C | `instances/`, figure of example maps |
| M2 | (a) Visibility graph + A\* | Own rotational-sweep visibility graph (plus naive O(n³) cross-check) and own A\* | A | `visgraph/`, unit tests, report §4–5 |
| M3 | (b) Convex/box decomposition + shortest path through convex sets (FPP or GCS) | Own decomposition (≥2 types) plus **own GCS in cvxpy** (MICP, relaxation, rounding). Drake GCS / `fastpathplanning` used only to cross-check. | B | `decomp/`, `gcs/`, tests |
| M4 | (c) PRM\* | Own PRM\* with kd-tree and the r(n) radius | C | `prm/`, tests |
| M5 | Report path length, offline/online time, number of regions, optimality gap vs (a) | One experiment runner logs all metrics per run in JSONL; table and figure scripts | C (+all) | `results/`, report §7 |

### 2.2 Topic-specific analysis (mandatory content of the "Algorithm analysis" section)
| ID | Item | Owner |
|---|---|---|
| T1 | Visibility graph in O(n² log n), and **why shortest paths bend only at obstacle vertices** (proof) | A |
| T2 | **Shortest path in GCS is NP-hard** (reduction from Hamiltonian Path), the MICP formulation, and **why the relaxation is a lower bound**, which gives a certified optimality gap | B |
| T3 | **Number of regions vs path quality** (theory: exact cover means GCS optimum = L\*; under-cover means ≥ L\*) and experiment | B (+C) |
| T4 | **Certifying infeasibility**: visibility graph (A\* exhausts its open set), GCS (relaxation infeasible / graph disconnected, *relative to the cover*), PRM\* (cannot certify) | A + B |

### 2.3 The six general analysis points, §3.2 (mandatory for EVERY algorithm we present)
| # | Point | What we write for (a) visibility graph + A\* | (b) GCS | (c) PRM\* |
|---|---|---|---|---|
| 1 | Formal definition + complexity class | Euclidean shortest path among polygons: **P** (Lee 1978; Hershberger–Suri 1999 O(n log n)) | SPP in GCS: **NP-hard** (Marcucci et al. 2024, Thm 1). Contrast: 3D Euclidean shortest path is NP-hard (Canny–Reif 1987); general motion planning is PSPACE-hard (Reif 1979) | Same problem as (a); PRM\* is an anytime approximation |
| 2 | Correctness: pseudocode, invariants, termination, guarantee type | Sweep invariant (the BST holds edges cut by the ray, ordered by distance). A\* with a consistent heuristic gives an exact optimum, complete | Relaxation ≤ OPT ≤ rounded. Rounding terminates (bounded trials). **No a-priori guarantee, but a certified a-posteriori gap**. Complete *relative to the cover* | Probabilistically complete (K&F Thm 22) and asymptotically optimal (Thm 34) |
| 3 | Time/space tied to data structures | Sort + balanced BST: O(n² log n) time, O(n²) space. A\* with a binary heap: O((V+E) log V) | MICP size: O(\|E\|) binaries, O(d\|E\|) continuous variables. Relaxation = one SOCP (interior point, polynomial). Decomposition cost: CDT O(n log n) | kd-tree: O(log n) per query, O(n log n) total; union-find for connectivity |
| 4 | Empirical validation: log–log runtime vs size, plus profiling | Slope of the naive vs sweep construction against n | Solve time vs #regions; profile split between model build and solver | Time vs #samples; profile share spent in collision checks |
| 5 | Design & ablation (≥ 1 choice, with parameter sensitivity) | Prune to convex-vertex / supporting edges, on vs off | **Decomposition type × #regions; rounding: #paths N, trials M; relaxation vs MICP** | γ multiplier; radius vs k-nearest |
| 6 | Optimality gap vs optimum / lower bound on small instances | It *is* the optimum (cross-check vs pyvisgraph / Polyanya) | MICP exact (MOSEK/SCIP) vs relaxation (LB) vs rounded; gap vs L\* | Cost/L\* vs n |

### 2.4 Experimental standards, §3.3 (graders check these)
- Fixed seeds everywhere (`numpy.random.default_rng(seed)`). Keep **tuning instances** (e.g., seeds 0–99) separate from **reporting instances** (e.g., seeds 1000+).
- Randomised algorithms: **PRM\*: 50–100 runs per instance**. GCS rounding is randomised, so use ≥ 30 rounding seeds. Deterministic methods: repeat timing 5–10× and report the median.
- Report **median + IQR** (or mean ± 95% CI).
- Any "A beats B" claim needs **Wilcoxon** (paired: same instances) or **Mann–Whitney** (unpaired), with Holm correction for multiple tests. Report effect sizes.
- **Equal budget** for all methods (a time budget for PRM\*; the same solver time limit). Report the parameter space explored.
- Record **hardware, OS, Python and library versions, solver versions, runtime, peak memory** (`ru_maxrss` plus `tracemalloc`) and the git commit hash in every results file.

### 2.5 Deliverables and team rules, §5–§7
- **PDF report** (LaTeX encouraged, no page limit) with fixed sections (see §9.1). The appendix must contain: section owners, contribution % confirmed by all, an **AI-use declaration**.
- **Video, 15–20 min.** Each member presents **≥ 5 min** with their **name on screen**. Include a demo or animation. The link must be viewable without login.
- **Git repo + README** that reproduces every table and figure. Each member commits from **their own account** (the commit history is checked against the contribution table). Unit tests for core components. Credit all borrowed code.
- **Core algorithm written by the team.** Drake, Shapely, networkx and MIP solvers are allowed as *infrastructure*. The authors' code (gcs, fastpathplanning) is for **cross-checking only**.
- Submit via the LMS **≥ 2 days before the final exam**. Late submission costs 10% of the report score per day.
- Individual score = team score × individual factor (based on contribution %, commits and video share).

### 2.6 Rubric → where the points come from
| Criterion | Weight | Our main lever |
|---|---|---|
| Overview & problem understanding | 10% | Critical comparison table of approaches (§9.1 report §2) |
| Algorithm analysis & design | 20% | All of §2.2 + §2.3 rigorously proven, with citations |
| Method & implementation | 10% | Own sweep, own GCS formulation, own PRM\*, suitable data structures, tests |
| Experiments with standard metrics | 25% | M5 + §2.4 standards + comparison with the paper's numbers |
| Code & reproducibility | 10% | One-command reproduction, seeds, CI tests, commits from all |
| Video | 25% | Clear proofs + animations, ≥ 5 min each, rehearsed |
| Extension (optional) | +1 bonus | One deep extension (§8) |

---

## 3. Glossary (read before anything else)
| Term | Meaning |
|---|---|
| C-space / free space | The set of robot configurations; *free space* = configurations not in collision. In 2D with a point robot, it is just the plane minus the obstacles. |
| Visibility graph | Graph whose nodes are obstacle vertices + start + goal, with an edge if the segment between them does not cross an obstacle's interior. |
| Rotational plane sweep | Lee's algorithm: for each vertex, sweep a ray around it, keeping the edges the ray crosses in a balanced BST. O(n log n) per vertex. |
| A\* / admissible / consistent | Best-first search with f = g + h. Admissible means h never overestimates; consistent means h(u) ≤ w(u,v) + h(v). The Euclidean distance satisfies both. |
| Convex set / polytope (H- or V-form) | A segment between any two points of the set stays inside it. H-form: {x : Ax ≤ b}. V-form: convex hull of points. |
| Convex decomposition | A partition or cover of free space by convex sets (triangles, trapezoids, Hertel–Mehlhorn pieces, boxes, IRIS regions). |
| IRIS | Iterative Regional Inflation by SDP: grows a large obstacle-free polytope around a seed point (Deits & Tedrake 2014). |
| Clique cover | Cover the sampled visibility graph with cliques; each clique gives a convex region (Werner et al. 2024). |
| GCS (Graph of Convex Sets) | A graph where each vertex v carries a point x_v that must lie in a convex set X_v, and each edge has a convex cost ℓ(x_u, x_v). |
| SPP in GCS | Choose a path s→t and the points on it together, minimising total cost. NP-hard. |
| MICP / MISOCP | Mixed-integer convex / second-order-cone program: convex problem + binary variables. |
| Perspective function / cone | g̃(x, λ) = λ·g(x/λ). It lets "edge on/off × point location" be written convexly. Key trick in the GCS formulation. |
| Convex relaxation | Replace binary y ∈ {0,1} by y ∈ [0,1]. Its optimum is a **lower bound (LB)**. |
| Rounding | Turn the fractional solution into an actual path (randomised DFS guided by the flows y_e), then solve the **convex restriction** (fixed path), which gives an **upper bound (UB)**. |
| Optimality gap | δ_relax = (UB − LB)/LB, certified, computable. δ_opt = (UB − OPT)/OPT, needs the exact MICP or L\*. |
| FPP (Fast Path Planning) | Marcucci et al. 2024: box decomposition → graph search over box intersections → alternating convex optimisation. Heuristic, very fast. |
| PRM\* | Probabilistic roadmap with connection radius r(n) = γ(log n/n)^{1/d}, γ > γ\*. Asymptotically optimal. |
| Probabilistically complete / asymptotically optimal | Probability of finding a path → 1 as samples → ∞ / cost converges to the optimum almost surely. |
| Ablation | Remove or vary one design component and measure its effect. |
| Wilcoxon / Mann–Whitney | Non-parametric tests for paired / independent samples. |

---

## 4. Theory crib sheet (skeleton for report §3 and §5)

### 4.1 Formal definition (report §3)
- **Input:** a bounded workspace W ⊂ ℝ², a set of disjoint open polygonal obstacles O = {P₁…P_m} with n vertices in total, start s and goal g in W \ ∪P_i.
- **Output:** a polygonal path τ: [0,1] → W \ ∪P_i with τ(0) = s and τ(1) = g, or "infeasible".
- **Objective:** minimise the Euclidean length L(τ).
- **Complexity:** in **P**. The visibility graph gives O(n² log n) (Lee 1978; de Berg et al. ch. 15); the continuous Dijkstra gives O(n log n) (Hershberger & Suri 1999). Cite the 3D NP-hardness (Canny & Reif 1987) and the PSPACE-hardness of the generalised mover's problem (Reif 1979) as contrast.
- **GCS reformulation:** G = (V, E), convex X_v, cost ℓ_e(x_u, x_v) = ‖x_v − x_u‖₂. **NP-hard** (Marcucci, Umenberger, Parrilo, Tedrake, SIAM J. Optim. 2024, Thm 1). The reduction is from **Hamiltonian Path**: X_s = {0}, X_t = {1}, other X_v = [0,1], squared Euclidean cost. A K-edge path costs ≥ 1/K, so the minimum is 1/(|V|−1) exactly when a Hamiltonian path exists. Thm 2 says it stays NP-hard with Euclidean cost on a DAG with disjoint sets. **Insight for the report:** the *geometric* 2D problem is polynomial, but the *decomposition-based formulation* is an NP-hard class, and the relaxation is what makes it tractable in practice.

### 4.2 Lemma: shortest paths bend only at obstacle vertices (de Berg Lemma 15.1)
The proof is a local-shortening argument with three cases:
1. A bend in open free space can be cut by a chord inside a small disk, which is strictly shorter (triangle inequality).
2. A bend in the interior of an obstacle edge can be shortened the same way inside the free half-disk.
3. Hence every bend is at an obstacle vertex, and in fact at a **convex** obstacle vertex. So τ is a path in the visibility graph, and A\* on it is exact.

### 4.3 Rotational sweep and A\*
- For each vertex p: sort the other vertices by angle (O(n log n)); initialise a BST with the edges the initial ray crosses; for each w_i, test visibility against the leftmost BST edge, then insert/delete the incident edges.
- **Invariant:** the BST holds exactly the edges the ray crosses, ordered by distance.
- Total O(n² log n); naive O(n³) for the cross-check.
- **A\*:** h = Euclidean distance to the goal, which is admissible and consistent. Each node is closed once with its optimal g. O((V+E) log V) with a binary heap.
- **Infeasibility certificate:** the open list becomes empty.

### 4.4 GCS MICP, relaxation and rounding (Marcucci et al. 2024, Sec. 5; Science Robotics 2023, Sec. 4)
- **Variables:** binary y_e; z_e, z'_e ∈ ℝ² (the "lifted" points y_e·x_u and y_e·x_v).
- **Constraints:**
  - flow: out(s) = 1, in(t) = 1, conservation and ≤ 1 at the other vertices;
  - spatial conservation: Σ_in z' = Σ_out z;
  - perspective cones: (z_e, y_e) ∈ cone(X_u) and (z'_e, y_e) ∈ cone(X_v);
  - for an H-polytope Ax ≤ b, the cone is A z ≤ b·y. That makes it linear and very simple to implement in cvxpy.
- **Cost:** Σ ‖z'_e − z_e‖₂. This is an SOCP; it is the perspective of the Euclidean norm, which is positively homogeneous.
- **LB ≤ OPT ≤ UB.** The relaxation enlarges the feasible set, so it is a lower bound; any rounded feasible path is an upper bound. Therefore (UB − OPT)/OPT ≤ (UB − LB)/LB.
- **Rounding:** randomised DFS with edge probabilities ∝ y_e, N = 10 paths, M = 100 trials. Then a convex restriction for each path, keep the best. Stop early if UB = LB (certified optimal).
- **Regions vs quality (own derivation; state it as such):** if the regions **exactly partition** free space (triangulation/HM), then the GCS optimum = L\*, because a shortest path never re-enters a convex region (chord argument). If the regions **under-cover** it (boxes around non-axis-aligned obstacles, IRIS), the GCS optimum is ≥ L\*. More and larger regions bring L_gcs closer to L\*, at the cost of a bigger program.
- **Infeasibility:** if s and t are disconnected in the region graph, the relaxation is infeasible and so is the MICP. This is a certificate *relative to the cover*; it is a true infeasibility certificate only for exact decompositions.

### 4.5 PRM\* (Karaman & Frazzoli 2011)
- Radius: r(n) = γ(log n/n)^{1/2} with γ > γ\* = 2(1 + 1/d)^{1/d}(μ(X_free)/ζ_d)^{1/d}, where d = 2 and ζ₂ = π.
- k-nearest variant: k = k_PRM·log n with k_PRM > e(1 + 1/d).
- O(log n) collision checks per sample and O(n log n) in total (kd-tree).
- Probabilistically complete and asymptotically optimal. It cannot certify infeasibility.

---

## 5. Resources to read (with links), by stage and role
Legend: **A** = visibility graph / geometry, **B** = GCS / convex optimisation, **C** = PRM\* / experiments / infrastructure, **All** = everyone. The time estimates are for one careful read.

### 5.1 Stage 0: background (week 1, about 12–15 h per person)
| Resource | Link | What to read | Time | Who |
|---|---|---|---|---|
| Red Blob Games: Intro to A\* | https://www.redblobgames.com/pathfinding/a-star/introduction.html | All | 1 h | All |
| Modern Robotics ch. 10 videos (A\*, complete planners, PRM) | https://modernrobotics.northwestern.edu/chapters/chapter10 | 10.2.4, 10.3, 10.5 | 1 h | All |
| LaValle, *Planning Algorithms* ch. 6 (free) | https://lavalle.pl/planning/ch6.pdf · §6.2.4 https://lavalle.pl/planning/node271.html | §6.2.4 shortest-path roadmaps | 1.5 h | A |
| LaValle ch. 5 (sampling-based) | https://lavalle.pl/planning/ch5.pdf | §5.6 PRM | 2 h | C |
| de Berg et al., *Computational Geometry* 3rd ed., **ch. 15 Visibility Graphs** (library / Springer) | https://link.springer.com/book/10.1007/978-3-540-77974-2 · free notes: https://www.cs.purdue.edu/homes/eps/cs531/slides/vis.pdf | Lemma 15.1, VisibleVertices | 2 h | A |
| Boyd & Vandenberghe, *Convex Optimization* (free PDF) | https://web.stanford.edu/~boyd/cvxbook/ | Ch. 2 (sets), §3.2.6 (perspective), §4.4 (SOCP), §5.1–5.5 (duality / lower bounds) | 6–8 h | B (A, C skim Ch. 2) |
| Stanford EE364A videos | https://see.stanford.edu/Course/EE364A | Lectures 1–5 | 2–3 h | B |
| CVXPY tutorial | https://www.cvxpy.org/tutorial/index.html | Whole tutorial + solver page | 1 h | B, C |
| Underactuated Robotics, "Graphs of Convex Sets" section | https://underactuated.mit.edu/optimization.html | GCS, SPP, 2D example | 1 h | B (All recommended) |

### 5.2 Stage 1: talks (week 1–2, about 3–5 h)
| Talk | Link | Who |
|---|---|---|
| R. Tedrake, *Planning with Graphs of Convex Sets* (MIT seminar) | https://www.youtube.com/watch?v=JZokn4Pc-YY | **All** (the best single overview) |
| T. Marcucci, *GCS: a new framework for discrete-continuous optimisation* | https://www.youtube.com/watch?v=R9DX7Qxf01c | B |
| T. Marcucci, PhD defense | https://www.youtube.com/watch?v=rSbpfAVF_7c | B |
| MIT 6.4210 Robotic Manipulation (OCW) motion-planning lectures | https://ocw.mit.edu/courses/6-4210-robotic-manipulation-fall-2022 | B, C |

### 5.3 Stage 2: course notes close to our project (week 2)
| Resource | Link | Who |
|---|---|---|
| Tedrake, *Robotic Manipulation*, ch. "Motion Planning": PRM, **GCS**, **GcsTrajOpt in 2D**, **IRIS**, convex decomposition | https://manipulation.mit.edu/trajectories.html | B, C (A reads the PRM part) |
| *Underactuated*, Trajectory Optimization chapter (GCS for min-time / min-snap) | https://underactuated.mit.edu/trajopt.html | B (extension) |
| Drake GCS API docs | https://drake.mit.edu/pydrake/pydrake.geometry.optimization.html · https://drake.mit.edu/doxygen_cxx/classdrake_1_1geometry_1_1optimization_1_1_graph_of_convex_sets.html | B |

### 5.4 Stage 3: the core papers (weeks 2–3; *read these sections first*)
| Paper | Link | Sections first | Who |
|---|---|---|---|
| **Marcucci, Umenberger, Parrilo, Tedrake: Shortest Paths in Graphs of Convex Sets**, SIAM J. Optim. 34(1), 2024 | https://arxiv.org/abs/2101.11565 | §2 problem, §3 NP-hardness, §4.1 perspective, §5.1, 5.3 formulation, §7 relaxation tightness, §9.1 2D example | **B** (A, C: §1–3) |
| **Marcucci, Petersen, von Wrangel, Tedrake: Motion planning around obstacles with convex optimization**, Science Robotics 2023 | https://arxiv.org/abs/2205.04422 | §3 Bézier, §4.1–4.2 GCS + rounding, §5, §7 2D/maze | B, C |
| **Marcucci, Nobel, Tedrake, Boyd: Fast Path Planning through large collections of safe boxes (FPP)**, IEEE T-RO 2024 | https://arxiv.org/abs/2305.01072 | §II–IV, §VI guarantees, §VII-B scaling | B |
| **Karaman & Frazzoli: Sampling-based algorithms for optimal motion planning**, IJRR 2011 | https://arxiv.org/abs/1105.1186 | §1.3 Table 1, §2, §3.3, Thms 22, 34, 35, §4.3 | **C** |
| **Lozano-Pérez & Wesley 1979**, CACM 22(10) (original visibility graph) | https://www.cs.columbia.edu/~allen/F15/NOTES/vgraph.lozano.pdf | Whole (short) | A |
| Ghosh & Mount 1991, output-sensitive visibility graph (related work) | https://www.cs.umd.edu/~mount/Papers/sicomp91-visib.pdf | Intro | A |
| Deits & Tedrake: IRIS, WAFR 2014 | https://groups.csail.mit.edu/robotics-center/public_papers/Deits14.pdf | Algorithm 1 | B |
| Werner et al.: Clique covers of visibility graphs, ICRA 2024 | https://arxiv.org/abs/2310.02875 | Method + experiments (**extension**) | A, B |
| Werner et al.: GPU convex sets (arXiv 2025, preprint) | https://arxiv.org/abs/2504.10783 | Abstract + intro (related work only) | B |
| Chia et al.: **GCS\*** forward heuristic search on GCS (2024), which bridges A\* and GCS | https://arxiv.org/abs/2407.08848 | Intro, domination idea | A, B |
| Marcucci PhD thesis (MIT 2024) | https://dspace.mit.edu/handle/1721.1/156598 | Ch. 1–2 for the overview | B |
| gcsopt (CVXPY-based GCS library) + paper (2025) | https://github.com/TobiaMarcucci/gcsopt · https://arxiv.org/abs/2510.20184 | README (**cross-check only**) | B |
| EIT\* (IJRR 2022) / FCIT\* (ICRA 2025) | https://arxiv.org/abs/2111.01877 · https://arxiv.org/abs/2411.17902 | Abstract + experiments (optional extension) | C |

### 5.5 Stage 4: overview and survey material (for report §2, "Overview" 10%)
- Orthey, Chamzas, Kavraki, *Sampling-based motion planning: a comparative review*, Annu. Rev. CRAS 2024. https://arxiv.org/abs/2309.13119
- Optimisation-based TAMP survey: https://arxiv.org/abs/2404.02817
- Convex-cover related work: https://arxiv.org/abs/2406.09631 (its related-work section)
- Petersen & Tedrake IRIS-NP: https://arxiv.org/abs/2303.14737 · Dai et al. C-IRIS: https://arxiv.org/abs/2302.12219

### 5.6 Stage 5: experiments, statistics, writing
| Resource | Link |
|---|---|
| Demšar 2006, statistical comparisons over multiple datasets (Wilcoxon, Friedman + Nemenyi) | https://www.jmlr.org/papers/v7/demsar06a.html |
| scipy `wilcoxon` / `mannwhitneyu` / `linregress` | https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.wilcoxon.html · …/scipy.stats.mannwhitneyu.html · …/scipy.stats.linregress.html |
| statsmodels Holm correction | https://www.statsmodels.org/stable/generated/statsmodels.stats.multitest.multipletests.html |
| Moll, Şucan, Kavraki, *Benchmarking motion planning algorithms* (RAM 2015) + OMPL benchmark | https://ompl.kavrakilab.org/benchmark.html |
| Overleaf IEEE conference template | https://www.overleaf.com/latex/templates/ieee-conference-template/grfzhhncsfqn |
| matplotlib animation / Manim | https://matplotlib.org/stable/api/animation_api.html · https://docs.manim.community/en/stable/ |

### 5.7 Code to cross-check against (NOT to copy into the core)
| Repo | Use | Note |
|---|---|---|
| Drake (`pip install drake`) | GCS `SolveShortestPath`, `Iris`, `GcsTrajectoryOptimization` | v1.58: **Python 3.12, macOS 26+ arm64 or Linux only**, so Windows users need WSL2 |
| https://github.com/cvxgrp/fastpathplanning | FPP reference; `maze.py`, `random_boxes` | Apache-2.0, uses cvxpy + Clarabel |
| https://github.com/RobotLocomotion/gcs-science-robotics (fork of mpetersen94/gcs) | `reproduction/maze_example.ipynb` (50×50 maze, seed 4) | Stale (Drake 1.3 era); read it, don't run it |
| pyvisgraph | Visibility graph oracle | Last updated 2018; cross-check only |
| OMPL 2.0 (`pip install ompl`) | `PRMstar` cross-check | No Windows wheels; max Python 3.13 |
| Polyanya meshes (any-angle Euclidean shortest path benchmark) | Exact optimal lengths for validating (a) | Optional |

---

## 6. Tech stack and environment (decided for a mixed-OS team)
- **Python 3.12** for everyone. It meets the course's "3.10+" and is the only version that Drake, the latest numpy/scipy/networkx, `triangle` and `ompl` all support.
- **Core requirements (all OSes, including native Windows):** numpy, scipy, shapely 2.2, networkx (only for cross-checking A\*), matplotlib, pandas, `triangle` (constrained Delaunay), cvxpy 1.9 + **Clarabel** (SOCP relaxation / restriction), **PySCIPOpt** (free MISOCP for exact small instances), pyyaml, pytest, line_profiler, snakeviz, psutil, py-cpuinfo, seaborn, statsmodels.
- **Optional extras** (`requirements-extra.txt`; Linux/macOS/WSL2 only): drake, ompl, fastpathplanning (git), pyvisgraph, polygenerator.
- **MOSEK academic licence** (free, 365 days): https://www.mosek.com/products/academic-licenses/. It is the preferred exact MISOCP solver; SCIP is the licence-free fallback. Each member requests their own.
- **Windows members:** install WSL2 (Ubuntu 24.04) on day 1 so Drake/OMPL cross-checks can run. The core code runs natively.
- **Fair timing:** single thread (`OMP_NUM_THREADS=1`, solver threads = 1, Drake `parallelism=1`). One machine is designated for all *reported* timings, chosen in week 1.

---

## 7. Task split plan

### 7.1 Roles and ownership (each member fully owns code + proof + report section + video segment)
| Member | Role | Owns (code) | Owns (theory/report) | Owns (video, ≥5 min) |
|---|---|---|---|---|
| **A, Team Leader** | Coordination, LMS submission, geometry | Polygon geometry kernel (robust predicates, ε), **visibility graph (sweep + naive)**, **own A\***, optimum oracle | Report §3 formal definition + complexity landscape; T1 proof (bend lemma), sweep invariant, A\* correctness, O(n² log n); T4 for (a) | "Exact geometry: visibility graph + A\*" |
| **B, Optimisation lead** | GCS and decomposition | **Decompositions** (CDT triangles, Hertel–Mehlhorn, trapezoid, axis-aligned boxes; IRIS-2D optional), **own GCS** in cvxpy (MICP, relaxation, randomised rounding, convex restriction), GCS graph construction | T2 (NP-hardness reduction, MICP, LB proof, gap), T3 regions vs quality, T4 for (b); report §4–5 for GCS | "Graphs of Convex Sets: formulation, relaxation, gap" |
| **C, Integrator / reproducibility** | Infrastructure, PRM\*, experiments | Instance generators + loaders, **own PRM\*** (kd-tree, union-find), experiment runner, metrics, stats, plots, CI, README, env recording | PRM\* guarantees + complexity; report §6–7 experimental setup and results; statistics methodology | "PRM\* + experiments and results" |

Shared rule: **everyone writes unit tests for their own module and reviews one other member's pull requests.** Suggested review pairs: A↔B for the geometry used by the decomposition, B↔C for the GCS runner, C↔A for the optimum oracle.

### 7.2 Week-by-week detailed plan

> **How to read this section.** Each week has: goal, entry criteria (what must already be done), exit criteria (a checkable milestone), a task table per member (**what to do → required output → acceptance check → estimated hours**), whole-team tasks, the LaTeX report work for that week, the week's reading, pitfalls, and an end-of-week checklist. Each week starts from the previous week's exit criteria. If a week's exit criteria are not met, finish them first and do not start the next week's tasks.
> **Naming convention.** Report file names follow §9.1 (`report/sections/01_intro.tex` … `09_conclusion.tex`, `A_appendix.tex`). Figure and table file names in the weekly tables are indicative. The canonical names are the ones in §9.1.3.
> **Hours** are per-member estimates. Target load is about 10–15 h per member per week.

| Week | Theme | Milestone at the end of the week |
|---|---|---|
| 1 | Kick-off, environments, repo/CI, plan freeze | Plan frozen, CI green, LaTeX skeleton compiles |
| 2 | Geometry kernel, instances, first baselines | Naive VG + A\*, CDT regions, PRM\* v1, runner smoke test |
| 3 | Sweep VG, Hertel–Mehlhorn, GCS v1, PRM\* final | **Baseline results table** (10 tuning maps) |
| 4 | Exact GCS (MICP + rounding), trapezoids/boxes, cross-checks | **E1 config frozen**, E1 ≥ 25% run |
| 5 | Finish E1, E2 scaling, E3 profiling, paper reproduction | **E1 done → extension gate**; extension design |
| 6 | E4 ablations, E5 gap, E6 infeasibility, statistics; extension code | **Main experiments done**, `make_all.sh` regenerates everything |
| 7 | Extension experiments, full report draft, animations, script | Reviewed full draft + video materials |
| 8 | Final report, video, clean re-run, submission | **LMS submission ≥ 2 days (target 4) before the exam** |

#### Week 1: Kick-off, environment, repo and plan freeze

**Goal of the week.** Get all three members onto one reproducible toolchain: Python 3.12, plus WSL2 for anyone on Windows. Set up a protected GitHub repo with CI and a PR workflow, and freeze the decisions everything later depends on (`docs/plan.md`, `docs/requirements_matrix.md`, seed split, reporting machine, contribution-% policy). By Friday the LaTeX report skeleton should compile, and everyone should have finished the Stage-0 reading (§5.1) and watched the Tedrake talk.

**Entry criteria.** All members have read §0–§3 of `Topic_3_Project_Plan.md`. Roles A/B/C have been agreed provisionally (§13 Q1). Each member has a GitHub account and a university e-mail (needed for MOSEK). Windows members have admin rights so they can enable WSL2.

**Exit criteria / milestone ("Plan frozen, CI green").**
- [ ] The repo exists with the §9.3 layout and branch protection on `main` (≥ 1 review, no squash merge), and all 3 accounts have merged ≥ 1 PR.
- [ ] GitHub Actions runs `pytest` on `ubuntu-latest` and `windows-latest` with Python 3.12, and the run is green.
- [ ] `docs/env_check.md` has one row per member: OS, Python, core imports OK, Drake/OMPL OK (native or WSL2), MOSEK/SCIP OK.
- [ ] `docs/plan.md` and `docs/requirements_matrix.md` (M1–M5, T1–T4, §3.2 points 1–6 × 3 algorithms, E1–E6) are merged.
- [ ] `report/main.tex` builds to PDF with `latexmk`, and every section file and the `refs.bib` stub exist.
- [ ] The contribution-% policy is signed off in `docs/meetings/week1_kickoff.md`.
- [ ] `docs/notes/<name>.md` holds the Stage-0 summaries (≥ 5 lines each).

##### Member A — Team leader, visibility graph / A* / geometry
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Run the kick-off: walk through §1–§3 and §7.1. Confirm the roles, the review pairs (A↔B, B↔C, C↔A), the weekly sync slot, and the contribution-% policy: % agreed now, revisited in week 7, and based on owned modules, commits and video share (§2.5, §10.8). | `docs/meetings/week1_kickoff.md` | All 3 names are listed and each decision has a one-line rationale. | 2 |
| 2 | Create the GitHub repo `topic3-gcs` and add B and C as collaborators. Protect `main`: require a PR, ≥ 1 approval and passing CI; disable "squash merge" and allow only merge commits. | Repo URL in the README | The settings page shows the rules. A direct push to `main` is rejected. | 1.5 |
| 3 | Add `.github/pull_request_template.md` (checklist: tests, requirement ID touched, AI use logged) and an issue board with columns Week 1…8. Add `CODEOWNERS` that maps `src/gcsplan/visgraph` to A, `decomp`/`gcs` to B, and `prm`/`experiments` to C. | Template, board, `CODEOWNERS` | A test PR shows the template and auto-requests the right reviewer. | 1.5 |
| 4 | Write `docs/plan.md`: the formal definition (§4.1), metrics list (M5 plus collision checks, expanded nodes and peak memory), instance families (M1), seed split (tuning 0–99, reporting ≥ 1000), budgets (single thread, solver limit, PRM* time budget), and the reporting machine (§13 Q2). | `docs/plan.md` (PR) | B and C approve it, and each §13 open question is answered or has an owner and a deadline. | 3 |
| 5 | Draft `docs/requirements_matrix.md` from §2.1–§2.3. Give each row an ID, owner, module, test, report section and target week. Include E1–E6 as rows. | `docs/requirements_matrix.md` | All of M1–M5, T1–T4, 18 §3.2 cells (6 points × 3 algorithms) and E1–E6 are present. | 2 |
| 6 | Write the report skeleton `report/sections/01_intro.tex` and `03_problem.tex`. Each gets headings plus TODO comments that cite the plan sections. | Two `.tex` files | Both compile inside `main.tex`. | 1 |
| 7 | Stage-0 reading for A: LaValle §6.2.4, de Berg ch. 15 (Lemma 15.1, VisibleVertices), Red Blob A*, MR ch. 10, Boyd ch. 2 (skim). | `docs/notes/A.md` | ≥ 5 lines, including a one-paragraph sketch of the bend lemma proof. | 7 |
| 8 | Do the environment check on your own machine, request a MOSEK academic licence, and start `docs/ai_use.md` with the template header. | Row in `env_check.md` | `python -c "import cvxpy, triangle, shapely; print(cvxpy.installed_solvers())"` prints CLARABEL. | 1.5 |

##### Member B — Optimisation lead, decomposition / GCS
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Install the core env. On macOS arm64 or Linux, also run `pip install -r requirements-extra.txt` (drake ≥ 1.58 needs Python 3.12). | Row in `env_check.md` | `from pydrake.geometry.optimization import GraphOfConvexSets` imports. | 2 |
| 2 | Request the MOSEK academic licence and put `mosek.lic` in `~/mosek/` (in WSL2, inside the Linux home). Install PySCIPOpt as the fallback. | Licence installed (never committed) | A 3-variable MISOCP in cvxpy solves with `solver=cp.MOSEK` and with `cp.SCIP`. | 1.5 |
| 3 | Write a solver smoke test that solves a tiny SOCP with Clarabel and skips MOSEK if no licence is found (`pytest.mark.skipif`). | `tests/test_solvers.py` | Passes in CI on both OSes, where MOSEK is skipped. | 1.5 |
| 4 | Write the report skeletons `04_algorithms.tex` (GCS subsection) and `05_analysis.tex` (T2/T3/T4-b stubs as `theorem`/`proof` environments). | Two `.tex` files | They compile, and the theorem environments are defined in the preamble. | 1 |
| 5 | Stage-0 reading: Boyd ch. 2, §3.2.6, §4.4 and §5.1–5.5; EE364A L1–5; CVXPY tutorial; the Underactuated GCS section. | `docs/notes/B.md` | The notes explain why a relaxation gives a lower bound (weak duality / feasible-set inclusion). | 12 |
| 6 | Watch the Tedrake GCS talk and the Marcucci talk (§5.2). List 3 questions about the perspective cone. | Appended to `docs/notes/B.md` | The questions get discussed at Friday's sync. | 2 |
| 7 | Review C's CI PR (B↔C pair). | GitHub review | ≥ 1 substantive comment and an approval. | 0.5 |

##### Member C — Integrator / reproducibility, PRM* / experiments / stats
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Scaffold the §9.3 layout: `src/gcsplan/{geometry,instances,visgraph,decomp,gcs,prm,crosscheck,viz}/__init__.py`, `pyproject.toml` (src layout, `pip install -e .`), `.gitignore` (results/*.jsonl, `*.lic`, LaTeX aux files). | Skeleton PR | `pip install -e . && python -c "import gcsplan"` works. | 2 |
| 2 | Write `requirements.txt` with the core pins from §6 (numpy, scipy, shapely 2.2, networkx, triangle, cvxpy 1.9, clarabel, pyscipopt, …) and `requirements-extra.txt`. Generate the pins with `pip freeze` on a clean Python 3.12 venv. | Both files | A fresh venv installs without errors on Windows natively and on Linux. | 2 |
| 3 | CI: `.github/workflows/ci.yml` with a matrix `os: [ubuntu-latest, windows-latest]`, `python-version: "3.12"`, pip caching, `pytest -q`, plus a LaTeX job (`xu-cheng/latex-action`, root `report/main.tex`) that uploads the PDF as an artifact. | Workflow file | Green badge in the README; the PDF artifact is downloadable. | 3 |
| 4 | Write `tests/test_smoke.py` (imports plus `numpy.random.default_rng(0)` determinism) and `scripts/env_info.py`, which dumps OS, CPU (`py-cpuinfo`), Python, library and solver versions and the git hash to JSON. This is the seed of the §2.4 env recording. | Test + script | Two consecutive runs give identical output apart from the timestamp. | 2 |
| 5 | Write a `docs/env_check.md` template and a WSL2 guide for Windows members: `wsl --install -d Ubuntu-24.04`, deadsnakes `python3.12-venv`, cloning inside `~/` (not `/mnt/c`), and `pip install drake ompl`. | Guide section in the README | Every Windows member reports success in their row. | 2 |
| 6 | Write the report skeletons `06_setup.tex` and `07_results.tex`, with placeholders for E1–E6 and the seed-split paragraph. | Two `.tex` files | They compile. | 1 |
| 7 | Stage-0 reading: LaValle §5.6, MR ch. 10, Red Blob A*, CVXPY tutorial, Boyd ch. 2 (skim). Watch the Tedrake talk. | `docs/notes/C.md` | The notes state the PRM* r(n) formula and the role of γ*. | 7 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Kick-off meeting, Mon, 1.5 h (agenda: item A1). | Meeting notes | All attended. | 1.5 |
| 2 | Joint decisions from §13 Q2–Q5: timing machine (prefer the Linux/WSL2 box with stable clocks), MOSEK vs SCIP, extension (tentative), and LaTeX-in-repo (decided; Overleaf Git sync optional). | Recorded in `docs/plan.md` | No open item without an owner. | 1 |
| 3 | Everyone commits from their own account at least once (e.g. a notes file). | Commits | `git shortlog -sn` shows 3 authors. | 0.5 |
| 4 | Friday sync, 1 h: demo green CI, freeze `plan.md`, discuss the reading questions, and assign week-2 issues on the board. | `docs/meetings/week1_sync.md` | Week-2 cards are assigned. | 1 |

##### Report (LaTeX) work this week
- **C** creates `report/main.tex` from the IEEE conference template (`IEEEtran`, `conference`). It includes amsmath, amsthm (`theorem`, `lemma`, `proof`), `algorithm` + `algpseudocode`, booktabs, graphicx, hyperref and cleveref; uses `\input{sections/...}`; adds `report/refs.bib` and `report/latexmkrc`; and sets up the CI PDF job.
- `report/sections/01_intro.tex`, `02_overview.tex`, `03_problem.tex`, `09_conclusion.tex` (**A**): headings plus TODO comments. In `03`, write the §4.1 Input/Output/Objective definition as prose; it's the frozen formal definition.
- `04_algorithms.tex`, `05_analysis.tex` (**B** creates them; A and C add their own subsection stubs): one `\subsection` per algorithm. Each has six `\paragraph` stubs labelled with §3.2 points 1–6.
- `06_setup.tex`, `07_results.tex` (**C**): the seed split and budget text copied from `docs/plan.md`, plus stubs for E1–E6.
- `08_extension.tex` and `A_appendix.tex` (**A**): the appendix holds the section-owner table, a contribution-% table stub, and an AI-use declaration stub.
- By Friday, `latexmk -pdf main.tex` succeeds locally and in CI, with no undefined references.

##### Reading for this week
- **All:** Red Blob Games A* (§5.1); Modern Robotics ch. 10 videos (10.2.4, 10.3, 10.5); the Tedrake *Planning with GCS* talk https://www.youtube.com/watch?v=JZokn4Pc-YY; Underactuated GCS section https://underactuated.mit.edu/optimization.html (recommended).
- **A:** LaValle §6.2.4 https://lavalle.pl/planning/node271.html; de Berg ch. 15 / Purdue slides https://www.cs.purdue.edu/homes/eps/cs531/slides/vis.pdf; Boyd ch. 2 (skim).
- **B:** Boyd & Vandenberghe https://web.stanford.edu/~boyd/cvxbook/ (ch. 2, §3.2.6, §4.4, §5.1–5.5); EE364A lectures 1–5; CVXPY tutorial https://www.cvxpy.org/tutorial/index.html; Marcucci talk https://www.youtube.com/watch?v=R9DX7Qxf01c.
- **C:** LaValle ch. 5 §5.6 https://lavalle.pl/planning/ch5.pdf; CVXPY tutorial plus the solver page; Boyd ch. 2 (skim); Overleaf IEEE template (§5.6).

##### Pitfalls & tips
- **WSL2:** clone the repo into the Linux filesystem (`~/src`), not `/mnt/c/...`, because I/O there is about 10× slower and line endings break. Set `git config core.autocrlf input` and add a `.gitattributes` with `* text=auto eol=lf`.
- **Drake and OMPL never go in `requirements.txt`.** Windows CI would fail. Guard any test that needs them with `pytest.importorskip("pydrake")`.
- **Licence files:** never commit `mosek.lic`. A MOSEK academic licence is personal; CI must pass using only Clarabel and SCIP.
- **No squash merges** (§7.3). Authorship in the commit history feeds the individual factor. Commit under your own Git identity (`git config user.email` must match your GitHub account).
- **`triangle` wheels:** check the Windows install on day 1. If it fails, record that in `env_check.md` right away so a fallback (shapely triangulation, or WSL2) is decided before week 2.
- **Timing machine:** pick one that is plugged in, has no thermal throttling, and runs the same OS for all 8 weeks. Note the CPU model in `plan.md`.
- **Seed split:** once frozen, tuning seeds 0–99 and reporting seeds ≥ 1000 never change. Changing them after week 3 invalidates E1–E6.
- Log AI use from day 1 in `docs/ai_use.md`. Reconstructing it in week 8 is painful and unconvincing.

##### End-of-week deliverables checklist
- [ ] Repo, branch protection, PR template, CODEOWNERS, issue board — **A**
- [ ] `docs/meetings/week1_kickoff.md` with the contribution-% policy signed — **A**
- [ ] `docs/plan.md` merged (definition, metrics, instance families, seeds, budgets, timing machine) — **A (+all)**
- [ ] `docs/requirements_matrix.md` merged (M1–M5, T1–T4, §3.2 × 3, E1–E6) — **A**
- [ ] Package skeleton, `requirements*.txt`, `pyproject.toml`, `.gitignore`, `.gitattributes` — **C**
- [ ] CI green on Ubuntu + Windows, plus the LaTeX PDF job — **C**
- [ ] `scripts/env_info.py` + `tests/test_smoke.py` — **C**
- [ ] `tests/test_solvers.py` (Clarabel, SCIP, optional MOSEK) — **B**
- [ ] MOSEK licence installed or SCIP fallback confirmed — **A, B, C** (one each)
- [ ] `docs/env_check.md` row (incl. WSL2 / Drake / OMPL status) — **A, B, C**
- [ ] `report/main.tex` + all `sections/*.tex` stubs compile — **C** (main), **A/B/C** (own sections)
- [ ] `docs/notes/A.md`, `B.md`, `C.md` Stage-0 summaries — **A, B, C**
- [ ] `docs/ai_use.md` started — **A** (template), **all** (entries)
- [ ] Week-2 issues assigned on the board — **whole team**

---

#### Week 2: Geometry kernel, instances and first baselines

**Goal of the week.** Build the shared foundations that every later method depends on: a robust geometry kernel, seeded instance families (M1), and the first working version of each baseline. These are the naive visibility graph with our own A\* (M2), the CDT decomposition with its region adjacency graph (start of M3), and PRM\* v1 (M4). The experiment runner skeleton (start of M5) and the report §3 draft also start this week.
**Entry criteria.** All W1 exit items are done: the repo has CI running on Linux and Windows, branch protection is on, and every member has made one commit. `docs/plan.md` and `docs/requirements_matrix.md` are merged. The Python 3.12 venv installs on every OS, and WSL2 works for the Windows members. `report/main.tex` compiles from the IEEE skeleton. MOSEK licences have been requested and SCIP is installed.
**Exit criteria / milestone.**
- [ ] `src/gcsplan/geometry/` is merged, and its degeneracy tests pass on both CI OSes
- [ ] Four instance families can be regenerated from seeds; a PNG gallery is committed
- [ ] The naive visibility graph plus A\* returns L\* on every generated map; A\* agrees with networkx Dijkstra
- [ ] CDT regions are convex and disjoint, and their total area equals the free-space area (tolerance 1e-9)
- [ ] PRM\* v1 finds a path on the "open" maps; every edge is collision-free
- [ ] `experiments/run.py` runs one smoke config end-to-end
- [ ] `report/sections/03_problem.tex` draft is merged

##### Member A: Geometry kernel, naive visibility graph, A\*
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Define the `Polygon` (CCW vertex array, holes not allowed) and `Instance` (bounds, obstacles, s, g) dataclasses. Normalise orientation with the shoelace signed area. | `src/gcsplan/geometry/types.py` | CW input is reversed; area > 0 | 2 |
| 2 | Implement `orient(a,b,c)` with a global `EPS` (relative to the bounding-box scale) that returns −1/0/+1, plus `on_segment`. | `geometry/predicates.py` | Tests on near-collinear triples (perturbations of 1e-12) | 3 |
| 3 | Implement `segment_crosses_interior(p,q,poly)`. A proper crossing counts. Touching a vertex or sliding along an edge does not count unless the midpoint of a sub-segment lies strictly inside the polygon (point-in-polygon by ray casting). | `geometry/visibility.py` | Tests: touching, collinear-along-edge, diagonal of a non-convex polygon, crossing exactly through a vertex | 5 |
| 4 | Remove collinear vertices and duplicate points, and check start/goal validity (the point must not be inside or on an obstacle). | `geometry/cleanup.py` | Property test with hypothesis or random seeds | 2 |
| 5 | Build the naive O(n³) visibility graph: for every vertex pair, test against all edges. Prune each polygon's own interior diagonals. Add s and g. | `src/gcsplan/visgraph/naive.py` | It is the oracle that the W3 sweep must equal | 4 |
| 6 | Write our own A\* with `heapq`, lazy deletion and h = Euclidean distance. It returns the path, the length, the number of expanded nodes, and `None` when the open set becomes empty (T4). | `src/gcsplan/visgraph/astar.py` | Equals `networkx.dijkstra_path_length` on 200 maps (tolerance 1e-9) | 3 |
| 7 | Write the tests, then review C's generator PR, checking that the generator calls the kernel predicates. | `tests/test_geometry.py`, `tests/test_visgraph_naive.py` | CI green; coverage of `geometry/` ≥ 90% | 3 |
| 8 | Draft report §3 (formal definition, complexity landscape table). | `report/sections/03_problem.tex` | Compiles; cites Lee 1978, Hershberger–Suri, Canny–Reif, Reif | 4 |

##### Member B: CDT decomposition and region graph
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Convert an `Instance` into the planar straight-line graph (PSLG) dict that `triangle` expects: `vertices`, `segments` (boundary + obstacles), and `holes` (one interior point per obstacle via `shapely.Polygon.representative_point`). | `src/gcsplan/decomp/pslg.py` | Round-trip test on a non-convex obstacle | 3 |
| 2 | Run `triangle.triangulate(pslg, 'p')`, using only the constrained Delaunay triangulation and no Steiner/quality flags by default. Expose an optional `'q'`/`'a'` area flag for later region-count control (E4). | `decomp/cdt.py` | No triangle centroid lies inside an obstacle | 3 |
| 3 | Convert each triangle into an H-polytope `(A, b)` with outward normals, and keep its V-form too. | `decomp/region.py` (`ConvexRegion`) | `A @ v <= b + EPS` for every vertex | 2 |
| 4 | Build the region adjacency graph. Two regions are adjacent if they share an edge; detect this by hashing sorted vertex-index pairs. Store the shared facet as a segment. | `decomp/adjacency.py` | Edge count equals the number of interior edges of the triangulation | 3 |
| 5 | Write tests: every region is convex, the pairwise intersection areas are about 0, and the sum of the areas equals `shapely` free-space area. | `tests/test_decomp_cdt.py` | Passes on all four instance families | 3 |
| 6 | Write `locate(point)`, which returns the region containing s and g, via `shapely.STRtree`. | `decomp/locate.py` | s and g each map to exactly one region | 2 |
| 7 | Draft the GCS reformulation and the NP-hardness statement for §3 (the Hamiltonian-path reduction sketch). The full proof is a W3 task. | `report/sections/03_problem.tex` (GCS subsection) | Definitions match §4.1 of the plan | 3 |
| 8 | Do the Stage-2/3 reading: the SIAM paper §2–3 and §5.1. | `docs/notes/B.md` | 10-line summary of the MICP variables | 5 |

##### Member C: Instances, PRM\* v1, runner skeleton
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Generate random convex obstacles: take the convex hull of k random points, then place them by rejection sampling against `shapely` buffered unions. Use `numpy.random.default_rng(seed)` only. | `src/gcsplan/instances/random_convex.py` | Same seed gives a byte-identical JSON; no overlaps | 3 |
| 2 | Generate random non-convex obstacles: star-shaped polygons with random radii and sorted angles (polygenerator is optional). | `instances/random_nonconvex.py` | Each polygon `is_valid` and simple | 2 |
| 3 | Generate the maze: a recursive-backtracker grid maze whose walls are thin rectangles, following the GCS/FPP maze scheme. Also hand-make traps: a spiral, a narrow gap, and an enclosed goal (infeasible, for E6). | `instances/maze.py`, `instances/traps/*.json` | The maze is perfect (spanning tree); the trap files load | 4 |
| 4 | Write a JSON loader/saver and a gallery script. | `instances/io.py`, `scripts/gallery.py` → `report/figures/instances_gallery.png` | Gallery shows the 4 families | 2 |
| 5 | Build PRM\* v1: uniform free samples; r(n) = γ(log n/n)^{1/2} with γ from §4.5 of the plan; `scipy.spatial.cKDTree.query_ball_point`; edge checks with `STRtree.query(LineString, predicate='crosses')` together with A's interior test; and an A\* query (import A's A\*). | `src/gcsplan/prm/prmstar.py` | Edge test is consistent with the kernel; γ\* formula unit-tested | 6 |
| 6 | Write the runner skeleton: YAML config → loop over (instance, method, seed) → a fresh `subprocess` per run → one dict per run, printed to stdout. Rich JSONL with environment info and the git hash comes in W3. | `experiments/run.py`, `experiments/configs/smoke.yaml` | `python experiments/run.py experiments/configs/smoke.yaml` succeeds | 4 |
| 7 | Write the tests for the generators and PRM\*. | `tests/test_instances.py`, `tests/test_prm.py` | CI green on both OSes | 3 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Hold a Monday sync to freeze the `Instance` JSON schema and the `EPS` policy before anyone codes against them. | `docs/meetings/w2-mon.md` | Schema doc merged first | 1 |
| 2 | Review PRs in pairs: A↔B (geometry used by decomp), C↔A (generator/oracle), B↔C (runner hooks). Use non-squash merges. | Merged PRs | ≥ 1 approval each | 2 |
| 3 | Run an integration test: one maze through the naive visibility graph, the CDT region graph and PRM\*, plotted together. | `scripts/w2_demo.py` → `media/w2_demo.png` | The three outputs overlay correctly | 2 |
| 4 | Hold a Friday sync: update the requirements matrix (M1 done, M2/M3/M4 partial) and `docs/ai_use.md`. | Updated `docs/` | Matrix reflects reality | 1 |

##### Report (LaTeX) work this week
- `report/sections/03_problem.tex`: A writes the input, output and objective, the complexity-landscape table (2D in P, 3D NP-hard, mover's problem PSPACE-hard, GCS NP-hard), and a theorem environment for the problem definition. B adds the "GCS reformulation" subsection: the sets X_v, the edge cost, and the statement of Marcucci et al. Thm 1 with a reduction sketch. This draft feeds §3.2 point 1.
- `report/sections/06_setup.tex`: C writes a stub covering the instance families, the seed split (tuning 0–99 / reporting 1000+), and the gallery figure.
- `report/refs.bib`: everyone adds every source cited this week. Verify the Lee 1978 and Canny–Reif entries against the primary sources (see §12 of the plan).

##### Reading for this week
- **All:** the Tedrake GCS talk (§5.2), if not finished in W1.
- **A:** de Berg ch. 15 (Lemma 15.1, VisibleVertices) and the Purdue slides; Lozano-Pérez & Wesley 1979 (§5.4).
- **B:** *Robotic Manipulation* "Motion Planning" (§5.3); Marcucci et al. SIAM 2024 §2–3 and §5.1 (https://arxiv.org/abs/2101.11565); the Marcucci talk (§5.2).
- **C:** Karaman & Frazzoli §2 and §3.3 (https://arxiv.org/abs/1105.1186); the PRM part of *Robotic Manipulation* (§5.3); the MIT 6.4210 planning lecture.

##### Pitfalls & tips
- Use a **relative** `EPS` (scaled by the map size), not an absolute 1e-9. Mazes with unit cells and random maps in [0,100]² behave differently.
- "Touching is allowed, crossing the interior is not." The shortest path grazes vertices, so a test that rejects touching makes the visibility graph wrong (T1).
- `triangle` needs a hole point *strictly inside* each obstacle. A centroid fails for non-convex shapes, so use `representative_point()`.
- Do not use `random` or `np.random.seed`. Pass a `Generator` everywhere, or PRM\* runs become irreproducible (§2.4).
- Keep the naive visibility graph forever: it is the W3 sweep's oracle, and it supplies the E2 "naive" curve.
- Do not start on GCS optimisation this week (that is W3). B should make the `ConvexRegion` `(A, b)` API clean, because the perspective constraints A z ≤ b·y read it directly.
- Windows CI: `triangle` wheels exist for 3.12. If the build fails, pin the version rather than moving that test to WSL.

##### End-of-week deliverables checklist
- [ ] `geometry/` + degeneracy tests merged (A)
- [ ] `visgraph/naive.py` + `astar.py`, matches networkx on 200 maps (A)
- [ ] `decomp/` CDT + adjacency + `locate`, area test passing (B)
- [ ] `instances/` with 4 families + `report/figures/instances_gallery.png` (C)
- [ ] `prm/prmstar.py` v1 + tests (C)
- [ ] `experiments/run.py` + `smoke.yaml` running (C)
- [ ] `report/sections/03_problem.tex` draft compiles (A, B)
- [ ] `media/w2_demo.png` integration figure (All)
- [ ] Requirements matrix, meeting notes and `docs/ai_use.md` updated (A)
- [ ] Each member has ≥ 3 commits from their own account this week (All)

---

#### Week 3: Fast baselines, GCS v1 and the first end-to-end results

**Goal of the week.** Replace the W2 prototypes with the algorithms we will actually report: the O(n² log n) rotational-sweep visibility graph, Hertel–Mehlhorn regions, GCS v1 (relaxation plus convex restriction) and the finished PRM\*. Make the runner write full JSONL records, so the first baseline table (L\*, L_gcs, L_prm on 10 tuning maps) comes from a script. The proofs for T1, T2 and the PRM\* guarantees become LaTeX drafts.

**Entry criteria (W2 exit).** The following are merged on `main` with green CI:
- `geometry/` robust predicates;
- seeded generators (convex, non-convex, maze, traps);
- naive O(n³) visibility graph plus own A\*;
- CDT plus region adjacency graph;
- PRM\* v1;
- runner skeleton.

`report/sections/03_problem.tex` has its formal-definition draft.

**Exit criteria / milestone.**
- [ ] Sweep equals naive on 200 random tuning maps (same edge set, same L\*).
- [ ] HM regions are convex and disjoint, their total area equals the free area, and there are ≤ 4× fewer pieces than CDT triangles.
- [ ] On CDT and HM, the GCS relaxation LB and the restricted UB both match L\* to within 1e-6.
- [ ] PRM\* tests pass for both the radius and the k-nearest variants.
- [ ] `experiments/run.py` writes JSONL with the environment block and the git hash.
- [ ] `results/milestone_w3.md` (seeds 0–9) is generated by a script (M5 columns partly filled).
- [ ] The T1, T2 and PRM\* proof drafts compile.

##### Member A: Geometry and visibility graph (sweep)
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Implement Lee's rotational sweep. Per vertex p, sort the other vertices by `atan2` angle, breaking ties by distance. Initialise the status with the edges crossed by the ray at angle 0. Keep the status in `sortedcontainers.SortedList` keyed by ray-hit distance. | `src/gcsplan/visgraph/sweep.py` | Unit tests on a square, an L-shape and collinear vertices | 8 |
| 2 | Handle the degenerate cases: several vertices on one ray (de Berg's `w_{i-1}` rule), and segments running along the boundary or through a polygon's own diagonal (interior test via the midpoint) | same file plus `tests/visgraph/test_degenerate.py` | Passes the hand-made collinear and touching cases | 5 |
| 3 | Add a hypothesis-style property test that checks naive equals sweep (edge sets and A\* lengths) | `tests/visgraph/test_sweep_vs_naive.py` | 200 seeds from 0–99 × 2 families, all equal | 3 |
| 4 | Optional pruning flag: keep only supporting/tangent edges at convex vertices (an E4(iv) hook, off by default) | `sweep.py` `prune=` argument | Same L\* with the flag on and off on 50 maps | 3 |
| 5 | Optimum oracle API: `optimal_length(instance) -> (L*, path, stats)` with expanded-node and edge counts, for C's runner (M5) | `src/gcsplan/visgraph/oracle.py` | Called by the runner smoke test | 2 |
| 6 | Quick timing sanity check of naive vs sweep at n = 16…512 with `time.perf_counter` (not the final E2 run) | `docs/notes/A_w3_timing.md` | Sweep is faster for n ≥ 128 | 1 |
| 7 | Draft T1: bend lemma (three cases, §4.2), sweep invariant and termination, A\* consistency proof, O(n² log n) time and O(n²) space | `report/sections/05_analysis.tex` (VG subsection) | Compiles, with `theorem` and `proof` environments | 5 |
| 8 | Review B's HM PR, checking that it calls the geometry predicates correctly | PR review | Approved or changes requested | 1 |

##### Member B: Decomposition and GCS v1
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Hertel–Mehlhorn: starting from the CDT, greedily remove a diagonal when both incident pieces stay convex (reflex-vertex test with A's `orient`). Rebuild the adjacency graph from the shared edges. | `src/gcsplan/decomp/hertel_mehlhorn.py` | Tests: convex, disjoint, area equals free area (shapely, tol 1e-9), count ≤ 4·OPT bound noted | 6 |
| 2 | Convert each region to H-form (A, b) from its CCW vertices. Write the region graph as directed edges u→v for every adjacency. Add s and t as point sets attached to their containing regions. | `src/gcsplan/gcs/graph.py` | s and t are located correctly on 20 maps | 4 |
| 3 | GCS relaxation in cvxpy (§4.4): y_e ∈ [0,1], z_e, z′_e; flow constraints and spatial conservation; perspective H-cones `A z ≤ b y`; cost `sum(cp.norm(z′−z, 2))`; solver `cp.CLARABEL` | `src/gcsplan/gcs/relaxation.py` | Status `optimal`; LB ≤ L\* on 50 maps | 8 |
| 4 | Convex restriction: for a fixed region sequence, minimise the polyline length with x_i ∈ X_{v_i} ∩ X_{v_{i+1}}. Temporary rounding: pick the greedy max-y_e path (randomised rounding comes in W4). | `src/gcsplan/gcs/restriction.py` | UB ≥ LB; on CDT and HM, \|UB − L\*\| < 1e-6 | 5 |
| 5 | Log `n_regions`, `n_edges`, build time vs solve time (`problem.compilation_time` / `solver_stats.solve_time`) for the M5 offline/online split | returned `stats` dict | Fields present in the runner JSONL | 2 |
| 6 | Draft T2: Hamiltonian-path reduction (Thm 1), MICP statement, proof that the relaxation gives a lower bound, definitions of δ_relax and δ_opt | `report/sections/03_problem.tex` (GCS subsection) and `05_analysis.tex` | Compiles; cites arXiv 2101.11565 | 5 |
| 7 | Review C's runner PR, checking the GCS call path and timeouts | PR review | Approved | 1 |

##### Member C: Infrastructure, PRM\* and the runner
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Finish PRM\*. Radius r(n) = γ(log n/n)^{1/2} with γ = 1.1·γ\* computed from μ(X_free) (§4.5). Add a k-nearest variant with k = ⌈k_PRM log n⌉, k_PRM = 2e. Use `scipy.spatial.cKDTree.query_ball_point` / `query`. | `src/gcsplan/prm/prmstar.py` | Formula tests; the average k grows like log n | 5 |
| 2 | Union-find (path compression plus union by rank) for an early s–t connectivity check; edge collision checks via a shapely `STRtree` plus A's predicate | `src/gcsplan/prm/unionfind.py` | Tests: unions and finds; trap map reports "no path" | 3 |
| 3 | Count collision checks and expanded nodes; equal time budget parameter (`budget_s`) | `prmstar.py` stats | Fields in JSONL | 2 |
| 4 | Runner: YAML → one fresh `subprocess` per run (`OMP_NUM_THREADS=1`) → one JSONL line holding metrics, seed, config hash, `git rev-parse HEAD`, `platform`, `cpuinfo`, package and solver versions, `ru_maxrss` and `tracemalloc` peak (§2.4) | `experiments/run.py`, `results/env.json` | Schema test; the run survives a crashing child process | 6 |
| 5 | Milestone config: seeds 0–9, 2 families, all three methods; PRM\* with 10 seeds per map (full 50–100 in E1) | `experiments/configs/milestone_w3.yaml` | Runs in < 15 min | 2 |
| 6 | Table script: group by map, report L\*, L_gcs (CDT, HM), L_prm median + IQR, gap vs L\*, #regions, times | `analysis/tables.py` → `results/milestone_w3.md` | Regenerated with one command | 3 |
| 7 | Draft the PRM\* guarantees: probabilistic completeness (K&F Thm 22), asymptotic optimality (Thm 34), O(n log n), no infeasibility certificate (T4) | `report/sections/05_analysis.tex` (PRM\* subsection) | Compiles | 4 |
| 8 | Review A's sweep PR (test coverage, seeds) | PR review | Approved | 1 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Weekly sync: walk through the milestone table and any rows where L_gcs ≠ L\* or PRM\* failed | `docs/meetings/w3.md` | Action items assigned | 1 |
| 2 | Freeze the JSONL schema and metric names (M5) before W4's E1 config freeze | `docs/plan.md` "Metrics" section updated | All three members approve the PR | 1 |
| 3 | Update the requirements matrix: M2, M3 (partial), M4 and T1/T2 drafts → "in progress / evidence" | `docs/requirements_matrix.md` | Links to files | 0.5 |
| 4 | Log this week's AI use | `docs/ai_use.md` | One entry per member | 0.5 |

##### Report (LaTeX) work this week
- `report/sections/03_problem.tex`: A finishes §3 (complexity-landscape table: P / NP-hard 3D / PSPACE). B adds the GCS reformulation and the statement of NP-hardness.
- `report/sections/04_algorithms.tex`: created. Pseudocode with `algorithm` + `algpseudocode` for the sweep and A\* (A), HM and the relaxation/restriction (B), and PRM\* with union-find (C).
- `report/sections/05_analysis.tex`: created with the T1 (A), T2 (B) and PRM\* guarantee (C) subsections. It covers §3.2 points 1–3 per algorithm, with `\todo{}` placeholders for points 4–6.
- `report/refs.bib`: add Lee 1978, Lozano-Pérez & Wesley 1979, Marcucci 2024 (SIAM), Karaman & Frazzoli 2011 and Hertel–Mehlhorn 1983. Check every venue and year against the primary source.

##### Reading for this week
- **A:** de Berg ch. 15 (VisibleVertices, degeneracies) and the Purdue slides (§5.1); Lozano-Pérez & Wesley 1979 (§5.4).
- **B:** Marcucci et al. SIAM 2024, §3 (NP-hardness), §4.1 (perspective) and §5.1, 5.3 (https://arxiv.org/abs/2101.11565); Boyd & Vandenberghe §3.2.6 and §4.4 (https://web.stanford.edu/~boyd/cvxbook/); Underactuated GCS section (https://underactuated.mit.edu/optimization.html).
- **C:** Karaman & Frazzoli §3.3 and Thms 22 and 34 (https://arxiv.org/abs/1105.1186); OMPL benchmark page (https://ompl.kavrakilab.org/benchmark.html) for the JSONL fields.

##### Pitfalls & tips
- Sweep: compare BST keys at the *current* ray angle. A static key breaks the `SortedList` order. Recompute the distance through a comparator object, or delete and reinsert the edges at each event.
- Diagonals of the same polygon (both endpoints on one obstacle) can pass through the obstacle's interior while crossing no edge. Test the midpoint for containment.
- cvxpy: build the constraints with vectorised `A @ z <= b * y` per edge, not scalar loops. Otherwise compile time dominates. Log compile and solve times separately.
- A restriction UB that differs from L\* on CDT means the s/t attachment or the intersection constraint X_u ∩ X_v is wrong; the theory does not allow a gap there. Debug this before W4.
- Use the PRM\* free-area μ(X_free) from shapely's `area`, not the bounding box. Otherwise γ\* is overestimated.
- Use tuning seeds 0–99 only. Never touch seeds 1000+ this week (§2.4).

##### End-of-week deliverables checklist
- [ ] `visgraph/sweep.py` with naive equivalence on 200 maps (A)
- [ ] `visgraph/oracle.py` used by the runner (A)
- [ ] `decomp/hertel_mehlhorn.py` with tests (B)
- [ ] `gcs/relaxation.py` + `gcs/restriction.py`, LB = UB = L\* on exact decompositions (B)
- [ ] `prm/prmstar.py` with radius and k-nearest variants plus union-find (C)
- [ ] `experiments/run.py` writing JSONL with the env and git hash (C)
- [ ] `results/milestone_w3.md` generated by a script (C)
- [ ] T1, T2 and PRM\* drafts in `05_analysis.tex`; `04_algorithms.tex` created (A, B, C)
- [ ] Metrics schema frozen; requirements matrix updated (All)

---

#### Week 4: Exact GCS, more decompositions, cross-checks and the E1 freeze

**Goal of the week.** Finish the full method suite for requirement M3. That means the exact GCS MICP, randomised rounding with an early-stop certificate, and two more decomposition families. Then check every method against an outside reference (Drake, OMPL, pyvisgraph) and build the stats module. The week ends with the **E1 configuration frozen** and the first E1 batch running on the official timing machine.

**Entry criteria (from the W3 exit).**
- The sweep visibility graph equals the naive one on 200 maps.
- CDT and Hertel–Mehlhorn are merged.
- GCS v1 (relaxation + convex restriction) passes the "rounded ≈ L\* on exact decompositions" test.
- PRM\* (radius and k-nearest, union-find) is merged.
- The runner writes JSONL with env + git hash.
- `results/milestone_w3.md` exists, with 10 tuning maps.
- MOSEK licences are active, or SCIP has been chosen as the fallback.

**Exit criteria / milestone**
- [ ] `gcs/micp.py`, `gcs/rounding.py` merged; on maps with ≤ 40 regions, LB ≤ MICP ≤ every rounded UB holds, and MICP = L\* on CDT/HM.
- [ ] Trapezoidal and axis-aligned box decompositions merged, each with a region-count parameter.
- [ ] Cross-check table: Drake GCS vs ours (20 maps), OMPL PRMstar vs ours, pyvisgraph vs ours.
- [ ] `analysis/stats.py` merged with unit tests.
- [ ] `experiments/configs/e1.yaml` tagged `e1-frozen`; at least 25% of E1 runs are in `results/e1/`.

##### Member A: optimum oracle, cross-checks, E1 coordination
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Wrap the sweep and A\* in an oracle `optimal_length(instance) -> (L*, path, stats)`. Cache the result keyed by an instance hash (SHA-1 of the canonical vertex list + seed), so E1 never recomputes L\*. | `src/gcsplan/visgraph/oracle.py`, `results/oracle_cache/*.json` | Cached value equals a fresh run; the cache is invalidated when the geometry changes | 4 |
| 2 | Instrument A\* counters: expanded nodes, heap pushes, edges tested. Export them in the runner's metrics dict (M5 "expanded nodes"). | Updated `visgraph/astar.py` | The counters appear in the JSONL; tests check the counts on a 3-obstacle hand map | 2 |
| 3 | pyvisgraph cross-check (WSL2/macOS): build its graph on 100 maps, then compare edge sets (after ε-rounding) and shortest lengths. | `src/gcsplan/crosscheck/vg_pyvisgraph.py`, `crosscheck/vg_table.csv` | Lengths agree within 1e-6; every edge-set difference is explained (collinear/touching cases) | 4 |
| 4 | Optional: validate L\* on 5 Polyanya benchmark meshes with published optimal lengths. | `crosscheck/vg_polyanya.csv` | Relative error < 1e-6 | 2 |
| 5 | Run the E1 freeze meeting (see Whole team). Record the final instance families, sizes, budgets and seed ranges in `docs/plan.md`. | `docs/plan.md` §E1, `docs/meetings/w4.md` | All three members approve the PR | 2 |
| 6 | Review B's trapezoid PR, focusing on vertical-ray degeneracies (vertical edges, shared x-coordinates) and how the geometry kernel's ε is used. | PR review comments | ≥ 1 approved review | 2 |
| 7 | Write sweep + A\* pseudocode (`algorithm`/`algpseudocode`) and the T4(a) infeasibility paragraph (an empty open list is the certificate). | `report/sections/04_algorithms.tex`, `05_analysis.tex` | Compiles; the sweep invariant is stated as a lemma | 4 |
| 8 | Update `docs/requirements_matrix.md` for M2, M5, T1 and T4 evidence. | Updated matrix | Every row links to a file | 1 |

##### Member B: GCS v2 (MICP + rounding) and decompositions
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Write the full MICP in cvxpy. Declare `cp.Variable(boolean=True)` for each y_e, add the lifted z_e, z'_e, and impose the perspective constraints A z ≤ b·y on both ends of each edge. Add flow and spatial conservation, degree ≤ 1, the 2-cycle cut y_uv + y_vu ≤ 1, and the cost Σ‖z'_e − z_e‖₂. One switch `relax=True/False` shares the model between MICP and relaxation. | `src/gcsplan/gcs/micp.py` | Test: LB ≤ MICP on 30 small maps; MICP = L\* (1e-5) on CDT/HM | 8 |
| 2 | Add a solver adapter: MOSEK first, SCIP via PySCIPOpt as fallback. Set threads = 1, a time limit and a MIP gap of 1e-6. Log the solver name, version and status. | `gcs/solvers.py` | The same objective from both solvers on 10 maps; time-outs are flagged rather than crashing | 3 |
| 3 | Randomised rounding: a seeded `default_rng` DFS from s that picks outgoing edges with probability ∝ y_e and backtracks at dead ends. Keep N unique paths within M trials, solve the convex restriction for each, and keep the best UB. Stop early when (UB−LB)/LB < 1e-6 and set `certified_optimal=True`. | `gcs/rounding.py` | UB ≥ MICP always; same seed gives the same path; the early-stop flag is tested | 6 |
| 4 | Trapezoidal decomposition: a vertical-sweep slab decomposition, with each trapezoid stored as an H-polytope and a shared-boundary adjacency graph. | `src/gcsplan/decomp/trapezoid.py` | Regions are convex and disjoint, their total area equals the free area (1e-9), and there are O(n) regions | 6 |
| 5 | Axis-aligned boxes: a grid of resolution h. Mark free cells, then greedily merge them into maximal boxes. Allow overlaps, as FPP needs. Edges connect boxes whose intersection is non-empty. `h` controls the region count. | `decomp/boxes.py` | Boxes are obstacle-free (shapely); a narrow-gap map shows the expected under-cover | 5 |
| 6 | Drake cross-check in WSL2: build `GraphOfConvexSets` from our regions, call `SolveShortestPath` with `convex_relaxation=True/False`, and compare LB/UB on 20 maps. | `crosscheck/gcs_drake.py`, `crosscheck/gcs_table.csv` | |LB_ours − LB_drake|/LB < 1e-4 | 4 |
| 7 | Write the T2 MICP formulation and LB ≤ OPT ≤ UB proof, plus the rounding pseudocode. | `report/sections/03_problem.tex` (GCS part), `04_algorithms.tex` | Proof complete; the Hamiltonian-path reduction is cited (SIAM Thm 1) | 4 |

##### Member C: stats module, OMPL cross-check, E1 freeze and launch
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Build the stats module with `median_iqr`, `bootstrap_ci` (10k resamples, seeded), `paired_wilcoxon` (`scipy.stats.wilcoxon`), `mannwhitney` and `holm` (`statsmodels multipletests(method="holm")`). Report the matched-pairs rank-biserial r as the effect size. | `analysis/stats.py`, `tests/test_stats.py` | Tests on synthetic data with known shifts; Holm matches a hand-computed example | 6 |
| 2 | OMPL cross-check (WSL2): run `PRMstar` with the same bounds, validity checker and time budget on 20 maps × 50 seeds, and compare the median cost/L\*. | `crosscheck/prm_ompl.py`, `crosscheck/prm_table.csv` | The medians are in the same range, and differences are explained (OMPL's γ, k vs r) | 5 |
| 3 | Write the E1 config: families {convex, non-convex, maze, trap} × 3 sizes. Use ≥ 30 reporting maps per cell (seeds 1000+), PRM\* 50 seeds per map, GCS rounding ≥ 30 seeds, an equal time budget, single-thread env vars, and decompositions {CDT, HM, trapezoid, boxes}. | `experiments/configs/e1.yaml` | It loads; a dry-run prints the total run count and estimated hours | 3 |
| 4 | Harden the runner: per-run timeout, resume (skip run IDs already in the JSONL), `ru_maxrss` + `tracemalloc` peak, and a separate record of the cvxpy compile time and the solver time. | `experiments/run.py` | Killing and restarting the runner leaves no duplicates | 4 |
| 5 | Launch E1 on the timing machine (`nohup`/`tmux`) and check progress daily. | `results/e1/*.jsonl`, `results/e1/env.json` | ≥ 25% complete by Sunday; no NaN metrics | 3 |
| 6 | Write the first E1 table generator: median [IQR] for length, gap vs L\*, offline/online time, #regions, success and peak memory. | `analysis/tables.py` → `report/tables/e1_partial.tex` | It renders a partial table from the partial data | 3 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Hold the E1 freeze meeting (Tue): check the budgets for fairness, confirm the tuning/reporting split (§2.4), and agree that **no algorithm changes after the tag** except bug fixes, which force a re-run. | `docs/meetings/w4.md`, git tag `e1-frozen` | All three sign off | 1.5 ×3 |
| 2 | Cross-review PRs: A→B (trapezoid), B→C (runner GCS path), C→A (oracle). | Approved PRs | Each member gets ≥ 1 review | 2 ×3 |
| 3 | Friday sync: go through the cross-check tables and decide the appendix format. | Updated `docs/requirements_matrix.md` | M2–M4 rows have cross-check evidence | 1 ×3 |

##### Report (LaTeX) work this week
- `report/sections/03_problem.tex`: B adds the MICP and the LB ≤ OPT ≤ UB proof (T2). A polishes the complexity-landscape table.
- `report/sections/04_algorithms.tex`, which is new:
  - A writes the sweep + A\* pseudocode;
  - B writes the decomposition variants (CDT, HM, trapezoid, boxes) and the rounding pseudocode;
  - C writes the PRM\* pseudocode.
- `report/sections/05_analysis.tex`: A drafts T4(a); B drafts T4(b) ("relative to the cover").
- `report/sections/06_setup.tex`: C writes the instance families, seed split, budgets, hardware/software and statistics methods (matching `analysis/stats.py`).
- `report/sections/A_appendix.tex`: C imports the three cross-check CSVs via `pgfplotstable` or the generated `.tex`.

##### Reading for this week
- **A:** Lozano-Pérez & Wesley 1979 (https://www.cs.columbia.edu/~allen/F15/NOTES/vgraph.lozano.pdf), for the infeasibility discussion. The OMPL benchmark page (https://ompl.kavrakilab.org/benchmark.html), for the E1 fairness rules.
- **B:**
  - Marcucci et al. SIAM 2024 §5.1, §5.3, §7 (https://arxiv.org/abs/2101.11565);
  - Science Robotics 2023 §4.2 on rounding (https://arxiv.org/abs/2205.04422);
  - FPP §II–III on box covers (https://arxiv.org/abs/2305.01072);
  - the Drake GCS API (https://drake.mit.edu/pydrake/pydrake.geometry.optimization.html).
- **C:**
  - Demšar 2006 (https://www.jmlr.org/papers/v7/demsar06a.html);
  - the scipy `wilcoxon` / `mannwhitneyu` docs and statsmodels `multipletests` (§5.6);
  - Moll et al. on OMPL benchmarking.

##### Pitfalls & tips
- **Check MICP feasibility.** Without degree ≤ 1 and the 2-cycle cuts the MICP is still correct, but the relaxation is much weaker. Report which constraints are used, because this affects the E5 gaps later.
- **cvxpy and solvers.** Confirm that your cvxpy build lists SCIP for mixed-integer SOCP (`cp.installed_solvers()`). If it doesn't, call PySCIPOpt directly for the MICP and keep cvxpy for the relaxation.
- **Overlapping boxes:**
  - the edge constraint must force the shared point to lie in X_u ∩ X_v;
  - boxes that touch only at a corner count as an edge only if you decide so, and that decision must be documented;
  - narrow gaps cause "false infeasibility", which is useful material for E6 in W6. Log it now; don't fix it.
- **Seeded rounding.** Use one `default_rng(seed)` per rounding call and never the global `np.random`. Otherwise the ≥ 30 rounding seeds are not reproducible.
- **Drake and our model differ in tolerances.** Compare relative gaps and solver status, not raw floats. Run Drake with `parallelism=1` (§6).
- **Freezing E1 is a contract.** Any later code change that affects E1 metrics must bump the tag and trigger a re-run. Write that rule into `docs/plan.md`.
- **Leave E2–E6 alone.** Log–log scaling, profiling, ablations, the gap CDF and infeasibility belong to W5–W6. Only collect the raw counters they will need.
- **Time the right thing.** Keep the cvxpy compile time separate from the solver time from day 1 (§12 risk).

##### End-of-week deliverables checklist
- [ ] `gcs/micp.py`, `gcs/solvers.py`, `gcs/rounding.py` with tests (B)
- [ ] `decomp/trapezoid.py`, `decomp/boxes.py` with tests (B)
- [ ] `crosscheck/gcs_table.csv` from Drake (B)
- [ ] `visgraph/oracle.py` + L\* cache + A\* counters (A)
- [ ] `crosscheck/vg_table.csv` from pyvisgraph (A)
- [ ] `analysis/stats.py` + tests (C)
- [ ] `crosscheck/prm_table.csv` from OMPL (C)
- [ ] `experiments/configs/e1.yaml`, tag `e1-frozen`, E1 ≥ 25% complete (C)
- [ ] `report/tables/e1_partial.tex` (C)
- [ ] Report sections 03/04/05/06 + appendix updated as listed (A, B, C)
- [ ] `docs/meetings/w4.md`, updated `docs/requirements_matrix.md`, `docs/ai_use.md` entries (All)

---

#### Week 5: Finish E1, scaling and profiling (E2/E3), paper reproduction, extension kick-off

**Goal of the week.** Close the main minimum-requirement experiment E1 (M5) on the reporting machine and freeze its results. Then produce the empirical-validation evidence for §3.2 point 4: E2 log–log scaling with fitted slopes and E3 profiling. Reproduce the paper's headline numbers (maze tightness, Euclidean tightness, FPP-style scaling). Once E1 passes the gate, start the Bézier+velocity GCS extension at the design level only.

**Entry criteria.**
- From W4: GCS v2 is merged, with the MICP on MOSEK/SCIP, seeded randomised rounding and the early-stop certificate.
- Trapezoidal and box decompositions are merged and expose a region-count parameter.
- The Drake, OMPL and pyvisgraph cross-check table is in `crosscheck/`.
- `analysis/stats.py` (median, IQR, CI) is merged.
- The E1 config is frozen in `experiments/configs/e1.yaml` and at least part of the E1 runs exist in `results/e1/`.

**Exit criteria / milestone.**
- [ ] E1 is 100% complete: every cell has ≥ 30 reporting maps (seeds 1000+), and PRM\* has 50–100 seeds per map. Failures and timeouts are logged, not dropped.
- [ ] `results/e1/` is tagged in Git (`e1-final`), and every JSONL carries the env block and the commit hash.
- [ ] Three E2 log–log figures (visibility graph, GCS, PRM\*), each with a fitted slope ± SE and a theory overlay.
- [ ] An E3 profile bar chart for each method.
- [ ] The paper-reproduction table (maze δ_relax, Euclidean tightness, scaling vs #boxes) has a written explanation of any differences.
- [ ] The "E1 done" gate is recorded in `docs/meetings/`, and `docs/extension_design.md` (Bézier GCS) has been reviewed.

##### Member A: Geometry lead, E2/E3 for the visibility graph, E1 sanity checks
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Run a sanity check on the E1 output: assert L_method ≥ L\* − 1e-6 for every run, and flag violations | `analysis/checks/e1_sanity.py`, report in `results/e1/sanity.txt` | 0 violations, or each one traced to an issue | 2 |
| 2 | E2 for the visibility graph: n = 2⁴…2¹¹ on random non-convex maps (5 seeds per n); time the naive O(n³) and sweep builds with `time.perf_counter`, 7 repeats, median, `OMP_NUM_THREADS=1` | `experiments/configs/e2_vg.yaml`, `results/e2/vg.jsonl` | All sizes done; naive is capped by a time limit, and capped runs are marked as censored | 4 |
| 3 | Fit `scipy.stats.linregress` on log n vs log t, using only n ≥ 2⁷ (the asymptotic regime). Overlay c·n³ and c·n² log n | `report/figures/e2_vg_loglog.pdf` via `analysis/plots.py` | Naive slope ≈ 3; sweep slope ≈ 2.0–2.3; SE is shown | 3 |
| 4 | E3: profile the sweep with `cProfile` and `line_profiler`, splitting the time into angular sort, BST insert/delete (`sortedcontainers`) and visibility test. Also record A\* expanded nodes against \|V\| | `results/e3/vg_profile.json`, `report/figures/e3_vg.pdf` | The shares sum to ≥ 90% of the runtime | 3 |
| 5 | Write the T1 empirical paragraph that links the slope to the sweep's data structures (§3.2 points 3 and 4) | `report/sections/05_analysis.tex` (VG subsection) | Cites the figure; states slope ± SE | 2 |
| 6 | Review B's `docs/extension_design.md`: check the convex-hull-property argument and the region-membership constraints | PR review comments | Approved, or concrete changes requested | 2 |
| 7 | Review C's E1 table PR (C↔A pair) | PR review | Approved | 1.5 |

##### Member B: GCS lead, E2/E3 for GCS, paper reproduction, extension design
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | E2 for GCS: sweep #regions (CDT refinement via the `triangle` max-area flag, and the box-count parameter). Time the relaxation (Clarabel) and the MICP (MOSEK/SCIP, 1 thread, time limit) | `experiments/configs/e2_gcs.yaml`, `results/e2/gcs.jsonl` | ≥ 6 region sizes; MICP restricted to ≤ ~40 regions; timeouts logged | 4 |
| 2 | Log cvxpy compile time (`problem.compilation_time`) separately from `problem.solver_stats.solve_time`, then fit the log–log slopes | `report/figures/e2_gcs_loglog.pdf` | Two slopes per curve (build, solve) ± SE | 2 |
| 3 | E3: run `cProfile` on the GCS pipeline (decomposition, graph build, cvxpy canonicalisation, solve, rounding, restriction) | `report/figures/e3_gcs.pdf` | Stacked bars for 3 sizes | 2 |
| 4 | Reproduce the maze result: 50×50 maze in the paper's scheme, CDT and box covers; compute δ_relax = (UB − LB)/LB | `results/repro/maze.jsonl`, row in `report/tables/repro.tex` | δ_relax is reported and compared with the paper's ≈ 0% | 4 |
| 5 | Reproduce Euclidean tightness on 100 random region graphs (relaxation vs MICP) | `results/repro/tightness.jsonl` | δ distribution summarised as median and IQR | 3 |
| 6 | Optional FPP-lite (Dijkstra on box-intersection graph, then alternating SOCP). Do it only if rows 1–5 are done; otherwise run `fastpathplanning` as the scaling reference in WSL2 | `src/gcsplan/gcs/fpp_lite.py` or `crosscheck/fpp_scaling.ipynb` | Time vs #boxes curve exists | 0–5 |
| 7 | Extension design (only after the E1 gate): degree-k Bézier per region; control points constrained by A z ≤ b·y (perspective); C⁰/C¹ continuity on edges; velocity polytope on derivative control points; cost = Σ‖Δ control points‖ as an upper bound on length; Drake `GcsTrajectoryOptimization` as the cross-check | `docs/extension_design.md` | Reviewed by A; lists variables, constraints, the convexity argument and the planned metrics | 4 |

##### Member C: Integrator, finishing E1, E2/E3 for PRM\*, shared plotting
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Finish the remaining E1 cells on the official timing machine; re-run crashed runs in fresh subprocesses | `results/e1/*.jsonl`, `results/e1/env.json` | Completeness script shows 100% of cells × maps × seeds | 5 |
| 2 | Build the E1 main table (M5): length, gap vs L\*, offline/online time, #regions, success, collision checks / expanded nodes, peak memory, as median [IQR] | `analysis/tables.py` → `report/tables/e1_main.tex` | All five M5 metrics present for all three families | 4 |
| 3 | Tag `e1-final`; add `scripts/make_all.sh` targets for the E1 table | Git tag, updated script | `make_all.sh e1` regenerates the table bit-for-bit from JSONL | 1.5 |
| 4 | E2 for PRM\*: time vs n samples (2⁸…2¹⁵), 50 seeds, fit the slope against n log n | `results/e2/prm.jsonl`, `report/figures/e2_prm_loglog.pdf` | Slope ± SE is reported | 3 |
| 5 | Shared `plots.py::loglog_with_fit()` (used by A and B): consistent style, censored points shown hollow | `analysis/plots.py` + test | The three E2 figures share one style | 2 |
| 6 | E3 for PRM\*: share of time spent in sampling, kd-tree queries, STRtree collision checks and search | `report/figures/e3_prm.pdf` | Collision-check share is quantified | 2 |
| 7 | With B: FPP-style scaling plot (time vs #boxes) for the reproduction table | `report/figures/repro_scaling.pdf` | Figure plus a short caption on the comparison | 2 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Mid-week sync: the **E1-done gate** (§8 hard rule). Go/no-go for the extension | `docs/meetings/w5_gate.md` | Decision recorded and signed by all | 1 each |
| 2 | Paper-comparison review: agree on the explanation for each δ or slope that differs from the paper | Notes added to `report/sections/07_results.tex` | Each difference has a cause (instance generator, solver, cover type) | 1 each |
| 3 | Cross-review E2/E3 PRs (A↔B, B↔C, C↔A) | Merged PRs | ≥ 1 reviewer each; no squash merges | 1.5 each |
| 4 | Update `docs/requirements_matrix.md` (M5 and §3.2 point 4 now have evidence) and `docs/ai_use.md` | Updated files | Each evidence link resolves | 0.5 each |

##### Report (LaTeX) work this week
- **`report/sections/06_setup.tex` (C):** final E1 configuration, covering instance families, seed split, budgets, the reporting machine, solver versions and the single-thread policy.
- **`report/sections/07_results.tex` (C lead; A and B write subsections):**
  - E1 main table with a 1-paragraph reading;
  - E2 subsection with three figures and slope-vs-theory sentences;
  - E3 subsection;
  - "Comparison with the paper" subsection with `tables/repro.tex`.
- **`report/sections/05_analysis.tex` (A and B):** add the empirical-validation paragraphs (§3.2 point 4) under each algorithm. B adds the compile-vs-solve observation.
- **`report/sections/08_extension.tex` (B):** create a stub containing the motivation and the formulation sketch from `docs/extension_design.md`.

##### Reading for this week
- **A:**
  - de Berg et al. ch. 15 (analysis of VisibleVertices), to tie the slope to the BST: https://link.springer.com/book/10.1007/978-3-540-77974-2
  - Werner et al., *Clique covers*, as early prep for the W7 secondary extension: https://arxiv.org/abs/2310.02875
- **B:**
  - Science Robotics 2023 §3 (Bézier), §4 and §7 (maze): https://arxiv.org/abs/2205.04422
  - SIAM 2024 §7 (relaxation tightness): https://arxiv.org/abs/2101.11565
  - FPP §VII-B (scaling): https://arxiv.org/abs/2305.01072
  - *Underactuated*, Trajectory Optimization chapter: https://underactuated.mit.edu/trajopt.html
- **C:**
  - Moll et al., OMPL benchmarking: https://ompl.kavrakilab.org/benchmark.html
  - scipy `linregress`: https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.linregress.html
  - Karaman & Frazzoli §4.3 (complexity), to justify the PRM\* slope: https://arxiv.org/abs/1105.1186

##### Pitfalls & tips
- **Fit slopes only in the asymptotic regime.** Small n is dominated by Python overhead. Report the fit range explicitly. Note that n² log n looks like slope ≈ 2.1–2.2, not 2.0.
- **Do not drop timeouts.** MICP or naive-VG runs that hit the limit are censored data. Show them as hollow markers and exclude them from the fit, and say so in the caption.
- **cvxpy canonicalisation can dominate the solve time for large graphs.** Reporting only total time hides the real solver scaling, so keep compile time and solve time separate (risk table §12).
- **Every reported timing must come from the official machine** with `OMP_NUM_THREADS=1` and solver threads = 1. Never mix laptops.
- **Expect differences in the maze reproduction** because our maze generator and decomposition differ from the paper's 50×50 seed-4 instance. Document the differences; do not tune them away.
- **Do not touch E1 after tagging it.** Any bug found later means a new tag plus a note in `docs/meetings/`, never silent overwrites.
- **Extension work stays at design level this week.** Implementation belongs to W6. Do not let it delay E2/E3.
- **Keep tuning and reporting seeds separate.** Use tuning seeds (0–99) for E2/E3 size sweeps and reporting seeds (1000+) only for E1 and the final tables.

##### End-of-week deliverables checklist
- [ ] E1 complete and tagged `e1-final`; `report/tables/e1_main.tex` generated by script (C)
- [ ] E1 sanity check: no method below L\* (A)
- [ ] `e2_vg_loglog.pdf` + `e3_vg.pdf` + T1 empirical paragraph (A)
- [ ] `e2_gcs_loglog.pdf` (compile vs solve) + `e3_gcs.pdf` (B)
- [ ] `e2_prm_loglog.pdf` + `e3_prm.pdf` + shared `loglog_with_fit()` (C)
- [ ] Reproduction table: maze δ_relax, Euclidean tightness, scaling vs #boxes (B + C)
- [ ] Optional FPP-lite or `fastpathplanning` scaling reference (B)
- [ ] `docs/extension_design.md` reviewed; `08_extension.tex` stub (B, reviewed by A)
- [ ] E1 gate minutes, requirements matrix and `ai_use.md` updated (All; A records the minutes)

---

#### Week 6: Ablations, gaps, infeasibility and statistics, plus extension implementation

**Goal of the week.** Run the remaining main experiments: E4 ablations (i)–(iv), E5 optimality gap and E6 infeasibility. Back every comparative claim with paired Wilcoxon tests and Holm correction. In parallel, B and A implement the Bézier+velocity GCS extension (§8) so that W7 can be spent only on its experiments. The week ends with the §7.2 milestone: **main experiments done, and `scripts/make_all.sh` regenerates every figure and table.**

**Entry criteria**
- E1 is complete and committed (W5), along with its frozen config and JSONL in `results/e1/`.
- The E2 log–log figures and E3 profiles exist.
- The paper-reproduction numbers are written up (W5).
- GCS v2 works: MICP, randomised rounding and the early-stop certificate. All four decompositions are merged and expose a region-count parameter.
- `analysis/stats.py` exists (W4).
- The Bézier GCS design note was approved at the end of W5.

**Exit criteria / milestone**
- [ ] `results/e4/`, `results/e5/` and `results/e6/` hold complete JSONL from reporting seeds (1000+) only. Each file records the environment, the solver versions and the git hash.
- [ ] Pareto plot, sensitivity heat maps, pruning table, gap CDF and E6 table are all in `report/figures/` or `report/tables/`.
- [ ] `results/stats/pvalues.csv` holds the Holm-adjusted p-values and effect sizes for every claim made in report §7.
- [ ] The extension solves on ≥ 10 tuning maps and agrees with Drake `GcsTrajectoryOptimization` within tolerance.
- [ ] `bash scripts/make_all.sh` runs from a fresh clone on the timing machine, finishes without errors, and its outputs match the committed figures.

##### Member A: E4(iv) pruning, E6 (visibility-graph side), extension velocity layer
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Add a `prune="supporting"` option to the sweep. Keep an edge (u,v) only if both u and v are convex vertices and the line uv is tangent to each endpoint's polygon (both neighbours of u lie on the same side, and likewise for v). Start and goal are always kept. | `src/gcsplan/visgraph/prune.py` + `tests/test_prune.py` | On 200 random maps, A\* length with pruning equals the length without it (tolerance 1e-9) | 5 |
| 2 | Write the E4(iv) config: pruning on/off × n ∈ {2⁶…2¹⁰}, 30 reporting maps per size, 5 timing repeats (report the median) | `experiments/configs/e4_vg_prune.yaml`, `results/e4/vg_prune.jsonl` | Each row logs \|E\|, build time, A\* expansions and A\* time | 3 |
| 3 | Produce the pruning table: edge-reduction ratio, and the speed-up in A\* time with its IQR | `analysis/tables.py::e4_prune` → `report/tables/e4_prune.tex` | Generated by script only; a Wilcoxon row is present | 2 |
| 4 | E6, visibility-graph side: run the trap and enclosed-goal maps from `instances/` and log the verdict "infeasible" when the A\* open list empties, along with the time it took | `experiments/configs/e6.yaml` (shared with B) | 100% correct verdicts; a test asserts this on the infeasible fixtures | 3 |
| 5 | Extension: write the velocity and time-scaling constraints for B's Bézier vertex sets. Derivative control points are q'_j = k(q_{j+1} − q_j). The constraint q'_j ∈ h·V is linear in (q', h). Add C¹ continuity across edges. | `src/gcsplan/gcs/bezier_vel.py` + tests | A box velocity bound holds on 1,000 sampled curve points (convex-hull property) | 8 |
| 6 | Build the Drake cross-check in WSL2. Feed `GcsTrajectoryOptimization` the same regions, order and velocity bounds, then compare cost and LB | `src/gcsplan/crosscheck/bezier_drake.py` | Relative difference ≤ 1e-3 on 10 tuning maps | 4 |
| 7 | Review B's E5 PR and C's `make_all` PR | PR comments | Both merged with ≥ 1 approval | 2 |

##### Member B: E4(i)(ii), E5, E6 (GCS side), Bézier GCS core
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | E4(i): sweep the decomposition type {CDT, Hertel–Mehlhorn, trapezoid, boxes} × region-count knob. For CDT, use the `triangle` max-area switch `a`; for boxes, use the grid resolution. Log L_gcs/L\*, #regions, compile time and solve time. | `experiments/configs/e4_decomp.yaml`, `results/e4/decomp.jsonl` | ≥ 30 maps per cell. Exact partitions give ratio → 1; boxes give ratio ≥ 1 (T3). | 6 |
| 2 | Draw the Pareto plot: L_gcs/L\* against solve time, with the non-dominated front marked for each decomposition | `analysis/plots.py::pareto` → `report/figures/e4_pareto.pdf` | The front is computed, not hand-picked | 3 |
| 3 | E4(ii): sweep N ∈ {1, 5, 10, 20} and M ∈ {10, 50, 100, 200}, with 30 rounding seeds. Compare relaxation + rounding against the MICP. | `experiments/configs/e4_rounding.yaml`, `report/figures/e4_rounding_heat.pdf` | Heat map of median δ_relax; rounding never beats the MICP (assertion) | 5 |
| 4 | E5: on small instances (≤ 40 regions), solve the MICP with MOSEK (SCIP fallback; 1 thread; same time limit for every instance) and also compute LB, UB and L\*. Compute δ_relax = (UB−LB)/LB and δ_opt = (UB−L\*)/L\*. | `experiments/configs/e5.yaml`, `results/e5/gap.jsonl` | LB ≤ MICP ≤ UB on every row. Rows where the MICP hit its time limit are flagged, not dropped. | 6 |
| 5 | E6, GCS side: run the same maps as A's E6. Record relaxation infeasibility or region-graph disconnection. On narrow-passage maps, show that boxes report a **false** infeasibility. | rows in `results/e6/` | Exact covers agree with the visibility graph; box false negatives are listed | 3 |
| 6 | Extension core: Bézier order k (default 4). Each region vertex gets control points and a duration h. Lift the cone constraint to A·p_j ≤ b·y_e. Use C⁰ continuity on edges. Cost = Σ‖Δp‖ (an upper bound on length) + w·h. Reuse the relaxation and rounding code. | `src/gcsplan/gcs/bezier.py` + `tests/test_bezier.py` | With k=1 and no velocity bound, the result equals the polyline GCS. All control points lie inside their regions. | 10 |

##### Member C: E4(iii), statistics, figure pipeline, `make_all`
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | E4(iii): sweep the γ multiplier ∈ {1.0, 1.1, 1.5, 2, 3}·γ\* and compare the radius variant with k-nearest (k_PRM ∈ {1, 1.5, 2}·e(1+1/d)). Use an equal time budget and 50 seeds per map. | `experiments/configs/e4_prm.yaml`, `report/figures/e4_prm_heat.pdf` | γ\* is computed from μ(X_free) for each map and logged | 5 |
| 2 | Add a PRM\* row to E5 (cost/L\* against n) and a timeout row to E6 (the "cannot certify" verdict) | rows in `results/e5/`, `results/e6/` | Same maps and budget as A and B | 3 |
| 3 | Finish `analysis/stats.py`: first take the median over seeds for each map (this avoids pseudo-replication), then run paired `scipy.stats.wilcoxon` across maps, then `multipletests(method="holm")`. Report the matched-pairs rank-biserial r. | `results/stats/pvalues.csv`, `report/tables/pvalues.tex` | Unit test against a hand-computed example | 5 |
| 4 | Plot E5: CDFs and box plots of δ_relax and δ_opt for each decomposition | `report/figures/e5_gap_cdf.pdf` | Reads only `results/e5/` | 2 |
| 5 | `scripts/make_all.sh`: run every config (E1–E6) through `experiments/run.py`, then `analysis/{plots,tables,stats}.py`. Add a `--quick` mode that uses tuning seeds. | the script + a CI job that runs `--quick` | A fresh clone on the timing machine finishes; `git status` shows only regenerated outputs | 6 |
| 6 | Run all reported timings with `OMP_NUM_THREADS=1` and record the environment (`env.json`) | `results/*/env.json` | Same CPU and versions in every file | 1 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Monday sync: freeze the E4–E6 configs and list the "A beats B" claims to test (this list is the Holm family) | `docs/meetings/w6_mon.md` | The claim list is committed **before** the runs | 1 |
| 2 | Midweek check: review the extension status and decide whether the clique cover (secondary) goes ahead in W7 | `docs/meetings/w6_wed.md` | Decision recorded | 0.5 |
| 3 | Friday milestone: run `make_all` live and diff the figures | `docs/meetings/w6_fri.md` | Every exit-criteria box is ticked | 1.5 |
| 4 | Update the requirements matrix: M5, T3 and T4 evidence links, plus §3.2 points 5–6 | `docs/requirements_matrix.md` | No empty "Evidence" cells for M1–M5 | 1 |

##### Report (LaTeX) work this week
- **`report/sections/07_results.tex`** (C leads):
  - C writes the E4(iii) subsection, the E5/E6 figure and table includes, and the statistics paragraph.
  - B writes the E4(i)(ii) and E5 interpretation subsections. They should relate the Pareto plot to T3 and state the a-posteriori gap guarantee.
  - A writes the E4(iv) subsection and the E6 discussion paragraph.
  - Every number must come from a `\input{tables/...}` file.
- **`report/sections/05_analysis.tex`** (A and B): finish **T3** (the "exact cover ⇒ GCS = L\*" argument, marked as our own derivation) and **T4** (infeasibility certificates, with a table of verdicts per method).
- **`report/sections/08_extension.tex`** (B, with A): add the formulation, the convexity argument (convex-hull property, linearity of q′ ∈ hV), the definition of the length upper bound, and the cross-check plan. Leave results as placeholders for W7.
- **`report/sections/06_setup.tex`** (C): add the ablation parameter space and the statistics protocol.

##### Reading for this week
- **A:** de Berg et al. ch. 15, the remark on restricting edges to supporting/bitangent ones (https://www.cs.purdue.edu/homes/eps/cs531/slides/vis.pdf). Also read Werner et al., the clique-cover paper, method section, to prepare W7 (https://arxiv.org/abs/2310.02875).
- **B:** Science Robotics 2023 §3 (Bézier) and §4.1–4.2 (https://arxiv.org/abs/2205.04422). SIAM 2024 §7, relaxation tightness, for the E5 discussion (https://arxiv.org/abs/2101.11565). Underactuated, Trajectory Optimization chapter (https://underactuated.mit.edu/trajopt.html).
- **C:** Demšar 2006 (https://www.jmlr.org/papers/v7/demsar06a.html), the scipy `wilcoxon` documentation, statsmodels `multipletests`, and Karaman & Frazzoli §3.3 and Thm 34 for γ\* (https://arxiv.org/abs/1105.1186).

##### Pitfalls & tips
- **Pseudo-replication:** 50 PRM\* seeds on one map are not 50 independent samples. Aggregate per map first, then test across maps.
- **Holm family:** fix the claim list before looking at results. Adding tests after seeing the data invalidates the correction.
- **Pruning bug check:** if the pruned length ever differs from the unpruned length, the tangency test has an ε or collinearity bug. Reuse the geometry kernel's predicates and do not write new ones.
- **MICP time limits:** an MICP that hits its time limit gives only bounds. Report it as such, and do not use its incumbent as OPT in δ_opt. Use L\* instead.
- **Box covers:** a false infeasibility in narrow passages is a *finding* (T4 "relative to the cover"). Do not "fix" it by shrinking the grid only on those maps.
- **Extension scope:** keep the Bézier order and velocity bounds fixed this week. Sweeping them belongs to the W7 experiments.
- **Determinism:** `make_all` must pass seeds through the configs only; no `default_rng()` without a seed anywhere. Grep for this before Friday.

##### End-of-week deliverables checklist
- [ ] `results/e4/vg_prune.jsonl` and `report/tables/e4_prune.tex` (A)
- [ ] `bezier_vel.py` and the Drake Bézier cross-check (A)
- [ ] `report/figures/e4_pareto.pdf` and `e4_rounding_heat.pdf` (B)
- [ ] `results/e5/gap.jsonl` and the E6 GCS rows (B)
- [ ] `src/gcsplan/gcs/bezier.py`, with passing tests (B)
- [ ] `report/figures/e4_prm_heat.pdf` and `e5_gap_cdf.pdf` (C)
- [ ] `results/stats/pvalues.csv` and `report/tables/pvalues.tex` (C)
- [ ] `scripts/make_all.sh` works on a fresh clone, and the `--quick` CI job is green (C)
- [ ] T3/T4 in `05_analysis.tex` and E4–E6 subsections in `07_results.tex` (A, B, C)
- [ ] `08_extension.tex` formulation draft (B, A)
- [ ] Requirements matrix updated, and the three W6 meeting notes are committed (All)

---

#### Week 7: Extension experiments, full report draft, animations, video script

**Goal of the week:** Finish the extension as a complete, analysed piece of work. That means the Bézier+velocity GCS (with experiment and statistics) as primary, and the 2D clique cover as secondary. Also produce a full report draft (§§1–9 plus the appendix) that every member has reviewed, and the material needed for recording in W8: all animations in `media/`, the video script and the slides.

**Entry criteria:** The W6 milestone is met: E1–E6 are done and `scripts/make_all.sh` regenerates every figure. The Wilcoxon/Holm table exists in `analysis/stats.py` output. The Bézier GCS code is merged in `src/gcsplan/gcs/` and passes its tests (control points inside the regions, continuity constraints). Every report section exists at least as a draft.

**Exit criteria / milestone**
- [ ] Extension experiment X1 (Bézier vs polyline GCS) and, if done, X2 (clique cover vs CDT/boxes) are run from YAML configs and wired into `make_all.sh`
- [ ] `report/main.pdf` compiles with no `??` references and all of §§1–9 plus the appendix are written; each section has been reviewed by a member who did not write it
- [ ] 3 animation sets in `media/` (A, B, C)
- [ ] `docs/video/script.md` timed to 18 min against §9.2, and `docs/video/slides.pdf` exists
- [ ] Contribution % revisited and recorded in `docs/meetings/`

##### Member A: Leader, clique-cover extension, report editor
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Clique cover (secondary extension): sample free points with seeded rejection sampling; build a sampled visibility graph using your own `visgraph` segment test; run a greedy clique cover (repeatedly take the maximum clique with `networkx.find_cliques` on the remaining points, stop at a coverage fraction); take each clique's convex hull with `scipy.spatial.ConvexHull`, convert it to H-form and shrink/inflate it so it stays collision-free | `src/gcsplan/decomp/clique_cover.py` + `tests/test_clique_cover.py` | Every region is convex and has zero intersection area with the obstacles (shapely); runs are reproducible from the seed | 8 |
| 2 | Experiment X2: #regions vs coverage (Monte-Carlo area fraction) vs L_gcs/L\*, comparing clique cover with CDT/boxes on the tuning maps (seeds 0–99) and then the reporting maps (1000+) | `experiments/configs/x2_clique.yaml`, `results/x2/*.jsonl` | ≥ 30 maps; JSONL records the env and git hash | 4 |
| 3 | X2 plot: Pareto front of #regions vs L_gcs/L\*, with the coverage curve | `analysis/plots.py::plot_x2` → `report/figures/x2_pareto.pdf` | Regenerated by `make_all.sh` | 2 |
| 4 | Write §1 Introduction (contributions list plus a summary of findings with real numbers from E1–E6) and §9 Conclusion & limitations | `report/sections/01_intro.tex`, `09_conclusion.tex` | Every number cites a figure or table label | 4 |
| 5 | Edit §2 Related work: finalise the critical comparison table (guarantee, complexity, offline/online, dimension scalability, certificate) | `report/sections/02_overview.tex` | All §5.4/§5.5 venues and years checked (§12 risk) | 3 |
| 6 | Animation: rotating sweep ray with the BST contents shown, then A\* expansion (open/closed sets) using `matplotlib.animation.FuncAnimation` | `media/a_sweep.mp4`, `media/a_astar.mp4` | ≤ 60 s each, 1080p, seeded map | 4 |
| 7 | Draft the script for segments 0:00–7:00 and 17:30–18:30 (bend lemma sketch in 60–90 s) | `docs/video/script.md` | Read aloud with a timer: ≤ 7 min | 2 |
| 8 | Assemble the slides deck (one style, a name banner on every slide) | `docs/video/slides.pdf` (Beamer `report/slides.tex` or other) | All 3 members' slides merged | 2 |

##### Member B: GCS and Bézier extension lead
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Experiment X1 setup: Bézier GCS (degree 3–5, velocity bound) vs polyline GCS on the same exact decompositions (CDT/HM) and on boxes | `experiments/configs/x1_bezier.yaml` | Same solver time limit and threads=1 (§2.4 equal budget) | 2 |
| 2 | Run X1. Metrics: length, LB/UB gap δ_relax, solve time, smoothness (∫‖r̈‖² by quadrature on the Bézier; for the polyline, the sum of turning angles), max velocity violation | `results/x1/*.jsonl` | ≥ 30 reporting maps × ≥ 30 rounding seeds | 5 |
| 3 | Cross-check against Drake `GcsTrajectoryOptimization` (WSL2/Linux) on 10 maps: compare cost and feasibility | `crosscheck/x1_drake.ipynb` + appendix table | Relative cost difference < 1e-3, or the difference is explained | 4 |
| 4 | Analysis: write the convexity argument (convex-hull property ⇒ the whole curve stays in the region; derivative control points are linear ⇒ velocity bounds are convex) and why the length cost is a relaxation (upper bound on arc length via control-polygon length) | `report/sections/08_extension.tex` | Lemma/proof environments; marked as own derivation where it is | 5 |
| 5 | Write the final §3 GCS formulation + NP-hardness (T2) and §4–5 for decompositions, GCS and rounding (T3, T4(b)), including all six §3.2 points | `03_problem.tex`, `04_algorithms.tex`, `05_analysis.tex` (B subsections) | Each point from 1 to 6 is explicitly labelled | 5 |
| 6 | Animation: relaxation flows y_e drawn as edge thickness → sampled rounded paths → convex restriction; plus a Bézier curve with its control points | `media/b_flows.mp4`, `media/b_bezier.mp4` | Uses real solver output from the seeded map | 4 |
| 7 | Script for 7:00–12:30, including the extension in ≤ 60 s | `docs/video/script.md` (B part) | ≤ 5.5 min when read aloud | 2 |

##### Member C: Experiments, statistics, report §6–7
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | X1/X2 statistics: paired Wilcoxon (Bézier vs polyline on the same maps: time, length), Holm correction together with the E-family tests, effect size (matched-pairs rank-biserial) | `analysis/stats.py` → `results/tables/x_stats.tex` | p-values plus effect sizes; median + IQR | 4 |
| 2 | Add X1/X2 to `scripts/make_all.sh` and check that a full regeneration works from the raw JSONL | `scripts/make_all.sh` | A clean `results/` regenerates all figures | 2 |
| 3 | Write the final §6 Experimental setup (instance families M1, seed split, budgets, hardware/software from `env.json`, statistical method) | `report/sections/06_setup.tex` | Every §2.4 standard is mentioned | 4 |
| 4 | Write the final §7 Results: E1 main table (M5), E2–E6, comparison with the paper, threats to validity; integrate A's and B's subsections | `report/sections/07_results.tex` | Every figure/table is produced by `make_all.sh` | 6 |
| 5 | Write the final PRM\* parts of §4–5 (Thms 22/34, kd-tree complexity, cannot certify infeasibility) | `04_algorithms.tex`, `05_analysis.tex` (C subsections) | §3.2 points 1–6 present | 3 |
| 6 | Animation: PRM\* roadmap growth plus a cost-convergence curve towards L\* | `media/c_prm_growth.mp4` | Same seeded map as in A's animation | 3 |
| 7 | Script for 12:30–17:30 (main table, gap CDF, statistics, reproducibility) | `docs/video/script.md` (C part) | ≤ 5 min | 2 |
| 8 | Dry-run the clean-machine procedure (fresh venv in a temp directory) to find blockers before W8 | Notes in `docs/rerun_log.md` (draft) | List of issues opened as GitHub issues | 2 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Mid-week sync: freeze the X1/X2 configs; decide whether X2 goes in the report or the appendix | `docs/meetings/w7a.md` | Decision recorded | 1 |
| 2 | Internal report review in a ring (A→B's sections, B→C's, C→A's), using GitHub PR comments on `report/` | Merged review PRs | Every comment resolved or answered | 3 each |
| 3 | Full video table-read with a timer, against the §9.2 timeline | `docs/meetings/w7b.md` with segment timings | Total 15–20 min; each member ≥ 5 min | 1.5 |
| 4 | Revisit the contribution % and check commit history per account | `docs/meetings/w7b.md` | All three agree | 0.5 |

##### Report (LaTeX) work this week
- **A:** `01_intro.tex`, `09_conclusion.tex`, `02_overview.tex` final; A's subsections in `03_problem.tex`/`04_algorithms.tex`/`05_analysis.tex` (T1, sweep invariant, A\*, T4(a)); a first pass at `A_appendix.tex` (owner table, task split, AI-use draft taken from `docs/ai_use.md`); add the X2 paragraph to `08_extension.tex`.
- **B:** `08_extension.tex` (motivation, formulation, convexity lemma, X1 results, Drake cross-check); GCS parts of §3–5 final (T2, T3, T4(b)).
- **C:** `06_setup.tex`, `07_results.tex` final; PRM\* parts of §4–5; the appendix hyper-parameter table and cross-check tables.
- By Friday, `latexmk -pdf report/main.tex` builds without warnings about undefined references, and `refs.bib` entries have verified venues.

##### Reading for this week
- **A:** Werner et al., clique covers, ICRA 2024 (https://arxiv.org/abs/2310.02875), method + experiments; Orthey et al. survey (https://arxiv.org/abs/2309.13119) for §2.
- **B:** Marcucci et al., Science Robotics 2023 (https://arxiv.org/abs/2205.04422) §3 Bézier and §5; *Underactuated* trajopt chapter (https://underactuated.mit.edu/trajopt.html); Drake GCS API docs.
- **C:** Demšar 2006 (https://www.jmlr.org/papers/v7/demsar06a.html); statsmodels `multipletests`; Moll et al., OMPL benchmarking (https://ompl.kavrakilab.org/benchmark.html) for the threats-to-validity section.
- **All:** Manim / matplotlib animation docs (§5.6).

##### Pitfalls & tips
- Bézier length is not the polyline length. Compare the *true* arc length (numerical quadrature) for both methods; otherwise the comparison is biased.
- Clique-cover hulls of sampled points can poke into obstacles. Always verify each region with shapely and shrink it if needed. Report coverage as a Monte-Carlo estimate with a confidence interval.
- Do not let the extension slip into W8. If X2 is not stable by Wednesday, move it to the appendix as "preliminary".
- Holm correction must cover the whole family of claims, including the extension tests, not each experiment separately.
- Animations must use the same seeded maps as the report figures, so the video and the report match.
- Review for consistency of notation (L\*, LB, UB, δ_relax, δ_opt) across all sections; set up a shared `macros.tex`.
- Script the proofs as 60–90 s sketches; the full proofs belong in the report only (§9.2).

##### End-of-week deliverables checklist
- [ ] `results/x1/`, `x1_bezier.yaml`, X1 figure and statistics (B, C)
- [ ] `clique_cover.py` + tests + X2 Pareto figure, or a documented decision to drop X2 (A)
- [ ] Drake cross-check of X1 (B)
- [ ] `report/main.pdf` full draft, ring-reviewed (All; A edits)
- [ ] `08_extension.tex` complete (B, A)
- [ ] `06_setup.tex`, `07_results.tex` final drafts (C)
- [ ] `media/a_*.mp4`, `media/b_*.mp4`, `media/c_prm_growth.mp4` (A, B, C)
- [ ] `docs/video/script.md` + `slides.pdf`, timed table-read done (All; A assembles)
- [ ] Clean-machine dry-run issues logged (C)
- [ ] Contribution % revisited (A)

---

#### Week 8: Final report, video, clean-machine re-run and LMS submission
**Goal of the week.** Freeze the code and results, turn the Week-7 reviewed draft into the final PDF, record, edit and upload the 15–20 min video (§9.2), prove reproducibility on a clean machine, and submit on the LMS at least 2 days before the exam (target: 4 days). No new experiments or features this week. Only bug fixes that change no reported number, or that come with a full regeneration.

**Entry criteria.** E1–E6 and the extension experiments are done, and `scripts/make_all.sh` regenerates every figure (W6/W7). The report full draft has been reviewed by a second member (W7). Animations are in `media/`, and the video script and slides exist (W7). Contribution % was revisited in W7.

**Exit criteria / milestone.**
- [ ] `main` tagged `v1.0-submission`. CI is green on Linux and Windows.
- [ ] `docs/rerun_log.md` shows that a fresh clone plus a fresh venv reproduces every table and figure, with a numeric diff against the committed results.
- [ ] `report/main.pdf` compiles with no warnings about undefined refs or citations. The appendix is complete.
- [ ] The video (16–20 min, each member ≥ 5 min, name on screen) is uploaded, and the link opens in a private/incognito window.
- [ ] The LMS receipt screenshot is in `docs/submission/`.

##### Member A: Team leader, report editor, submission
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Merge everyone's W7 review comments into §1, §2, §3 and §9. Rewrite the contributions list and the summary of findings using the final E1–E6 numbers. | `report/sections/01_intro.tex`, `09_conclusion.tex` | Every number cited matches `results/` tables (spot-check 10) | 4 |
| 2 | Run a consistency pass over the full PDF: notation (L\*, LB, UB, δ_relax, δ_opt), theorem/lemma environments, and a figure cross-ref for each claim (§10.1). | `report/main.tex` | `latexmk -pdf` gives no "undefined" warnings; `chktex` is clean | 3 |
| 3 | Verify references: venue and year for every `refs.bib` entry, especially Canny–Reif 1987, Lee 1978, Hershberger–Suri 1999, GCS\* (§12, flagged as unverified) | `report/refs.bib` | Each entry checked against DOI/arXiv; a checklist in the PR description | 2 |
| 4 | Fill in the appendix: section-owner table, task split (code/report/video), contribution % with the sign-off of all three members, AI-use declaration compiled from `docs/ai_use.md` (including this plan having been prepared with Claude Code), credits for borrowed and cross-check code | `report/sections/A_appendix.tex` | All 3 members approve the PR. `git shortlog -sn` is consistent with the stated % | 3 |
| 5 | Record the segments 0:00–1:30 and 1:30–7:00 (bend lemma, sweep animation, log–log slope, complexity landscape) and 17:30–18:30 (conclusions) | `media/video/A_*.mp4` | ≥ 5 min of own content, name lower-third visible | 4 |
| 6 | Assemble the final video (DaVinci Resolve / Shotcut): segment order, title cards with names, audio normalisation (−16 LUFS), captions optional | `media/video/final.mp4` | Duration 16–20 min. Each segment's length is logged in `docs/video_timing.md` | 4 |
| 7 | Upload to YouTube (Unlisted) or Drive ("anyone with link"). Test the link logged out. | Link in `README.md` and on the report title page | Opens in an incognito window on another device | 0.5 |
| 8 | Build the submission bundle (PDF, repo URL + tag, video link) and submit on the LMS by D-4 | `docs/submission/receipt.png` | Receipt timestamp ≥ 2 days before the exam | 1 |

##### Member B: GCS and extension sections, video segment
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Final edit of the GCS parts: the MICP with perspective cones, the T2 NP-hardness reduction (Hamiltonian Path, SIAM Thm 1–2), the LB ≤ OPT ≤ UB proof, and the T3 "exact cover ⇒ GCS = L\*" argument marked as our own derivation | `report/sections/03_problem.tex` (GCS part), `04_algorithms.tex`, `05_analysis.tex` (GCS) | All 6 §3.2 points are present for (b) (checklist §11.1) | 4 |
| 2 | Finalise the extension section: Bézier convex-hull argument, velocity constraints, comparison of smoothness and time vs polyline GCS, statistics, plus the clique-cover results if W7 produced them | `report/sections/08_extension.tex` | Each claim has a figure produced by a `scripts/` entry and a Wilcoxon p-value | 3 |
| 3 | Write the paper-comparison subsection: maze δ_relax vs the paper's ≈0%, Euclidean tightness, FPP-style scaling. Explain the differences (solver, cvxpy compile time, region count). | §7.x in `report/sections/07_results.tex` | Each paper number is cited with its section or figure | 2 |
| 4 | Record the 7:00–12:30 segment: decomposition demo, MICP → relaxation, NP-hardness sketch (60–90 s), flows animation, Pareto plot, extension | `media/video/B_gcs.mp4` | ≥ 5 min, name on screen, rehearsed with a timer | 4 |
| 5 | Review C's §6–§7 for correct reporting of GCS metrics (offline = decomposition + graph build; online = relaxation + rounding) | PR review comments | Offline/online split matches the definition in §1.3 | 1.5 |
| 6 | Freeze the solver settings and record their versions (Clarabel, MOSEK/SCIP, cvxpy) in the report's setup table | `report/sections/06_setup.tex` (table rows) | Matches `results/env.json` | 0.5 |

##### Member C: Reproducibility, results sections, video segment
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Clean-machine re-run. Use a fresh VM or container (e.g. `docker run python:3.12`), or another member's laptop. Run `git clone` at tag `v1.0-rc`, then `python -m venv`, `pip install -r requirements.txt`, then `bash scripts/make_all.sh`. Time every step. | `docs/rerun_log.md` with timestamps, OS, commit hash | Finishes without manual steps | 4 |
| 2 | Diff the regenerated results against the committed ones. Deterministic metrics (L\*, L_gcs, #regions) must be equal to 1e-9. Timings are compared only within a tolerance band. | `analysis/compare_rerun.py` output appended to the log | Zero mismatches in deterministic metrics | 2 |
| 3 | Also test on native Windows (core only, no Drake/OMPL), and in WSL2 for the extras | Lines in `docs/rerun_log.md` | Both pass, or the limitation is documented in the README | 2 |
| 4 | Finalise the README: setup per OS, one command per table/figure, mapping from each report figure to its config and script, expected runtime | `README.md` | A member who did not write it follows it successfully | 2 |
| 5 | Final edit of §6 (setup, seed split, budgets, hardware) and §7 (E1–E6 tables, median + IQR, Wilcoxon/Holm, effect sizes, threats to validity). Check that M1–M5 all appear in the main table. | `report/sections/06_setup.tex`, `07_results.tex` | Traceability: each M1–M5 and T1–T4 row in `docs/requirements_matrix.md` points to a page in the PDF | 4 |
| 6 | Record the 12:30–17:30 segment: PRM\* growth animation, guarantees (K&F Thms 22/34), main table, gap CDF, paper comparison, reproducibility demo | `media/video/C_prm_results.mp4` | ≥ 5 min, name on screen | 4 |
| 7 | Run the pre-submission checklist §11.2 item by item | `docs/submission/checklist.md` | Every box is ticked or has a justification | 1 |

##### Whole team
| # | What to do | Required output | Acceptance check | Est. hours |
|---|---|---|---|---|
| 1 | Monday: code-freeze meeting. Tag `v1.0-rc`. From now on, any fix needs 2 approvals plus a regeneration. | `docs/meetings/w8_mon.md` | Tag exists; freeze rule recorded | 1 |
| 2 | Full video rehearsal with a timer, before the final recording | Timing sheet | Total 16–20 min; each member ≥ 5 min | 1.5 |
| 3 | Final read-through of the PDF: each member reads the whole report once. Use a shared issue list. | GitHub issues labelled `final-pdf` | All issues closed | 2 |
| 4 | Sign off contribution % and the AI-use declaration; tag `v1.0-submission` | Approvals on the appendix PR | 3 approvals | 0.5 |

##### Report (LaTeX) work this week
- **A:**
  - `01_intro.tex`, `02_overview.tex` (final critical comparison table: guarantee, complexity, offline/online, scalability, certificate), `03_problem.tex` (§4.1 + the complexity landscape: P / NP-hard / PSPACE-hard), `09_conclusion.tex` (limitations: loose relaxation per the SIAM 100%-gap example, box covers lose optimality, building regions in high dimensions).
  - The A parts of `04`/`05`: T1 bend lemma, sweep invariant, A\* correctness, T4 for (a).
  - `A_appendix.tex` and `main.tex` as overall editor.
- **B:** the GCS parts of `03`/`04`/`05` (T2, T3, T4 for (b)), the paper-comparison subsection of `07_results.tex`, and `08_extension.tex`.
- **C:** `06_setup.tex`, `07_results.tex` (E1–E6, statistics, threats to validity), the PRM\* parts of `04`/`05`, and the cross-check tables in the appendix.
- By Friday, every figure is in `report/figures/`, regenerated by `scripts/make_all.sh`, and `report/main.pdf` is committed under the tag.

##### Reading for this week
- **A:** §5.6 Overleaf IEEE template (https://www.overleaf.com/latex/templates/ieee-conference-template/grfzhhncsfqn), for final formatting. Re-check the primary sources flagged in §12: Lozano-Pérez & Wesley (https://www.cs.columbia.edu/~allen/F15/NOTES/vgraph.lozano.pdf) and de Berg ch. 15 (https://link.springer.com/book/10.1007/978-3-540-77974-2).
- **B:** Marcucci et al. SIAM 2024 §3 and §7 (https://arxiv.org/abs/2101.11565), and Science Robotics 2023 §7 (https://arxiv.org/abs/2205.04422), to verify the theorem numbers and paper numbers quoted.
- **C:** Demšar 2006 (https://www.jmlr.org/papers/v7/demsar06a.html), to word the statistical claims correctly. Moll et al. / OMPL benchmark (https://ompl.kavrakilab.org/benchmark.html) for reporting conventions.
- **All:** §10 and §11 of the plan, the brief's deliverables section (§5–§7 of `Evaluation_Framework_Topic_3_and_Implementation_Guide.md`), and matplotlib animation / Manim docs (§5.6) if a clip needs re-rendering.

##### Pitfalls & tips
- **Freeze discipline.** A "small fix" to the sweep or the rounding after the tag invalidates every table. Either regenerate everything or don't fix.
- **Timings will differ on the clean machine.** Compare timings only on the designated reporting machine (§6). On other machines, check deterministic metrics only.
- **Video link.** YouTube "Private" or a Drive link restricted to the university domain fails the "no login" rule. Test it in incognito on a phone.
- **Individual factor.** Each member's commits must appear throughout weeks 1–8, not only now. Don't squash-merge the final PRs (§7.3).
- **Proof sketches in the video** should last 60–90 s. Point to the report for the full proof, and don't read slides aloud.
- **LaTeX.** Run `latexmk -pdf` twice from a clean state (`latexmk -C`). Embed fonts (`pdffonts main.pdf`), since some LMS PDF viewers break on Type 3 fonts from matplotlib. Set `pdf.fonttype: 42`.
- **Submit early.** Aim for D-4. Late submission costs 10% of the report score per day. Upload the PDF first, then add links.
- **Large files.** Keep the raw JSONL and mp4 files git-ignored, and document how to regenerate them. Link the final video rather than committing it.

##### End-of-week deliverables checklist
- [ ] `v1.0-submission` tag, CI green (C)
- [ ] `docs/rerun_log.md` with the clean-machine and Windows re-runs and zero deterministic mismatches (C)
- [ ] `README.md` final, with the figure → script map (C)
- [ ] `report/main.pdf` final, all sections and appendix complete (A, with B and C for their sections)
- [ ] `refs.bib` venues and years verified (A)
- [ ] Contribution % signed off and AI-use declaration included (A, all sign)
- [ ] Video segments recorded: A (B, C each ≥ 5 min) (A, B, C)
- [ ] Final video assembled, uploaded, and the link tested logged out (A)
- [ ] `docs/requirements_matrix.md`: every M1–M5 / T1–T4 row points to evidence (C)
- [ ] §11.2 checklist completed (C)
- [ ] LMS submission ≥ 2 days before the exam (target 4), receipt saved (A)

### 7.3 Working agreements
- Weekly 1-hour sync (decisions → `docs/meetings/`), plus async chat.
- Branch per task (`A/visgraph-sweep`), PRs with ≥ 1 reviewer, squash merges are **not** allowed (they would hide authorship).
- Never push generated results to `main` without the config that produced them.
- Every figure in the report has a `scripts/` entry and a config file. Any number without a script does not go in the report.
- AI-tool use is logged per member in `docs/ai_use.md` as you go (tool, purpose, what was checked by a human).

---

## 8. Extension (+1 bonus): recommended choice
Start only when E1 is complete (end of week 5 at the latest). **Primary (B + A): GCS with Bézier trajectories and velocity constraints in 2D.** Use our own cvxpy formulation (control points constrained to the region; convex-hull property), with Drake `GcsTrajectoryOptimization` as the cross-check. Analyse the convexity argument and the length-bound relaxation. Compare smoothness and time against the polyline GCS. *Why:* it is the main result of the Science Robotics paper, reuses B's code, and makes great video animations.
**Secondary, if time allows (A): 2D clique-cover regions.** Sample free points, build a sampled visibility graph (reusing A's visibility code), compute a greedy clique cover, take each clique's convex hull and inflate it, then feed the regions to GCS. Plot #regions vs coverage vs path quality against CDT/boxes. It reproduces the topic's "≈46 vs 483 regions" idea in 2D.
**Optional (C):** EIT\*/FCIT\* via OMPL as an extra sampling baseline under an equal time budget.
**Rule:** one well-analysed extension (idea + analysis + experiment + statistics) is worth more than three shallow ones.

---

## 9. Deliverables

### 9.1 Report (LaTeX): structure, conventions and per-section content

The report is written in LaTeX in the repo under `report/`, so the commit history shows who wrote what. It uses the IEEE conference template (`\documentclass[conference]{IEEEtran}`). Overleaf Git sync is optional, and the repo is always the source of truth.

#### 9.1.1 Project layout
```
report/
├── main.tex            # preamble, \input of sections, bibliography; owner A
├── macros.tex          # notation macros, theorem envs, \todoA/B/C; owner A, changes by PR only
├── refs.bib            # one shared bibliography; every member adds entries
├── .latexmkrc          # $pdf_mode = 1; $out_dir = 'build';
├── sections/           # one file per section; the owner is named in its header comment
│   ├── 01_intro.tex  02_overview.tex  03_problem.tex  04_algorithms.tex
│   ├── 05_analysis.tex 06_setup.tex   07_results.tex  08_extension.tex
│   ├── 09_conclusion.tex  A_appendix.tex
├── figures/            # *.pdf written by analysis/plots.py; hand-drawn diagrams go in figures/src/ (TikZ or .svg)
└── tables/             # *.tex and numbers.tex written by analysis/tables.py; NEVER edited by hand
```
- **Build.** `cd report && latexmk -pdf main.tex`, or `make report`, which runs `scripts/make_all.sh` and then latexmk.
  - Windows: use MiKTeX (latexmk also needs Strawberry Perl) or TeX Live. Linux, macOS and WSL2: use TeX Live.
  - VS Code: the LaTeX Workshop extension with the "latexmk" recipe.
  - Overleaf: link the repo through Git sync. Pull before you edit and push straight after, and never edit a file someone else has open at the same time.
  - Optional: a CI job builds the PDF on every PR.
- **Packages.** `amsmath, amssymb, amsthm`, `algorithm` + `algpseudocode`, `booktabs`, `siunitx`, `graphicx`, `subcaption`, `xcolor`, `todonotes`, `hyperref`, and `cleveref` loaded **after** `hyperref`. `pgfplots` is optional, for small inline plots only.

#### 9.1.2 Conventions
- **Theorem environments** go in `macros.tex`: `theorem`, `lemma`, `proposition`, `corollary`, `definition`, `remark`, plus `proof` from amsthm.
  - Every statement that comes from a paper carries its source in the optional argument, e.g. `\begin{theorem}[{\cite[Thm 1]{marcucci2024shortest}}]`.
  - Our own results are labelled "(this work)".
- **Labels.** Use the `thm:`, `lem:`, `alg:`, `fig:`, `tab:`, `sec:` and `eq:` prefixes, and always reference with `\cref`.
- **Notation macros.** For example `\Lstar` (L\*), `\Lgcs`, `\LB`, `\UB`, `\drelax`, `\dopt`, `\Xfree`, `\norm{\cdot}`. Never type the symbol by hand. The notation table in the appendix lists every macro.
- **To-do notes.** `\todoA{...}`, `\todoB{...}` and `\todoC{...}` are colour-coded per owner. Add `disable` to the `todonotes` options for the final build. `grep -c todo` must return 0 before submission.
- **No hand-typed numbers.**
  - `analysis/tables.py` reads `results/*.jsonl` and writes `tables/tab_*.tex` (booktabs, `\num{}`/`\SI{}{}`) and `tables/numbers.tex`.
  - `numbers.tex` holds macros for every number quoted in the text, e.g. `\newcommand{\EoneGapGcsMedian}{\num{1.7}\,\%}`.
  - `analysis/plots.py` writes `figures/fig_*.pdf` (vector, fonts embedded).
  - Every generated file starts with the comment `% AUTO-GENERATED by <script> @ <git hash>: do not edit`.
- **BibTeX keys** take the form `firstauthorYEARfirstword`, e.g. `marcucci2024shortest`, `karaman2011sampling`, `deberg2008computational`. Check the venue and year against the publisher's page before you add an entry.
- **Clean git diffs.**
  - Write one sentence per line.
  - Keep each section in its own file, and edit only through PRs from your own account.
  - Never commit `build/` or `*.pdf` except `figures/`.

#### 9.1.3 Per-section content
| File | Owner | Required content | Rubric | Pages |
|---|---|---|---|---|
| `01_intro.tex` | A | <ul><li>Motivation: 2D is in P, yet GCS is NP-hard, so why GCS?</li><li>Contributions as a bullet list</li><li>Summary of the headline numbers from `numbers.tex`</li><li>`fig_pipeline.pdf`</li></ul> | Overview | 1 |
| `02_overview.tex` | all; A edits | <ul><li>Combinatorial, sampling-based and optimisation-based families</li><li>`tab_comparison.tex` (hand-written) with columns: guarantee, complexity, offline/online, dimension scaling, certificate</li><li>Limitations of GCS: the 100%-gap counterexample, box covers losing optimality, building regions in high dimensions</li></ul> | Overview 10% | 1.5 |
| `03_problem.tex` | A (§4.1), B (GCS) | <ul><li>Def. 1: ESP among polygons</li><li>Def. 2: SPP in GCS (perspective MICP)</li><li>Thms 4, 5, 12 below</li><li>`tab_complexity_landscape.tex`: 2D in P, 3D NP-hard, GCS NP-hard, mover's problem PSPACE-hard</li><li>Sketch of the Hamiltonian-path reduction</li></ul> | Analysis 20% | 1.5 |
| `04_algorithms.tex` | A, B, C | <ul><li>Alg. 1 `VisibleVertices` (rotational sweep) and Alg. 2 A\*: A</li><li>Alg. 3 CDT/Hertel–Mehlhorn/box decomposition, Alg. 4 GCS relaxation, Alg. 5 randomised rounding plus convex restriction: B</li><li>Alg. 6 PRM\* with kd-tree and union-find: C</li><li>Data-structure paragraph for each algorithm</li><li>Statement of which code is our own and which libraries serve only as infrastructure</li></ul> | Method 10% | 2.5 |
| `05_analysis.tex` | owner per algorithm | <ul><li>All six §3.2 points for (a), (b) and (c)</li><li>T1–T4</li><li>Thms 1–11 with proofs or cited reductions</li><li>Invariants and termination</li><li>Guarantee type named exactly</li><li>`tab_six_points.tex` (hand-written summary)</li><li>`fig_bend_lemma.pdf`, `fig_sweep.pdf`</li></ul> | Analysis 20% | 4 |
| `06_setup.tex` | C | <ul><li>Instance families (M1) with `fig_instances.pdf`</li><li>Seed split: tuning 0–99, reporting 1000+</li><li>Budgets and run counts</li><li>Metrics (M5)</li><li>`tab_env.tex`: hardware, OS, library and solver versions, commit hash</li><li>Statistical protocol: Wilcoxon or Mann–Whitney, Holm correction, effect sizes</li></ul> | Experiments | 1 |
| `07_results.tex` | C lead; A and B write subsections | <ul><li>E1: `tab_main_e1.tex`</li><li>E2: `fig_loglog_visgraph.pdf`, `fig_loglog_gcs.pdf`, `fig_loglog_prm.pdf`, `tab_slopes_e2.tex`</li><li>E3: `fig_profile.pdf`</li><li>E4: `fig_pareto_decomp.pdf`, `fig_heatmap_prm_gamma.pdf`, `tab_ablation_e4.tex`</li><li>E5: `tab_gap_e5.tex`, `fig_gap_cdf.pdf`</li><li>E6: `tab_infeas_e6.tex`, `fig_infeasible_example.pdf`</li><li>`tab_paper_comparison.tex` (maze tightness, scaling)</li><li>Threats to validity</li></ul> | Experiments 25% | 5 |
| `08_extension.tex` | B (+A) | <ul><li>Bézier+velocity GCS formulation and Thm 13</li><li>`fig_bezier_vs_polyline.pdf`, `tab_ext.tex`: smoothness, time, Wilcoxon test</li><li>Optional: clique cover with `fig_cliquecover_regions.pdf`</li></ul> | Bonus +1 | 1.5 |
| `09_conclusion.tex` | A | <ul><li>Takeaways for each research question</li><li>Limitations</li><li>Future work</li></ul> | Overview | 0.5 |
| `A_appendix.tex` | A (with input from all) | See 9.1.4 | Rules §5–7 | 3+ |

#### 9.1.4 Appendix content
1. **Section-owner table:** each file with its owner and reviewer.
2. **Task split:** a code / report / video matrix per member, linked to the main PR numbers.
3. **Contribution table:** a percentage per member and a "signed" column with name and date for all three. It must match the commit statistics from `git shortlog -sn`.
4. **AI-use declaration**, using this template: "Tool(s) used: … · Purpose (e.g. literature summaries, LaTeX debugging, code review) · Sections and files affected · What was verified by hand and how · No AI-generated text or code was submitted without review by the named owner." Mirror it in `docs/ai_use.md`.
5. **Cross-check tables** (`tab_crosscheck.tex`): our visibility graph vs naive vs pyvisgraph, our GCS vs Drake / gcsopt, our PRM\* vs OMPL. Report max absolute and relative differences.
6. **Hyper-parameter space** (`tab_hparams.tex`): every value tried and the value chosen, all on tuning seeds. Cover γ, k\_PRM, N and M, the number of regions, and the solver tolerances.
7. **Notation table** and the full statistical results (all p-values after Holm correction).

#### 9.1.5 Key statements to include
1. **Lemma (bend lemma).** Every shortest obstacle-avoiding path between s and g is a polygonal chain whose inner vertices are convex obstacle vertices, so it is a path in the visibility graph. `deberg2008computational` (Lemma 15.1)
2. **Theorem (visibility graph construction).** The rotational sweep builds the visibility graph of n vertices in O(n² log n) time and O(n²) space, given the invariant that the BST holds exactly the edges the ray crosses, ordered by distance. `lee1978proximity`, `deberg2008computational`
3. **Theorem (A\* optimality).** With a consistent heuristic, A\* closes each node once with its optimal cost g. It returns an optimal path, or it reports infeasibility when the open set is empty. Running time is O((V+E) log V) with a binary heap. `hart1968formal`
4. **Theorem (2D ESP in P).** The Euclidean shortest path among polygons can be computed in O(n log n). `hershberger1999optimal`
5. **Theorem (GCS hardness).** SPP in GCS is NP-hard (reduction from Hamiltonian Path). It remains NP-hard with Euclidean edge costs on a DAG with disjoint sets. `marcucci2024shortest` (Thms 1–2)
6. **Lemma (perspective cone).** For X = {x : Ax ≤ b}, the closed cone of (z, y) with y ≥ 0 is {Az ≤ by}, which is linear. The perspective of ‖·‖₂ is convex, so the relaxation is an SOCP. `boyd2004convex` (§3.2.6), `marcucci2024shortest` (§4.1)
7. **Proposition (certified gap).** LB ≤ OPT ≤ UB, so δ_opt ≤ δ_relax = (UB−LB)/LB. Rounding terminates after at most N·M trials. `marcucci2024shortest`, `marcucci2023motion`
8. **Proposition (exact cover, this work).** If the regions partition the free space, the GCS optimum equals L\*, because a shortest path meets each convex region in one connected segment (chord argument).
9. **Proposition (under-cover, this work).** If the union of the regions is a strict subset of the free space, the GCS optimum is ≥ L\*. It does not increase as regions are added (refinement monotonicity).
10. **Proposition (infeasibility relative to the cover, this work).** If s and t are disconnected in the region graph, the relaxation and the MICP are infeasible. This certifies true infeasibility only for exact covers. PRM\* cannot certify infeasibility.
11. **Theorem (PRM\*).** With r(n) = γ(log n/n)^{1/2} and γ > γ\*, PRM\* is probabilistically complete and asymptotically optimal. `karaman2011sampling` (Thms 22, 34)
12. **Theorem (contrast).** The 3D Euclidean shortest path problem is NP-hard, and the generalised mover's problem is PSPACE-hard. `canny1987new`, `reif1979complexity` (verify against the primary sources)
13. **Lemma (extension).** By the convex-hull property, if all Bézier control points of a segment lie in a convex X_v, the whole segment lies in X_v. `marcucci2023motion` (§3)

#### 9.1.6 Writing-quality checklist
- [ ] **Notation consistency:** one symbol per concept, all listed in the notation table, all typeset through macros. Use n for #vertices, m for #obstacles, K for #regions and N_s for #samples.
- [ ] Every claim is either proven in the text or cited with theorem or section number. Mark our own results "(this work)".
- [ ] Every figure and table is referenced with `\cref` and discussed in the text. No orphans.
- [ ] Captions are self-contained: what is plotted, the instance family, n or #runs, the error-bar meaning, and the main takeaway.
- [ ] Units are always given with `\SI{}{\milli\second}`. Distinguish offline from online time, and wall-clock time from CPU time.
- [ ] Statistics are reported in this format: "median 12.3 ms [IQR 10.1–14.0], Wilcoxon signed-rank p<0.001 (Holm-adjusted), r = 0.62, n = 30". Log–log slopes are reported as "1.98 ± 0.04 (theory 2)".
- [ ] Every quoted number comes from `numbers.tex` or a generated table. `make_all` followed by latexmk on a clean checkout reproduces the PDF.
- [ ] The guarantee type is named exactly for every algorithm: exact, complete, probabilistically complete, asymptotically optimal, or certified a-posteriori gap.
- [ ] Every reference's venue and year has been verified. There are no "arXiv" citations where a published version exists.
- [ ] There are no `\todo`s, overfull boxes or undefined references ("??") in the final log.

### 9.2 Video plan (target 18 min)
| Time | Segment | Presenter | Content |
|---|---|---|---|
| 0:00–1:30 | Problem & story | A | 2D shortest path, why GCS, pipeline figure |
| 1:30–7:00 | Visibility graph + A\* | **A (5.5 min)** | Bend lemma (animated), sweep animation, O(n² log n), log–log slope vs theory, P vs NP-hard vs PSPACE landscape |
| 7:00–12:30 | GCS | **B (5.5 min)** | Decomposition demo, MICP → perspective → relaxation, NP-hardness sketch, LB ⇒ certified gap, flows animation, regions-vs-quality Pareto, extension |
| 12:30–17:30 | PRM\* + experiments | **C (5 min)** | PRM\* growth animation, guarantees, main table, statistics, gap CDF, comparison with the paper, reproducibility |
| 17:30–18:30 | Conclusions | A | Takeaways, limitations |
Rules: name on screen in every segment; each member explains *their own* proof and complexity; rehearse once with a timer; keep the full proofs in the report and 60–90 s proof sketches in the video.

### 9.3 Repository layout
```
topic3-gcs/
├── README.md              # setup (Win/macOS/Linux/WSL), one command per table/figure
├── requirements.txt       # core, pinned, py3.12
├── requirements-extra.txt # drake, ompl, fastpathplanning, pyvisgraph
├── src/gcsplan/{geometry,instances,visgraph,decomp,gcs,prm,crosscheck,viz}/
├── experiments/configs/*.yaml   experiments/run.py
├── analysis/{stats.py,plots.py,tables.py}
├── scripts/make_all.sh    # regenerates every table/figure
├── tests/                 # pytest per module
├── results/               # raw JSONL + env.json (large files git-ignored, regenerable)
├── report/                # LaTeX
├── media/                 # animations for the video
└── docs/{plan.md,requirements_matrix.md,meetings/,notes/,ai_use.md,env_check.md,rerun_log.md}
```

---

## 10. How to get the best score (rubric-driven tactics)
1. **Analysis (20%):** prove, don't just state. Every claim gets a theorem/lemma environment, a proof or a cited reduction, and its guarantee type named exactly (complete / probabilistically complete; optimal / asymptotically optimal / certified gap). Include the **complexity-landscape table** (2D P, 3D NP-hard, GCS NP-hard, mover's PSPACE-hard). Include our own "exact cover ⇒ GCS = L\*" argument, clearly marked as our derivation.
2. **Experiments (25%):** meet M5 exactly (all five metrics in one main table). Add the **paper comparison** (maze tightness, Euclidean tightness, scaling). Statistics on every claim. Separate tuning and reporting seeds. Equal budgets. Log–log slopes with theory overlays. Gap CDFs. Being honest about gaps and failure cases scores well.
3. **Video (25%):** the same weight as experiments, so treat it as a product. Use animations (sweep ray, relaxation flows, roadmap growth). Name on screen. Balanced time per member. Have a script. Explain *why* each algorithm is correct.
4. **Implementation (10%):** own the core: sweep with a balanced BST (e.g. `sortedcontainers` or our own), heap-based A\*, our own GCS constraints in cvxpy, a kd-tree in PRM\*. Libraries only for infrastructure. Say this explicitly in the report.
5. **Reproducibility (10%):** one command, fixed seeds, CI tests, env recorded, clean-machine re-run log, commits from all three members throughout the 8 weeks (not all in the last week). Credit cross-check code.
6. **Overview (10%):** the critical comparison table plus the "why GCS" narrative and its limitations (relaxation can be loose: the 100%-gap counterexample in the SIAM paper; box covers lose optimality; regions are hard to build in high dimensions).
7. **Bonus (+1):** one deep extension (§8) with its own analysis, experiment and statistics.
8. **Individual factor:** each member must have visible commits, ≥ 5 min of video and a report section. Agree the contribution % early (week 1) and revisit it in week 7.
9. **Integrity:** independent code and results; declare AI use; do not copy the authors' code into the core.

---

## 11. Checklists

### 11.1 Definition of done per algorithm
- [ ] Pseudocode in the report · [ ] invariant + termination · [ ] guarantee type · [ ] time/space tied to data structures · [ ] unit tests · [ ] log–log plot · [ ] profiling · [ ] ablation · [ ] gap · [ ] animation · [ ] video segment

### 11.2 Pre-submission checklist
- [ ] Minimum requirements (a), (b), (c) implemented by the team
- [ ] Main table: path length, offline/online time, #regions, gap vs (a)
- [ ] All six §3.2 points for each algorithm; T1–T4 covered
- [ ] Seeds fixed; tuning ≠ reporting instances; ≥ 30 runs (PRM\* 50–100); median + IQR; Wilcoxon / Mann–Whitney + Holm
- [ ] Hardware, library and solver versions, peak memory recorded
- [ ] Comparison with the paper's results + explanation of differences
- [ ] README reproduces everything; clean-machine re-run done
- [ ] Commits from all 3 accounts; contribution % signed; AI-use declared; borrowed code credited
- [ ] Video 15–20 min, each ≥ 5 min, names on screen, link works without login
- [ ] References' venues and years double-checked
- [ ] Submitted ≥ 2 days before the exam

---

## 12. Risks and mitigations
| Risk | Impact | Mitigation |
|---|---|---|
| Drake not installable on Windows | Blocks cross-checks | Core in cvxpy (works everywhere); Drake only in WSL2 / on a Mac or Linux machine |
| No MISOCP solver licence | No exact MICP gap | SCIP (free) via PySCIPOpt; MOSEK academic as preferred; keep MICP instances small (≤ ~40 regions) |
| Geometric degeneracies (collinear, touching) break the visibility graph | Wrong optimum | Global ε; interior-crossing test; collinear clean-up; naive-vs-sweep + pyvisgraph property tests on hundreds of maps |
| GCS relaxation slow for many regions in cvxpy | Weak scaling plot | Clarabel; sparse formulation; report the cvxpy compile time separately from the solve time (profiling point) |
| Python timing noise | Bad statistics | Single thread, one reporting machine, median of repeats, fresh subprocess per run |
| Extension eats core time | Minimum not met | Hard gate: start the extension only after E1 |
| Uneven contributions | Lower individual factor | Ownership table (§7.1), weekly PR review, contribution % agreed in week 1 |
| Mis-cited / unverified claims | Analysis points lost | Items marked unverified in the research (the exact reduction used by Canny–Reif, the Lee 1978 attribution, GCS\* venue) must be checked against the primary source before citing |

---

## 13. Open decisions for the team (week 1)
1. Who is A / B / C? (B should be the member most comfortable with convex optimisation.)
2. Which machine is the official timing machine?
3. MOSEK academic vs SCIP-only for exact MICP.
4. Extension choice: Bézier+velocity GCS (recommended) vs clique cover vs EIT\*/FCIT\*.
5. ~~Report tool~~ **Decided (2026-11-20): LaTeX**, kept in the repo under `report/` (IEEE template; Overleaf Git sync optional). See §9.1.
