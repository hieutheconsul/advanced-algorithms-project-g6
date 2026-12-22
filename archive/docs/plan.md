# Project plan (contract): Topic 3, geometry-guided planning and Graphs of Convex Sets

> Status: **DRAFT** (W1-A4). Owner: A. Needs approval by B and C (W1-H6) before it is frozen.
> This file is the team's contract. The full rationale lives in `Topic_3_Project_Plan.md` (the **Plan**); section numbers below refer to it.
> Any change after the freeze goes through a PR approved by all three members.

---

## 1. Problem definition (Plan §4.1)

- **Input.** A bounded workspace W ⊂ ℝ²; a set O = {P₁, …, P_m} of disjoint open polygonal obstacles with n vertices in total; a start s and a goal g in W \ ∪P_i.
- **Output.** A polygonal path τ: [0,1] → W \ ∪P_i with τ(0) = s and τ(1) = g, or the verdict "infeasible".
- **Objective.** Minimise the Euclidean length L(τ). The optimum is written L\*.
- **Collision rule.** Touching an obstacle boundary is allowed; crossing an obstacle interior is not. One global relative `EPS`, scaled by the instance bounding box.
- **Complexity.** In **P**: visibility graph O(n² log n) (Lee 1978; de Berg et al. ch. 15); continuous Dijkstra O(n log n) (Hershberger & Suri 1999). Contrast: 3D Euclidean shortest path is NP-hard (Canny & Reif 1987); the generalised mover's problem is PSPACE-hard (Reif 1979).
- **GCS reformulation.** Graph G = (V, E), convex set X_v per vertex, edge cost ℓ_e(x_u, x_v) = ‖x_v − x_u‖₂. SPP in GCS is **NP-hard** (Marcucci et al., SIAM J. Optim. 2024, Thm 1; reduction from Hamiltonian Path).

Methods compared (Plan §1.1): **(a)** visibility graph + A\* (ground truth L\*), **(b)** convex decomposition + GCS (MICP, relaxation = LB, rounding = UB), **(c)** PRM\*.

## 2. Metrics (Plan §2.1 M5, §1.3, §2.4)

Every run writes one JSONL row with these fields (plus the env block and git hash, see §5).

| Metric | Definition | Methods |
|---|---|---|
| Path length | Euclidean length of the returned path | all |
| Optimality gap vs (a) | δ_opt = (L_method − L\*) / L\* | (b), (c) |
| Certified gap | δ_relax = (UB − LB) / LB | (b) |
| Offline time | Query-independent work: VG build; decomposition + GCS graph build; PRM\* roadmap build | all |
| Online time | Per-query work: connect s and g, then search or solve. For (b), cvxpy compile time and solver time are logged **separately** | all |
| #regions | Number of convex regions in the decomposition | (b) |
| Success | Path found / infeasible verdict / timeout / failure. Timeouts and failures are kept as censored rows, never dropped | all |
| Collision checks | Number of segment/point validity tests | (a), (c) |
| Expanded nodes | A\* expansions (plus heap pushes, edges tested) | (a), (c) |
| Peak memory | `ru_maxrss` and `tracemalloc` peak | all |

### 2.1 Metrics & JSONL schema (DRAFT for freeze, W3-T1)

> Status: **updated at G4** (2026-12-21, `docs/meetings/g4_e1_freeze.md`); frozen with the `e1-frozen` tag once B and C approve the PR.
> Source of truth in code: `REQUIRED_ROW_FIELDS` in `src/gcsplan/experiments/runner.py`, method docstrings in `src/gcsplan/methods.py`.
> Units: lengths in workspace units; all `*_time_s` in **seconds** (wall clock, `time.perf_counter`, one thread); memory in **bytes**. Tables convert times to ms.

**Row envelope** (one JSON object per run; present on every row, also for `error`/`timeout` rows):

| Field | Type / unit | Meaning |
|---|---|---|
| `run_id` | str (16 hex) | Hash of (instance spec, method, params, seed[, repeat]); stable across reruns (resume relies on it) |
| `family` | str | `random_convex`, `random_nonconvex`, `maze`, or `trap` |
| `size` | int \| null | Family size parameter (total obstacle vertices for random families; grid cells for maze) |
| `instance_seed` | int \| null | Instance seed (tuning 0–99, reporting ≥ 1000) |
| `instance_name` | str \| null | Trap name (traps only) |
| `instance` | object | The instance spec from the config |
| `instance_hash` | str | `Instance.canonical_hash()`; the join key between methods (e.g. for L\*) |
| `n_obstacles`, `n_vertices` | int | Instance size as built (absent if the child crashed before building) |
| `method` | str | Registered method name (`vg_naive`, `vg_sweep`, `gcs`, `gcs_micp`, `prmstar`, `cdt_regions`) |
| `params` | object | Method parameters from the config |
| `seed` | int \| null | Method seed (`null` for deterministic methods); for `gcs` the rounding seed |
| `repeat` | int \| null | Timing repetition index `0..k-1` for deterministic methods with `repeats: k` (E1: `vg_sweep`, k = 5); `null` otherwise. Tables take the median over repeats |
| `status` | str | `ok` \| `error` \| `timeout` (rows are never dropped; non-`ok` rows are censored) |
| `metrics` | object | Method metrics (below); `{}` unless `status = ok` |
| `error` | object \| null | `{type, message, traceback \| stderr_tail, returncode}` |
| `wall_time_s` | s | Parent-side wall time of the child process (includes interpreter start-up and imports) |
| `method_time_s` | s | Child-side time of the method call only |
| `timeout_s` | s | Per-run limit |
| `peak_rss_bytes` | bytes | Child `ru_maxrss` (includes interpreter and imports) |
| `tracemalloc_peak_bytes` | bytes \| null | Python allocation peak during the method call; `null` when `tracemalloc: false` (use `false` for timing runs) |
| `env` | object | `gcsplan.envinfo.collect()`: `os`, `cpu`, `python`, `libraries`, `cvxpy_solvers`, `threads`, `git`, `timestamp` |
| `git` | object | `{commit, dirty}` |
| `config_hash` | str | Hash of the config without `out` and `resume` |

**Shared metric names** (inside `metrics`; every method uses these names so tables can compare them):

| Metric | Unit | Definition |
|---|---|---|
| `found` | bool | A path was returned (`false` = no path / infeasible verdict) |
| `length` | units \| null | Euclidean length of the returned path; for `gcs` the rounded upper bound UB |
| `offline_time_s` | s | Query-independent work (per method below) |
| `online_time_s` | s | Per-query work (per method below) |
| `collision_checks` | count \| null | Segment/point validity tests |
| `expanded`, `pushes` | count | A\* node expansions / heap pushes |
| `n_edges` | count | Edges of the method's graph (VG, GCS graph incl. s/t edges, PRM\* roadmap) |
| `method_wall_s` | s | Wall time inside the method wrapper |

**Offline / online definitions per method** (Plan §1.3):

| Method | Offline (`offline_time_s`) | Online (`online_time_s`) | Method-specific metrics |
|---|---|---|---|
| `vg_naive` (a) | O(n³) VG build (incl. s, g) | A\* query | `n_nodes`, `collision_checks` (= pair tests), `n_waypoints` |
| `vg_sweep` (a, oracle L\*) | Rotational-sweep VG build (incl. s, g) | A\* query | `n_nodes`, `prune`, `vg_n_fast_blocked`, `vg_n_restricted`, `vg_n_kernel`, `vg_n_degenerate_sources` (sweep visibility counters; `collision_checks = null`) |
| `gcs` (b) | `decomp_time_s` + `graph_build_time_s` (region graph **without** s/t) | `attach_time_s` (s/t attachment) + `model_build_time_s` + `compile_time_s` + `solve_time_s` + `restriction_time_s` (each also logged) | `kind` (`cdt`/`hm`/`trapezoid`/`boxes`), `rounding`, `lb` (relaxation LB), `gap_relax` = (UB − LB)/LB, `certified_optimal` (gap below the early-stop tolerance: UB optimal *for this cover*), `n_trials` (randomised rounding walks), `feasible`, `status`/`reason` (solver), `n_regions`, `n_candidates` (rounding paths tried) |
| `gcs_micp` (b, exact; E5 only) | `decomp_time_s` + `graph_build_time_s` (without s/t) | `attach_time_s` + `model_build_time_s` + `compile_time_s` + `solve_time_s` | `kind`, `value` (incumbent), `bound` (dual bound), `mip_rel_gap`, `status` (`optimal`/`time_limit`/`infeasible`/…), `optimal`, `solver`, `solver_version`, `time_limit_s`, `mip_gap`, `n_regions`; `length` = `value` when an incumbent exists |
| `prmstar` (c) | Roadmap build (sampling + connection; all doubling rounds in budget mode) | Union-find s–g test + A\* | `mode`, `budget_s`, `n_samples`, `n_components`, `prm_*` (all scalar `PRMResult.stats`, e.g. `prm_radius`, `prm_k`, `prm_rounds`, `prm_collision_checks_total`) |
| `cdt_regions` (b, decomposition only) | Decomposition | `null` | `kind`, `n_regions`, `n_edges` (region adjacencies), `exact` |

Decided at G4 (decision 8): attaching s and g to the GCS graph is **online** (`attach_time_s`, part of `online_time_s`), consistent with VG (A\* query after the s/g visibility edges) and PRM\* (s/g connection in the query). Rows written before this change charged it to `graph_build_time_s` and are not comparable.

**Resume behaviour** (W4-C4, `runner.py`). With `resume: true` (default; CLI `--no-resume` turns it off) the runner reads `out` first and skips every `run_id` that already has a row with a final status (`ok`/`error`/`timeout`); rows without a final status or unparseable lines are re-run. A torn last line (runner killed mid-write) is cut off before appending. Rows are flushed and fsync'ed one at a time; SIGTERM kills the running child and exits cleanly. Warnings are printed when reused rows have another `config_hash` or another git commit (E1 contract: a code change forces a re-run, §6). With `--no-resume` rows are appended again; analysis keeps the **last** row per `run_id`. Progress: `scripts/progress.py` (% done per method label, ok/error/timeout, NaN-metric rows, rate, ETA).

**Derived in post-processing** (not written by the runner; `analysis/tables.py`, `add_reference`):

| Field | Definition |
|---|---|
| `L_star` | `metrics.length` of the `ok` `vg_sweep` row with the same `instance_hash` (`inf` if it reports `found = false`; `null` if no reference row) |
| `gap_vs_opt` | δ_opt = (`length` − L\*) / L\*; `null` if no length or no finite L\*. Any value < −1e-6 is a bug and is listed in the table's "Checks" section |

Choice: L\* is joined in the analysis script rather than computed by the runner, so every config that wants gaps simply includes a `vg_sweep` method entry; runs stay independent and the oracle is timed like any other method.

## 3. Instance families (Plan §2.1 M1, W2-C#1–3)

| Family | Generator | Notes |
|---|---|---|
| Random convex | Convex hulls of k random points, placed by rejection sampling (`instances/random_convex.py`) | No overlaps |
| Random non-convex | Star-shaped simple polygons (`instances/random_nonconvex.py`) | Each polygon valid and simple |
| Maze | Recursive-backtracker grid maze with thin-rectangle walls, GCS/FPP paper scheme (`instances/maze.py`) | Perfect maze |
| Traps (hand-made) | Spiral, narrow gap, enclosed goal (`instances/traps/*.json`) | Enclosed goal is infeasible (E6) |

Sizes per family for E1 (**decided at G4**, decision 7): random convex and random non-convex 50 / 100 / 200 obstacle vertices; maze 6 / 10 / 14 cells per side; the 3 traps once each.

## 4. Seeds and run counts (Plan §2.4)

- **Tuning seeds: 0–99.** Used for development, parameter tuning and `make_all.sh --quick`.
- **Reporting seeds: ≥ 1000.** Used only for reported results, and not before E1 starts.
- All randomness goes through `numpy.random.default_rng(seed)`; never the global `np.random` or `random`.
- PRM\*: 50–100 runs per instance. GCS rounding: ≥ 30 rounding seeds. Deterministic methods: timing repeated 5–10×, median reported.
- E1: ≥ 30 reporting maps per (family × size) cell.

## 5. Budgets and timing environment (Plan §6, §2.4)

| Item | Value |
|---|---|
| Threads | `OMP_NUM_THREADS=1`, `MKL_NUM_THREADS=1`, `OPENBLAS_NUM_THREADS=1`; solver threads = 1; Drake `parallelism=1` |
| Solver time limit (MICP, relaxation, restriction) | Exact MICP (E5 only): **60 s** per map and decomposition, same for every instance; relaxation and restriction run without a limit inside the per-run timeout |
| MIP gap | 1e-6 (Plan W4-B#2) |
| PRM\* time budget (`budget_s`) | **1.0 s** per run (G4 decision 3); roadmap grows incrementally and keeps partial work (decision 4) |
| Per-run timeout in the runner | E1: **180 s** (`timeout_s` in `experiments/configs/e1.yaml`); timeouts are kept as censored rows |
| Official timing machine | Apple M5 Max MacBook (macOS), plugged in, idle, `tracemalloc: false` (G4 decision 1, Q2). Only timings from this machine are reported; launch with `scripts/run_e1.sh` |
| Recorded per results file | Hardware, OS, Python, library and solver versions, runtime, peak memory, git commit hash |

## 6. E1 freeze rule (Plan W4-Pit)

1. At the end of Week 4, `experiments/configs/e1.yaml` is approved by A, B and C and tagged `e1-frozen`.
2. After the tag, **any code or config change that can affect an E1 metric** (geometry kernel, any method, decompositions, solver settings, runner, metrics) must bump the tag (`e1-frozen-v2`, …) and trigger a re-run of the affected E1 cells.
3. The change, the new tag and the re-run are recorded in `docs/meetings/` and `docs/rerun_log.md`.
4. When E1 is complete, results are tagged `e1-final` (Week 5). Reported E1 numbers come only from runs at the current frozen tag.

The final E1 families, sizes, budgets and seed ranges are recorded in §10 "G4 — E1 freeze" below and in `experiments/configs/e1.yaml` (Plan W4-A#5).

## 7. Experiments (Plan §7.2, Weeks 4–6)

| ID | One line | Owner | Week |
|---|---|---|---|
| E1 | Main comparison (M5): {convex, non-convex, maze, trap} × 3 sizes × methods (a)/(b: CDT, HM, trapezoid, boxes)/(c); all M5 metrics, median [IQR] | C (+all) | W4–W5 |
| E2 | Log–log scaling with fitted slopes ± SE: VG naive vs sweep vs n; GCS build/solve vs #regions; PRM\* time vs #samples | A, B, C | W5 |
| E3 | Profiling (cProfile/line_profiler): time shares per pipeline stage for each method | A, B, C | W5 |
| E4 | Ablations: (i) decomposition type × #regions (Pareto); (ii) rounding N × M vs MICP; (iii) PRM\* γ multiplier and radius vs k-nearest; (iv) VG pruning on/off | B (i, ii), C (iii), A (iv) | W6 |
| E5 | Optimality gap on small instances (≤ 40 regions): LB, MICP, UB, L\*; δ_relax and δ_opt CDFs; PRM\* cost/L\* vs n | B (+C) | W6 |
| E6 | Infeasibility: trap and enclosed-goal maps; VG certifies (open list empty), GCS certifies relative to the cover (shows box false infeasibility), PRM\* cannot certify | A, B, C | W6 |

Plus the paper reproduction (maze δ_relax, Euclidean tightness, FPP-style scaling, W5) and the extension experiment X1 (Plan §8, W7). Every comparative claim uses paired Wilcoxon (or Mann–Whitney) with Holm correction and an effect size.

## 8. Roles (Plan §7.1)

| Member | Role | Code | Theory / report | Video (≥ 5 min) |
|---|---|---|---|---|
| A (name TBD) | Team leader, geometry | Geometry kernel, visibility graph (sweep + naive), A\*, optimum oracle | §3 problem definition; T1; T4(a); report editor; LMS submission | Visibility graph + A\* |
| B (name TBD) | Optimisation lead | Decompositions, GCS (MICP, relaxation, rounding, restriction) | T2, T3, T4(b); §4–5 for GCS; extension | Graphs of Convex Sets |
| C (name TBD) | Integrator / reproducibility | Instances, PRM\*, runner, metrics, stats, plots, CI, README | PRM\* guarantees; §6–7 setup and results; statistics | PRM\* + experiments |

Review pairs: A↔B, B↔C, C↔A.

## 9. Working agreements (Plan §7.3, §2.5)

- Weekly 1-hour sync; decisions recorded in `docs/meetings/`; async chat otherwise.
- One branch per task (e.g. `A/visgraph-sweep`); PRs need ≥ 1 reviewer; **no squash merges** (they hide authorship).
- Each member commits from their own account.
- Never push generated results to `main` without the config that produced them.
- Every report figure/table has a `scripts/` entry and a config file; no number without a script goes in the report.
- AI-tool use is logged per member in `docs/ai_use.md` as you go (tool, purpose, what was checked by a human).
- Core algorithms are our own; libraries are infrastructure only; author code is for cross-checking only (`src/gcsplan/crosscheck/`).

## 10. Decisions (Plan §13)

| # | Question | Decision | Owner | Deadline |
|---|---|---|---|---|
| Q1 | Who is A / B / C? (B = most comfortable with convex optimisation) | TBD (A, Week 1 kick-off) | A | Week 1 kick-off |
| Q2 | Official timing machine (prefer a Linux/WSL2 box with stable clocks; record CPU model) | **Decided at G4 (2026-12-21)**: this Mac (Apple M5 Max, macOS), plugged in and idle during runs, tracemalloc off; CPU model and versions recorded in every row's `env` | A (+all) | Done |
| Q3 | MOSEK academic vs SCIP-only for the exact MICP | TBD (B, end of Week 1) | B | End of Week 1 |
| Q4 | Extension: Bézier+velocity GCS (recommended) vs clique cover vs EIT\*/FCIT\* | TBD (all, tentative at kick-off; final at the E1-done gate, Week 5) | B (+A) | Week 5 gate |
| Q5 | Report tool | **Decided (2026-11-20): LaTeX in the repo under `report/`** (IEEE template; Overleaf Git sync optional). Plan §9.1 | A | Done |

Other open items: contribution-% policy (agreed at kick-off, revisited Week 7; A); weekly sync slot (A, Week 1).

### G4 — E1 freeze (2026-12-21, decided by A; source `docs/meetings/g4_e1_freeze.md`)

B and C approve by PR review before the `e1-frozen` tag. Config: `experiments/configs/e1.yaml`.

| # | Item | Decision |
|---|---|---|
| G4-1 | Timing machine | This Mac (Apple M5 Max, macOS); plugged in, idle during runs; `tracemalloc: false` for timing runs (peak RSS still logged). Single thread (`OMP/MKL/OPENBLAS_NUM_THREADS=1`, solver threads = 1) |
| G4-2 | Exact MICP placement | Not in E1. `gcs_micp` runs in **E5** on small maps (≤ ~40 regions) |
| G4-3 | PRM\* budget | `budget_s = 1.0` s per run, radius mode, equal for every map |
| G4-4 | PRM\* budget mode | Grow the roadmap incrementally and keep partial work (no discard of the last doubling round); OMPL cross-check re-run after the fix |
| G4-5 | Cycle cuts | Marcucci/Drake two-cycle elimination (perspective) rows are part of the core relaxation; the model without them is an ablation (E4/E5) |
| G4-6 | Rounding | Default `"mixed"`: greedy + flow + up to N = 10 random walks, M = 100 trials; 30 rounding seeds per map. Pure `"random"` kept for E4(ii) |
| G4-7 | Instances and seeds | random_convex / random_nonconvex sizes 50/100/200; maze 6/10/14; 3 traps; 30 maps per cell (instance seeds 1000–1029); PRM\* 50 seeds (1000–1049); GCS 30 rounding seeds (1000–1029); boxes `n_cells = 64`; `vg_sweep` 5 timing repeats |
| G4-8 | Offline / online | Offline = query-independent work (VG build; decomposition + region graph; PRM\* roadmap). Online = per-query work, **including attaching s and g** (GCS: `attach_time_s`, like VG and PRM\*), then search/solve/rounding (Plan §1.3) |
| — | Solver time limit | E5 MICP: 60 s per map and decomposition, MIP gap 1e-6 |
| — | Per-run timeout (E1) | 180 s |

E1 dry run at G4: 47,775 runs, ≈ 6.5 h sequential estimate on one core (lower bound: GCS history is from the small W3 milestone maps).
