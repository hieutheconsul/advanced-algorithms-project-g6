# Requirements traceability matrix

> W1-A5. Owner: A. Source: `Topic_3_Project_Plan.md` §2.1 (M), §2.2 (T), §2.3 (§3.2 points × algorithms, P), §7.2 Weeks 4–6 (E).
> Module paths are relative to `src/gcsplan/` unless they start with another top-level folder (Plan §9.3). Report files are in `report/sections/` (Plan §9.1.3).
> Algorithms: **a** = visibility graph + A\*, **b** = decomposition + GCS, **c** = PRM\*.
> Status values: `todo` → `wip` → `review` → `done`. Evidence = link to the merged file, test, figure or table.
> Update the row in the same PR that changes its status.

Total rows: 33 (M 5 + T 4 + P 18 + E 6).

## Minimum requirements (Plan §2.1)

| ID | Requirement | Owner | Module | Test | Report section | Target week | Status | Evidence |
|---|---|---|---|---|---|---|---|---|
| M1 | 2D polygonal environments (random convex, random non-convex, maze, traps) | C | `instances/` (`random_convex.py`, `random_nonconvex.py`, `maze.py`, `io.py`, `traps/*.json`) | `tests/test_instances.py` | `06_setup.tex` | W2 | todo | |
| M2 | (a) Visibility graph + A\* (own sweep, naive cross-check, own A\*) | A | `visgraph/` (`naive.py`, `sweep.py`, `astar.py`, `oracle.py`) | `tests/test_visgraph_naive.py`, `tests/test_visgraph_sweep.py`, `tests/test_astar.py` | `04_algorithms.tex`, `05_analysis.tex` | W3 | todo | |
| M3 | (b) Convex/box decomposition (≥ 2 types) + own GCS (MICP, relaxation, rounding) | B | `decomp/` (`cdt.py`, `hertel_mehlhorn.py`, `trapezoid.py`, `boxes.py`), `gcs/` (`graph.py`, `relaxation.py`, `micp.py`, `rounding.py`, `restriction.py`, `solvers.py`) | `tests/test_decomp_cdt.py`, `tests/test_decomp_*.py`, `tests/test_gcs_*.py`, `tests/test_solvers.py` | `04_algorithms.tex`, `05_analysis.tex` | W4 | todo | |
| M4 | (c) PRM\* with kd-tree and r(n) radius | C | `prm/` (`prmstar.py`, `unionfind.py`) | `tests/test_prm.py` | `04_algorithms.tex`, `05_analysis.tex` | W3 | todo | |
| M5 | Report path length, offline/online time, #regions, optimality gap vs (a) | C (+all) | `experiments/run.py`, `analysis/tables.py`, `results/e1/` | `tests/test_runner.py` | `07_results.tex` | W5 | todo | |

## Topic-specific analysis (Plan §2.2)

| ID | Requirement | Owner | Module | Test | Report section | Target week | Status | Evidence |
|---|---|---|---|---|---|---|---|---|
| T1 | VG in O(n² log n) and proof that shortest paths bend only at obstacle vertices | A | `visgraph/sweep.py` | `tests/test_visgraph_sweep.py` (sweep = naive) | `03_problem.tex`, `05_analysis.tex` | W5 | todo | |
| T2 | SPP in GCS is NP-hard (Hamiltonian Path), MICP formulation, relaxation is a lower bound (certified gap) | B | `gcs/micp.py`, `gcs/relaxation.py` | `tests/test_gcs_micp.py` (LB ≤ MICP ≤ UB) | `03_problem.tex`, `05_analysis.tex` | W4 | todo | |
| T3 | Number of regions vs path quality (exact cover ⇒ GCS opt = L\*; under-cover ⇒ ≥ L\*), theory + experiment | B (+C) | `decomp/`, `gcs/` | `tests/test_gcs_*.py` (rounded ≈ L\* on CDT/HM) | `05_analysis.tex`, `07_results.tex` | W6 | todo | |
| T4 | Certifying infeasibility: VG (open list empty), GCS (relative to the cover), PRM\* (cannot certify) | A + B | `visgraph/astar.py`, `gcs/relaxation.py`, `decomp/` | `tests/test_astar.py`, `tests/test_gcs_*.py` (infeasible fixtures) | `05_analysis.tex`, `07_results.tex` | W6 | todo | |

## §3.2 general analysis points × algorithms (Plan §2.3)

| ID | Requirement | Owner | Module | Test | Report section | Target week | Status | Evidence |
|---|---|---|---|---|---|---|---|---|
| P1a | Formal definition + complexity class: ESP among polygons is in P | A | n/a (theory) | n/a | `03_problem.tex`, `05_analysis.tex` | W2 | todo | |
| P1b | Formal definition + complexity class: SPP in GCS is NP-hard (vs 3D NP-hard, PSPACE-hard motion planning) | B | n/a (theory) | n/a | `03_problem.tex`, `05_analysis.tex` | W2 | todo | |
| P1c | Formal definition + complexity class: same problem as (a); PRM\* as anytime approximation | C | n/a (theory) | n/a | `03_problem.tex`, `05_analysis.tex` | W2 | todo | |
| P2a | Correctness: pseudocode, sweep invariant, A\* exact with consistent heuristic, termination | A | `visgraph/sweep.py`, `visgraph/astar.py` | `tests/test_visgraph_sweep.py`, `tests/test_astar.py` | `04_algorithms.tex`, `05_analysis.tex` | W4 | todo | |
| P2b | Correctness: LB ≤ OPT ≤ UB, rounding terminates, a-posteriori certified gap, complete relative to the cover | B | `gcs/relaxation.py`, `gcs/rounding.py`, `gcs/restriction.py` | `tests/test_gcs_rounding.py` | `04_algorithms.tex`, `05_analysis.tex` | W4 | todo | |
| P2c | Correctness: probabilistically complete (K&F Thm 22), asymptotically optimal (Thm 34) | C | `prm/prmstar.py` | `tests/test_prm.py` (γ\* formula) | `04_algorithms.tex`, `05_analysis.tex` | W4 | todo | |
| P3a | Time/space tied to data structures: sort + balanced BST O(n² log n) / O(n²); A\* binary heap O((V+E) log V) | A | `visgraph/sweep.py`, `visgraph/astar.py` | n/a | `05_analysis.tex` | W5 | todo | |
| P3b | Time/space: MICP size O(\|E\|) binaries, O(d\|E\|) continuous; relaxation = one SOCP; CDT O(n log n) | B | `gcs/micp.py`, `decomp/cdt.py` | n/a | `05_analysis.tex` | W5 | todo | |
| P3c | Time/space: kd-tree O(log n) per query, O(n log n) total; union-find | C | `prm/prmstar.py`, `prm/unionfind.py` | n/a | `05_analysis.tex` | W5 | todo | |
| P4a | Empirical validation: log–log naive vs sweep vs n, plus profiling | A | `experiments/configs/e2_vg.yaml`, `analysis/plots.py` | n/a | `05_analysis.tex`, `07_results.tex` | W5 | todo | |
| P4b | Empirical validation: solve time vs #regions; profile model build vs solver | B | `experiments/configs/e2_gcs.yaml`, `analysis/plots.py` | n/a | `05_analysis.tex`, `07_results.tex` | W5 | todo | |
| P4c | Empirical validation: time vs #samples; collision-check share of the profile | C | `experiments/configs/e2_prm.yaml`, `analysis/plots.py` | n/a | `05_analysis.tex`, `07_results.tex` | W5 | todo | |
| P5a | Design & ablation: pruning to convex-vertex / supporting edges, on vs off | A | `visgraph/prune.py`, `experiments/configs/e4_vg_prune.yaml` | `tests/test_prune.py` | `05_analysis.tex`, `07_results.tex` | W6 | todo | |
| P5b | Design & ablation: decomposition type × #regions; rounding N, M; relaxation vs MICP | B | `experiments/configs/e4_decomp.yaml`, `experiments/configs/e4_rounding.yaml` | n/a | `05_analysis.tex`, `07_results.tex` | W6 | todo | |
| P5c | Design & ablation: γ multiplier; radius vs k-nearest | C | `prm/prmstar.py`, `experiments/configs/e4_prm.yaml` | `tests/test_prm.py` | `05_analysis.tex`, `07_results.tex` | W6 | todo | |
| P6a | Optimality gap: (a) is the optimum; cross-check vs pyvisgraph / Polyanya | A | `crosscheck/vg_pyvisgraph.py`, `visgraph/oracle.py` | `tests/test_crosscheck_vg.py` (importorskip) | `05_analysis.tex`, `07_results.tex` | W4 | todo | |
| P6b | Optimality gap: MICP exact vs relaxation (LB) vs rounded; gap vs L\* | B | `gcs/micp.py`, `experiments/configs/e5.yaml` | `tests/test_gcs_micp.py` | `05_analysis.tex`, `07_results.tex` | W6 | todo | |
| P6c | Optimality gap: cost/L\* vs n | C | `prm/prmstar.py`, `experiments/configs/e5.yaml` | n/a | `05_analysis.tex`, `07_results.tex` | W6 | todo | |

## Experiments (Plan §7.2, Weeks 4–6)

| ID | Requirement | Owner | Module | Test | Report section | Target week | Status | Evidence |
|---|---|---|---|---|---|---|---|---|
| E1 | Main comparison of all methods on all M1 families, all M5 metrics (config frozen W4, tag `e1-frozen`; results tag `e1-final`) | C (+all) | `experiments/configs/e1.yaml`, `results/e1/`, `analysis/tables.py` | `analysis/checks/e1_sanity.py` (L_method ≥ L\* − 1e-6) | `07_results.tex` | W5 | todo | |
| E2 | Log–log scaling with fitted slopes ± SE for (a), (b), (c) | A, B, C | `experiments/configs/e2_*.yaml`, `results/e2/`, `analysis/plots.py` | n/a | `05_analysis.tex`, `07_results.tex` | W5 | todo | |
| E3 | Profiling: time share per pipeline stage for each method | A, B, C | `results/e3/`, `analysis/plots.py` | n/a | `05_analysis.tex`, `07_results.tex` | W5 | todo | |
| E4 | Ablations: (i) decomposition × #regions, (ii) rounding N × M, (iii) PRM\* γ / k-nearest, (iv) VG pruning | B (i, ii), C (iii), A (iv) | `experiments/configs/e4_*.yaml`, `results/e4/` | `tests/test_prune.py` | `07_results.tex` | W6 | todo | |
| E5 | Optimality gap on small instances: LB, MICP, UB, L\*; δ_relax, δ_opt; PRM\* cost/L\* | B (+C) | `experiments/configs/e5.yaml`, `results/e5/` | n/a | `07_results.tex` | W6 | todo | |
| E6 | Infeasibility certification on trap / enclosed-goal maps for (a), (b), (c) | A, B, C | `experiments/configs/e6.yaml`, `results/e6/` | infeasible-fixture tests in `tests/test_astar.py`, `tests/test_gcs_*.py` | `07_results.tex` | W6 | todo | |
