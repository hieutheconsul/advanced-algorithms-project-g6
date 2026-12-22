# Human review queue

Items that agents drafted and a human owner must verify or decide. Tick when done; move decisions into `docs/plan.md` or meeting notes.

## Gate G1 (Week 1) — pending human
- [ ] (A) Create GitHub repo `topic3-gcs`, `git remote add origin`, push, branch protection, add B and C (W1-H1)
- [ ] (A) Replace `@B_HANDLE` / `@C_HANDLE` in `.github/CODEOWNERS`
- [ ] (C) Confirm CI is green on ubuntu + windows, and that the LaTeX job builds (`xu-cheng/latex-action@v3` inputs written from memory)
- [ ] (all) Each account has >= 1 merged PR; `env_check.md` rows filled; MOSEK licences (W1-H2, W1-H3)
- [ ] (all) Kick-off decisions §13 Q1–Q4 and TBD values in `docs/plan.md` (W1-H4, W1-H6)
- [ ] (all) Decide: keep extra thread vars `MKL_NUM_THREADS`, `OPENBLAS_NUM_THREADS` in plan.md?
- [ ] (A) LaTeX: `subcaption` vs `subfig[caption=false]` with IEEEtran; accept `def:` label prefix

## Week 2 — schema freeze (W2-A1, Monday sync)
Confirm or change the assumptions in `docs/schema.md` §6:
- [ ] EPS_REL = 1e-9 relative to the bounds-box diagonal; orientation test as |det| <= eps*|b-a|
- [ ] Strict `from_dict` (unknown keys / other schema versions raise)
- [ ] Hash depends on obstacle order and polygon start vertex (no canonical rotation)
- [ ] Family names and `meta.feasible` convention
- [ ] Record the freeze in `docs/meetings/w2-mon.md`

## Report citations and claims (W2-R1, W2-R2)
A must verify:
- [ ] Hershberger–Suri 1999: O(n log n) time and space
- [ ] Lee 1978 thesis (title, school, year) and attribution of the O(n^2 log n) sweep
- [ ] Canny–Reif 1987: exactly which 3D problem is NP-hard; FOCS pages
- [ ] Reif 1979: generalised mover's problem PSPACE-hard; FOCS pages
B must verify:
- [ ] Marcucci et al. 2024 Thm 1: Hamiltonian-path variant (directed, fixed s–t), SPP paths visit vertices at most once
- [ ] Thm 2 conditions (Euclidean cost, DAG, disjoint sets)
- [ ] SIAM J. Optim. 34(1):507–532, DOI 10.1137/22M1523790
- [ ] Def. 2 assumptions (non-empty compact X_v) match the paper
- [ ] Decide: perspective MICP in Def. 2 (§3) or only in §4
- [ ] Remove `note = {UNVERIFIED ...}` fields from refs.bib once checked (IEEEtran prints them)

## Week 2 — geometry semantics (W2-A3/A4, W2-C3) — team decision
- [ ] **Slit rule** (beyond the plan): `segment_is_free` blocks paths sliding along an edge shared by two touching obstacles or flush with the box boundary (paths must lie in the closure of the interior of free space). Without it the `enclosed_goal` trap and full-height walls leak. Confirm and add to `docs/schema.md`; the W3 sweep must implement the same rule.
- [ ] **Pinch points** (two obstacles touching at one point) stay passable. Generators must merge walls that meet only at corners (maze does, via shapely union).
- [ ] `enclosed_goal` trap is built from 4 touching rectangles (schema forbids holes); it is infeasible only under the slit rule. Alternative: allow polygons with holes.
- [ ] Start/goal on maze/trap maps lie exactly on a CDT diagonal; `locate()` picks the smallest region index. W3-B2 must choose: attach to one region or to all containing regions.

## Week 3 — decisions and claims
GCS model (B) — **important**
- [ ] Code uses an extra constraint `edge_intersection=True`: on region→region edges `A_u z'_e <= b_u y_e`, so the point where the path enters v lies in X_u ∩ X_v and every segment stays inside one region. Without it the MICP can go *below* L* (segments cut obstacle corners; observed 90.08 vs 90.23). Plan §4.4 must be updated, and report §3 (Def. 2 / MICP, `rem:gcs-collision-free`) must describe this path-safe model, so that "exact cover ⇒ GCS = L*" (§9.1.5 item 8) holds.
- [ ] CDT `random_convex` size 33 seed 19: relaxation weak (LB 85.0 vs L* 93.8); greedy/flow rounding gives 100.56; SCIP MICP gives L*. Marked xfail; target for W4-B3 randomised rounding.
- [ ] Refined CDT (max_area=5, ~2.4k regions): Clarabel returns `optimal_inaccurate` at default tolerances. Decide solver settings (or MOSEK) before E2.
- [ ] Restriction parameterises facet points as p + λ(q−p) (conditioning) and uses Clarabel tol 1e-10.
- [ ] HM region ratio vs CDT is 0.518 on average (plan target "≤ 4× fewer" is vague; fine).

PRM* / runner (C)
- [x] `tracemalloc` is on by default in the runner and inflates timings of pure-Python code: use `tracemalloc: false` for timing experiments (E1/E2) and a separate memory pass. *Decided G4-1: off in e1.yaml.*
- [ ] Budget mode: offline time includes all doubling rounds; `collision_checks` counts the final roadmap only.
- [ ] Pinch points break PRM* guarantees (probability-zero passage): exclude from generators or report separately.
- [ ] PRM* query complexity: roadmap O(N log N) expected, A* adds a log factor; plan §2.3 says O(n log n).

Report (W3-R1..R3) — owners verify every `\todoA/B/C`
- [ ] A: de Berg lemma/section numbers, ccw mirroring of VisibleVertices vs sweep.py, degenerate rays, Hart et al. 1968 theorem number, slit-rule remark
- [ ] B: MICP vs Marcucci 2024 §5, perspective-cone sources, LB >= ||g−s|| (own claim?), Hertel–Mehlhorn 1985 bib and 4·OPT bound, box decomposition alg missing
- [ ] C: Karaman–Frazzoli theorem numbers (22/34), robust feasibility definitions, kd-tree / union-find citations
- [ ] Label prefixes `def: rem: prop: cor:` not in plan §9.1.2 list — accept
- [ ] Still missing: T3, T4(b) propositions, fig_sweep
- [ ] (A) Sweep complexity: O(n^2 log n) on generic input; degenerate pairs (mazes, touching obstacles) fall back to the O(h) kernel; each polygon edge pays one O(h) slit check (O(n·h)). State this in T1. Crossover vs naive at n≈64; 2.4x faster at n=512 (profile: SortedList 37%, Python loop 30%).
- [ ] (A) Open proof gap in the sweep's "restricted check" (nearly-parallel edge within ~4eps); no mismatch on >300 maps.

## Week 3 milestone (results/milestone_w3.md)
- [ ] GCS rounding not always exact: HM misses 3/10 random_convex (gap 4.9–5.8%), CDT misses 1/10 random_nonconvex (0.87%); median δ_relax 4–6%. Target for W4-B3 randomised rounding.
- [x] s/t attachment is counted in GCS offline time (`graph_build_time_s`) but Plan §1.3 says connecting s and g is online. Decide at the metrics freeze. *Decided G4-8: online (`attach_time_s`), docs/plan.md §2.1.*
- [ ] Track or ignore `results/*/env.json` (machine info)?
- [ ] PRM* outlier: random_convex s=1 method seed 8, gap 23% (other homotopy class).

## Week 4 decompositions (W4-B4/B5)
- [ ] (A) Review trapezoid.py for vertical-ray degeneracies (card W4-B4 review step).
- [ ] GCS on trapezoids: 3/23 maps UB > L* (grid_s0/s2/s3), MICP gives L*: rounding issue, pass to W4-B3.
- [ ] Finding for E6: boxes report false infeasibility on narrow_gap up to n_cells=128 (coverage 0.99); spiral at n_cells=16 has the start uncovered.

## Week 4 GCS (W4-B1..B3)
- [x] **Default rounding changed to "mixed"** (greedy + flow + up to 10 random paths, seed 0 by default). Changes GCS UB vs results/milestone_w3. Approve before E1 freeze; re-run the milestone after. *Approved G4-6 (N=10, M=100, 30 seeds; pinned in e1.yaml). Milestone re-run still to do.*
- [x] Runner: make `gcs` a randomised method (pass runner rng/seed, `max_trials`) so E1 gets >= 30 rounding seeds (Plan §2.4).
- [ ] Hard map (CDT rc33 s19): "mixed" finds L* for 24/30 seeds on CDT, 30/30 on HM.
- [ ] SCIP via cvxpy confirmed; MICP 0.03–4.6 s for <= 58 regions. MOSEK untested (no licence).
- [ ] Clarabel `optimal_inaccurate` is accepted and flagged (`inaccurate=True`), not treated as failure.

## Week 4 stats + OMPL (W4-C1/C2)
- [x] PRM* budget mode discards the unfinished doubling round (stops at n=3200 vs OMPL ~4470 in 1 s): keep the partial round or grow by x1.5 before E1 equal-budget comparisons. *Decided G4-4: grow incrementally, keep partial work; re-run the OMPL cross-check after the fix.*
- [ ] k_PRM: OMPL uses 1.5e (critical constant), ours 2e; radius uses 1.1·gamma*. Decide (E4(iii) sweeps it anyway).
- [x] `crosscheck/prm_runs.csv` (3000 raw runs) left untracked; `prm_summary.md` numbers are hand-typed (fine for a note, not for the report).

## Week 4 Drake cross-check (W4-B6)
- [x] Drake's relaxation includes Marcucci's two-cycle elimination (perspective) rows; ours does not, so LB_ours is up to 5.8% looser (median 0.28%). Decide: adopt these rows in the core model before E1, or keep as an E5 ablation. *Decided G4-5: core model; without them = E4/E5 ablation.*
- [ ] Drake install pulled `mosek` (unlicensed); cvxpy now lists MOSEK but solver pick still requires a licence (OK). Drake MIP unavailable without MOSEK/Gurobi.
- [ ] requirements-extra: pin drake==1.60.0 (tested).

## Week 4 report (W4-R1/R2)
- [ ] (B) Verify proofs of prop:exact-cover, prop:under-cover, prop:gcs-infeasible, lem:restriction; "locally connected except at pinch points" for CDT/HM/trapezoid.
- [ ] (Team) **Pinch points**: VG treats them as passable, GCS region graph ignores point contacts (blocks them). Decide one semantics or report the difference.
- [ ] (B) Update Plan §4.4 to the path-safe model; check Marcucci 2024 allows edge constraints.
- [ ] (A) Notation clash: K = #regions vs K = path length in def:spp-gcs.
- [ ] (A) rem:sweep-impl: confirm definition of h; fill crossover/profile numbers from numbers.tex.
- [ ] No maze pyvisgraph cross-check in the CSV yet (text says differences are expected).
- [ ] Replace hand-typed numbers in tab_crosscheck_vg.tex with generated output.

## Gate G4 — E1 freeze decisions (decided 2026-12-21, docs/meetings/g4_e1_freeze.md; recorded in docs/plan.md §10)
Final config experiments/configs/e1.yaml: dry-run 47,775 runs, ≈ 6.5 h sequential estimate (lower bound; GCS history from small W3 maps). Was 48,867 with gcs_micp.
- [x] Official timing machine — this Mac (M5 Max), plugged in, idle (G4-1)
- [x] PRM* `budget_s` = 1.0 and the budget-mode doubling fix (keep partial work) (G4-3, G4-4)
- [x] `gcs_micp` moved to E5 (small maps, <= ~40 regions); MICP time limit 60 s (G4-2)
- [x] Instance sizes (random 50/100/200, maze 6/10/14) and seeds 1000–1029; PRM* 50 seeds; GCS 30 rounding seeds (G4-7)
- [x] Rounding default "mixed" (N=10, M=100); Drake two-cycle rows in the core model (G4-5, G4-6)
- [x] Boxes `n_cells` = 64; vg_sweep timing repeats = 5 (G4-7)
- [x] s/t attachment online; tracemalloc off (G4-8, G4-1)
- [x] docs/plan.md §2.1: add gcs_micp, certified_optimal, n_trials, repeat, attach_time_s, resume behaviour
- [ ] (B, C) Approve g4_e1_freeze.md + e1.yaml by PR review, then tag `e1-frozen` (only after the PRM* budget fix, two-cycle rows and online s/t attachment are merged)
- [ ] (C) Launch `scripts/run_e1.sh` on the timing machine (W4-C5); check `scripts/progress.py` daily; >= 25% by end of W4

## After G4 changes (cycle cuts, incremental PRM*, s/t online)
- [ ] HM map random_convex n13 s3: with cycle cuts the relaxation gives zero flow to the optimal sequence, rounding UB 103.96 vs L* 87.20 (Drake same); MICP = L*. Non-strict xfail. Mention in E5 discussion.
- [ ] Milestone re-run: CDT 19/20 and HM 19/20 exact (random_nonconvex has one 1.86% miss); median δ_relax now 1.3–3.3% (was 4–6%).
- [ ] PRM* now reaches ~1.13x OMPL's samples in 1 s and beats OMPL by ~0.15 pp of L*; k_PRM (2e vs 1.5e) still open (E4(iii)).
- [ ] One flaky failure seen once in the full suite under load (passed on rerun) — likely a timing-sensitive PRM budget test; watch it.
- [ ] B and C approve docs/meetings/g4_e1_freeze.md (tag `e1-frozen` created by A on 2026-12-21).

## Week 5 paper reproduction (W5-B4..C7)
- [ ] (B) Verify every PAPER constant in analysis/repro.py (Science Robotics §7.2/Fig. 5 maze, SIAM §9.2 tightness, FPP §VII-B/Fig. 8) against the published versions.
- [ ] Tightness differs from the paper: median relaxation gap 2.24% (21% tight) on our 2D cover graphs vs "tight in almost all" on the paper's random R^4 graphs. Discuss in §7 comparison (instance type, path-safe edge constraint).
- [ ] Maze: E1 `maze` generator is a perfect maze (region graph is a tree, δ_relax = 0 trivially); `maze_loops` (100 walls removed) follows the paper. Decide whether E1 should also include maze_loops (would need a new tag).
- [ ] FPP-lite implements only the polygonal phase (no Bézier, no preprocessing SOCP); state this.
- [ ] PRM* on mazes is ~10x slower per check (merged wall polygons defeat the STRtree prefilter) — consider splitting large wall polygons for collision checks (affects E1 maze timings).

## Week 5 GCS scaling (W5-B1..B3)
- [x] **Clarabel accuracy**: `optimal_inaccurate` on most CDT runs from ~158 regions and on half of the box runs; `solver_error` on 3/5 maps at ~5k regions. Decide before final E2 (and check E1 large maps): tighter/looser Clarabel settings, scaling, or MOSEK licence. → G4 amendment 10 (2026-12-22): relaxation now uses `static_regularization_constant=1e-7` (`solvers.CLARABEL_STATIC_REG`, logged in `clarabel_opts()` / `GCSResult.solver_options`). `scripts/check_clarabel.py`, E2 CDT sizes, seeds 0–2 (24 maps): before 5 optimal / 17 inaccurate / 2 solver_error → after 24/24 optimal; boxes n_cells ≤ 64: 4/6/0 → 10/10 optimal. Coordinate normalisation alone did not help (6 optimal / 18 inaccurate) and makes LB less accurate; kept as `normalize=` option, default off.
- [ ] (B) Review the Clarabel change: (i) the **old `optimal_inaccurate` LBs were not strictly valid**: on maps where the relaxation is tight they exceed L* by up to 3.8e-7 relative (7/24 runs > 1e-9); after: max 3.8e-9 (= tolerance-1e-10 reference 2.2e-9, SCIP agrees within 6e-7). (ii) Relaxation solve is ~18% slower on the maps where the old setting finished (14.7 s → 17.3 s summed; small maps unchanged). (iii) `results/e2/gcs.jsonl` and `gcs_slopes.json` are pre-change: re-run E2 (`e2_gcs.yaml`) before `numbers_tex.py`. (iv) Boxes n_cells 96/128 not checked (relaxation ~30 s per solve; too slow for the 5-variant script).
- [x] **Restriction is slow**: rebuilding/compiling a cvxpy problem per candidate path is 46–55% of the GCS pipeline. Vectorise or use a parametrised problem (roughly halves online time). Changes GCS online timings, so decide before E1 runs (would need a new tag). → G4 amendment 9: `solve_restriction(method="clarabel")` (default) assembles the conic data as sparse arrays in cvxpy's own layout and calls Clarabel directly; `method="cvxpy"` keeps the old model. Bitwise-identical UB and waypoints on 1242 candidate paths (CDT, refined CDT, HM, trapezoid, boxes incl. overlap adjacencies); tests `test_direct_matches_cvxpy`, `test_conic_data_layout_matches_cvxpy`. Restriction time ÷13–17, online time ×0.36–0.65 (DEV, `results/e3/gcs_profile_before.json` vs `gcs_profile.json`).
- [ ] (B) Review the direct restriction: it mirrors cvxpy 1.10's canonical row/column order on purpose (identical data ⇒ identical solution even where the optimum is not unique; the smaller substituted model gave the same UB within 4e-10 but waypoints up to 2.5% apart on collinear stretches). A cvxpy upgrade could change that layout: `test_conic_data_layout_matches_cvxpy` then fails, but results stay correct (only the bitwise identity is lost).
- [ ] (A/B) After review: commit, re-run E2-GCS and E3 on the idle machine, regenerate `numbers.tex`, then tag `e1-frozen-v2` (the E3 profile and `report/figures/e3_gcs.pdf` in the tree were regenerated on a dirty tree, DEV timings). `methods.py` (`gcs` rows) does not yet log `relax_solver_options` / `restriction_method` that `solve_gcs` now returns: add them to the JSONL row if wanted (outside this task's files).
- [ ] Boxes: coarse grids disconnected (n_cells 8 on every map); MICP on boxes times out at ~56 regions while unrefined CDT (~80 regions) solves in 1–2 s.

## Week 5 visibility graph (W5-A2..A4)
- [ ] (A) Naive VG measured slope 2.39±0.02, not 3: the per-pair obstacle scan stops at the first blocker, so the work per pair grows ~n^0.4 on these maps. Reword T1/§7 as "O(n^3) worst case, ~n^2.4 measured" (or add a mostly-visible map family to show n^3).
- [ ] (A) Sweep slope 1.94±0.02 (n^2 log n predicts ~2.16 on this range): log factor hidden by per-source Python overhead; status tree dominates the profile (45–77%).
- [ ] All Week 5 numbers are dev timings (CPU shared). Final: `./scripts/run_week5_timing.sh` on an idle machine (not while E1 runs).

## Week 5 report text (§5 point 4, §7 E2/E3/paper comparison)
- [ ] Owners verify the claims flagged in the text (\todoA/B/C): naive early-exit explanation; SortedList O(log n) caveat; GCS "restriction ≈ solve" at large sizes; tightness cause; PAPER constants; add FPP paper to refs.bib.
- [ ] Update Global rule 7 / Plan §9.1.2: numbers.tex is written by `analysis/numbers_tex.py` (named so it doesn't shadow Python's `numbers` module).
- [ ] Layout risks once LaTeX compiles: repro.tex may overflow a column; E3 figure* may be too tall; subcaption + IEEEtran warning.
- [ ] After idle-machine re-runs: regenerate numbers.tex and re-read §7 wording.

## Team methods in the runner (vg_hieu, fpp_thu) — 22/12
Cross-check `experiments/configs/team_methods.yaml` (28 maps, tuning seeds), against `vg_sweep` L*:
- [ ] (Hiếu + team) `vg_hieu` = L* on 20/20 random maps, but on 4/5 mazes and the `enclosed_goal` trap it returns paths that slide along edges shared by touching obstacles: shorter than L* and rejected by our kernel (`path_valid = False`); it also "solves" the infeasible trap. Cause: no slit rule in `src/geometry.py`. Decide one collision convention for the report (our slit rule, or note the difference).
- [ ] (Thư) `fpp_thu` replaces every obstacle by its bounding box (designed for axis-aligned maps): exact on M01–M04, but false "no path" on 4/20 random maps, 4/5 mazes and `narrow_gap`; found paths are > L* (inner cover). State the limitation in the FPP section, or extend the decomposition to non-axis-aligned obstacles.
