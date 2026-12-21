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
- [ ] `tracemalloc` is on by default in the runner and inflates timings of pure-Python code: use `tracemalloc: false` for timing experiments (E1/E2) and a separate memory pass.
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
