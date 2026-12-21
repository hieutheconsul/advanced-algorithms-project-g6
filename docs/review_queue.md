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
