# Handover: `advanced-algorithm` → team repo `advanced-algorithms-project-g6`

Written 2026-12-22 by Toàn (member A of the original plan; owner of PRM* + experiments in the team plan), with Claude Code.
This file travels with the merge, so a new working session in the team repo can start from here.

Related files: `docs/WORKLOG.md` (method, results, full commit list), `docs/REPRODUCE.md` (every command, in order),
`docs/review_queue.md` (open human decisions/checks), `docs/meetings/g4_e1_freeze.md` (E1 freeze decisions),
`docs/project/` (plan, task breakdown, progress log), `urgent-plan.md` (team rescue plan, overridden — see §4).

---

## 1. Decisions for the move (agreed 2026-12-22)

| # | Decision | Why |
|---|---|---|
| 1 | The experiment framework of this repo (runner, JSONL rows, stats, tables) becomes the team's common framework; the team README and `urgent-plan.md` are overridden on this point | The course experiment standard (Plan §2.4 / course brief §3.3): fixed seeds, separate tuning/reporting seeds, ≥30 instances, PRM* 50–100 runs, median + IQR, Wilcoxon/Mann–Whitney + Holm, equal budgets, hardware/library/solver versions and git hash in every result. The team's single-map runner cannot meet it without rewriting what already exists here |
| 2 | Move by **git merge with history** into branch `toan` of the team repo, then a PR into `main` | Keeps the 39 commits (individual contribution evidence); follows the team's branch + PR rule |
| 3 | Merge **at the repo root**: this repo's layout becomes the main one; team files stay beside it | One framework, no duplicate tooling |
| 4 | Report = this repo's **LaTeX** (`report/main.tex`, IEEEtran); the team's markdown sections are ported into it | Generated numbers (`numbers.tex`), theorem environments, the brief encourages LaTeX |
| 5 | Method (b) = **GCS** (relaxation LB + rounding UB, MICP for small maps, 4 decompositions); FPP (Thư) / FPP-lite is the secondary paper-reproduction part | GCS is the topic's lead algorithm and gives a certified gap; FPP-lite already reproduces the FPP scaling trend |
| 6 | Maps: this repo's generator (E1: 273 maps) + 3 traps for statistics; the team's M01–M04 for illustration and path overlays | 4 maps cannot support across-map statistics |
| 7 | E1 at full size (~47,775 runs, 8–12 h overnight), run by Toàn on this Mac | G4 freeze (tag `e1-frozen-v2`) |
| 8 | Teammates' code is **kept** and registered as runner methods (`vg_hieu`, `fpp_thu`) and used as cross-checks | Everyone keeps visible, credited work |
| 9 | This handover lives in both repos | Written here, carried over by the merge |

---

## 2. What we did in this repo

Execution: the original 8-week plan was split into task cards (`docs/project/Topic_3_Task_Breakdown.md`); subagents wrote code in parallel tracks; every track was verified (`pytest`, re-runs) and committed by `huatoanduong` with a Claude co-author trailer. Since 22/12 anything CLI-runnable is scripted and logged in `docs/REPRODUCE.md`.

**State: `main` at the commit of this file (after `11dbfe7`), tags `e1-frozen`, `e1-frozen-v2`; ~2,930 tests pass (`.venv/bin/python -m pytest -q`, ~3 min).**

| Area | What exists | Where |
|---|---|---|
| Geometry | `Polygon`/`Instance` types + JSON schema, relative EPS, robust predicates, interior-crossing test with the **slit rule**, cleanup/validation | `src/gcsplan/geometry/`, `docs/schema.md` |
| Instances | Generators `random_convex`, `random_nonconvex`, perfect `maze` (+ `maze_loops` in `analysis/repro.py`), traps `spiral`, `narrow_gap`, `enclosed_goal` (infeasible) | `src/gcsplan/instances/` |
| (a) Visibility graph | Naive O(n³) + rotational sweep (identical edge sets on 266 maps), own A* with counters, supporting-edge prune, L* oracle with cache | `src/gcsplan/visgraph/` |
| Decompositions | CDT, Hertel–Mehlhorn, trapezoidal map, axis-aligned boxes; convex regions in H/V form, adjacency, locator | `src/gcsplan/decomp/` |
| (b) GCS | Region graph + online s/t attach, vectorised relaxation with path-safe edge constraint and two-cycle cuts (Clarabel), exact MICP (SCIP), randomised "mixed" rounding, vectorised convex restriction, FPP-lite (polygonal phase) | `src/gcsplan/gcs/` |
| (c) PRM* | Radius and k-nearest, γ = 1.1·γ*, kd-tree, union-find early exit, incremental time-budget mode | `src/gcsplan/prm/` |
| Cross-checks | pyvisgraph (identical on 100 maps), OMPL PRMstar (within 0.15 pp of L*), Drake GCS (LB match ~1e-9) | `src/gcsplan/crosscheck/`, `crosscheck/` |
| Experiment framework | Method registry, subprocess-per-run runner, resume, timeouts, env + git hash per row, progress/ETA | `src/gcsplan/methods.py`, `src/gcsplan/experiments/`, `experiments/` |
| Analysis | Stats (median/IQR, bootstrap, Wilcoxon + rank-biserial, Holm, per-map aggregation), tables, log–log plots, `numbers.tex` (266 macros) | `analysis/` |
| Results so far | Milestone table (20 tuning maps), E2 scaling + E3 profiles (dev timings), paper reproduction (maze, tightness, scaling) | `results/`, `report/figures/`, `report/tables/` |
| Report | LaTeX §1–9 + appendix drafts with proofs (bend lemma, sweep, A*, GCS NP-hardness, LB ≤ OPT ≤ UB, exact/under-cover, infeasibility, PRM* guarantees); **never compiled yet** (no TeX installed) | `report/` |

Key results (dev timings): VG naive slope 2.39, sweep 1.94; GCS CDT relaxation solve slope 1.39, UB = L* on 19/20 milestone maps per cover, maze relaxation gap ≈ 0%; PRM* ≈ 1% above L* at n = 2000.

---

## 3. What moves to the team repo (the merge)

Everything in this repo, with history. Files/folders that exist in both repos and how each is resolved:

| Path | Team repo | This repo | Resolution |
|---|---|---|---|
| `README.md` | Team README (interface `solve()`, ownership, single-map runs) | Our README | Merge: our README as base + team ownership table + section "Why this framework" (§2.4 rationale) + team commands that still work |
| `requirements.txt` | Unpinned numpy/shapely/matplotlib/pytest | Pinned Python 3.12 superset | Ours (contains the team's packages) |
| `.gitignore` | Python, LaTeX aux, `*.mp4` | Ours | Union of both |
| `experiments/run.py` | Single map × single method | Our runner CLI | Ours stays `run.py`; team's becomes `experiments/run_single.py` (README updated) |
| `experiments/__init__.py` | Present | Absent | Keep |
| `src/` | `src/__init__.py`, `geometry.py`, `visibility_graph.py`, `prm_star.py`, `fpp.py`, `visualization.py` | `src/gcsplan/` package | Both kept side by side (team modules unchanged) |
| `tests/test_geometry.py`, `tests/test_prm.py` | Team tests | Our tests (same names) | Team's renamed to `tests/test_team_geometry.py`, `tests/test_team_prm.py` (pytest needs unique basenames) |
| `tests/test_fpp.py`, `tests/test_visibility.py` | Team tests | — | Keep |
| `report/` | `README.md`, `sections/0[1-4]_*.md`, `figures/M0*_full_graph.png` | `main.tex`, `sections/*.tex`, figures, tables | Both kept; markdown content ported into the `.tex` sections afterwards (§4) |
| `results/` | `README.md`, `visibility_summary.csv` | milestone, e2/e3, repro outputs | Both kept |
| `instances/` | M01–M04 JSON, schema, README | — (our instances live in `src/gcsplan/instances/`) | Keep |

### Scripts carried over
| Script | Purpose | Command |
|---|---|---|
| `experiments/run.py` | Run any config (resume, JSONL) | `.venv/bin/python experiments/run.py CONFIG [--dry-run]` |
| `experiments/configs/*.yaml` | e1 (frozen), e2_vg/gcs/prm, milestone_w3, repro_maze/tightness/scaling, smoke | — |
| `scripts/run_e1.sh` | E1 on the timing machine (thread vars, caffeinate, resume, log) | `./scripts/run_e1.sh [CONFIG]` |
| `scripts/progress.py` | % done, errors, ETA of a run | `.venv/bin/python scripts/progress.py [CONFIG]` |
| `scripts/run_week5_timing.sh` | Final E2/E3/repro timing re-runs on an idle machine + numbers.tex | `./scripts/run_week5_timing.sh [vg gcs prm repro]` |
| `scripts/verify_freeze.sh` | Tests, milestone, Drake cross-check, E1 dry-run, numbers.tex | `./scripts/verify_freeze.sh` |
| `scripts/compare_maps.py` | Map comparison with the team repo | `.venv/bin/python scripts/compare_maps.py --g6 PATH` |
| `scripts/check_clarabel.py` | Clarabel accuracy check on E2 sizes | see `docs/REPRODUCE.md` §7.1 |
| `scripts/env_info.py`, `gallery.py`, `make_traps.py`, `w2_demo.py` | Env dump, instance gallery, trap files, demo figure | see `docs/REPRODUCE.md` |
| `analysis/tables.py` | Milestone / E1 tables | `analysis/tables.py {milestone,e1} JSONL --out ...` |
| `analysis/stats.py`, `plots.py` | Statistics and plotting library | imported |
| `analysis/numbers_tex.py` | All numbers quoted in the report | `analysis/numbers_tex.py --out report/tables/numbers.tex` |
| `analysis/fig_vg.py`, `fig_gcs.py`, `profile_{vg,gcs,prm}.py`, `repro.py` | E2/E3 figures, profiles, paper reproduction | see `docs/REPRODUCE.md` §7 |

After the merge every script must run from the team repo root (all paths are repo-relative); `.venv` is recreated there (`docs/REPRODUCE.md` §0). Team scripts (`benchmark_visibility.py`, `reproduce_fpp.py`, `visualize_visibility.py`, `src/visualization.py`) stay unchanged. (22/12: the old placeholders `src/prm_star.py` and `experiments/analyze.py` were removed; PRM* = `gcsplan.prm`, analysis = `analysis/`.)

---

## 4. What continues in the team repo (in order)

1. **Merge** into `toan` (dry-run in a scratch clone first, list conflicts), resolve per §3, run the full suite + team tests, push, open the PR into `main` for review by Hiếu or Thư.
2. **Override the team docs**: README section "Why this framework", and a note at the top of `urgent-plan.md`: experiments follow the course standard §2.4 → common runner; method (b) = GCS main, FPP secondary; maps = generator + M01–M04 for illustration; report = LaTeX.
3. **Team maps**: loader for `instances/M0*.json` + runner entry `{team: M01_simple}`; check L* matches the team's `results/visibility_summary.csv` (it did, to 1e-9, in a reverted trial); path-overlay figure on M01–M04.
4. ✅ (22/12) **Register teammates' methods** — done, see `docs/review_queue.md` 'Team methods' for the cross-check findings: `vg_hieu` (wraps `src.visibility_graph.solve`) and `fpp_thu` (wraps `src.fpp.solve` once implemented) as runner methods; cross-check `vg_hieu` against `vg_sweep`.
5. **E1 (Toàn)**: `./scripts/run_e1.sh` overnight on this Mac (plugged in, idle), monitor with `scripts/progress.py`; then E1 sanity check, main table, tag `e1-final`.
6. **Report**: port `report/sections/0[1-4]_*.md` (Hiếu: intro, problem, VG; Thư: related work + FPP scope) into the `.tex` sections; first compile (install TeX or use CI/Overleaf); regenerate `numbers.tex`.
7. **Plan Weeks 6–8** (from `docs/project/Topic_3_Task_Breakdown.md`, waves 22–29): E4 ablations, E5 gap (MICP), E6 infeasibility, Holm claim list, `make_all.sh`; extension gate G5; animations, video (each member ≥ 5 min), clean re-run, LMS submission by 24/12.

---

## 5. Open human items carried over
From `docs/review_queue.md` (83 unchecked items), the ones that matter first:
- Create/confirm GitHub remote access, branch protection, reviewers for the PR.
- Verify every `UNVERIFIED` citation in `report/refs.bib` and the `PAPER` constants in `analysis/repro.py`.
- Owners verify the proofs marked `\todoA/B/C` (bend lemma, sweep, GCS propositions "(this work)", PRM* theorem numbers).
- Accept the modelling choices: slit rule, pinch points (VG passes them, GCS does not), GCS edge constraint, two-cycle cuts, Clarabel static regularisation 1e-7.
- Week 5 timings are dev timings → re-run with `scripts/run_week5_timing.sh` on an idle machine.
- Contribution % and AI-use declaration (`docs/ai_use.md`) signed by all three.
