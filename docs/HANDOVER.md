# Handover: `advanced-algorithm` → team repo `advanced-algorithms-project-g6`

Written 2026-12-22 by Toàn (member A of the original plan; owner of PRM* + experiments in the team plan), with Claude Code.
This file travels with the merge, so a new working session in the team repo can start from here.

Related files: `docs/WORKLOG.md` (method, results, full commit list), `docs/REPRODUCE.md` (every command, in order),
`docs/review_queue.md` (open human decisions/checks), `docs/meetings/g4_e1_freeze.md` (E1 freeze decisions),
`docs/project/` (plan, task breakdown, progress log), `urgent-plan.md` (team rescue plan, overridden — see §4).

---

## 0. Current state (2026-12-24): start here

Sections 1–5 below describe the move into the team repo on 22/12 and are partly out of date. This section replaces them where they differ.

There are now **two separate reports**:

| | Team report | Toàn's independent report |
|---|---|---|
| Branch | `main` | `toan-e1-results` (this branch; not meant to be merged into `main`) |
| Format | Markdown, `report/sections/*.md` | LaTeX, `report/main.tex` and `report/sections/*.tex` |
| Experiments | 30 maps, four methods (`results/benchmark30/`) | E1–E6 on generated maps, three methods: VG + A*, GCS, PRM* |
| State | Submission due 24/12. PRs #17–#20 are merged | Data for E1–E3 complete, text partly written |

### 0.1 Done for the independent report

| Item | Result | Where |
|---|---|---|
| E1, main comparison | 47,775 runs on 273 maps, all ok. GCS with CDT reaches L* on 265/270 maps | `results/e1/REPORT.md`, `RESULTS_PROPOSAL.md`, `runs.jsonl.gz` |
| E2, scaling | 1,420 runs, all ok, clean tree (`a152256`), idle machine. Slopes: naive VG 2.39, sweep VG 1.93, PRM* build 1.19, GCS solve 1.44 (CDT) and 3.93 (boxes) | `results/e2e3/*.jsonl.gz`, `*_slopes.json`, `prm_fits.json` |
| E3, profiles | Largest stage: GCS relaxation solve 59–87 %, PRM* segment checks 71–97 %, sweep status structure 71–77 % | `results/e2e3/*_profile.json` |
| Checks on E2 | No GCS or PRM* path shorter than L*; naive and sweep VG give equal lengths on all 40 maps | – |

`results/e2` and `results/e3` hold the **old development timings**. Use `results/e2e3` instead.

Points to state correctly in the text:
- GCS on boxes: 80 of 225 E2 runs found no path because the regions were not connected, mostly on coarse grids.
- MICP on boxes: 9 of 30 runs hit the 60 s limit and 17 were disconnected. The fitted slope 9.32 rests on 4 points: do not quote it.
- `report/sections/07_results.tex`, E3, paragraph "GCS", and the caption of the E3 figure say that the restriction is among the most expensive stages. **This is no longer true**: the solve takes 81–87 % on the two larger covers, the restriction about 5–7 %.
- Two GCS figures still carry the label "DEV timings", and the legend of the MICP panel covers some points.

### 0.2 Next steps

The plan is `docs/PLAN_REPORT_RIENG.md` (in Vietnamese). **It is a draft: Toàn has not approved it yet, and nothing in it has been started.**

1. Reduced E4 (PRM* radius factor and k-nearest; VG pruning on/off). About 70 min. Configs and run script not written.
2. Reduced E5 (exact MICP on the 60 smallest random maps of E1, CDT and HM). About 5 min: a trial on 20 of these runs solved all of them, most in under 2 s, the slowest in 7 s. Config not written.
3. Regenerate `report/tables/numbers.tex` and the E2/E3 figures. `analysis/numbers_tex.py` still reads `results/e2` and `results/e3`, so its paths must be changed to `results/e2e3` (it also needs the unpacked `gcs.jsonl` and `prm.jsonl`).
4. Write Results (E1, E4, E5, E6), Setup, Overview, Introduction, Conclusion and Abstract. About 110 `\todoA/B/C` notes remain; A, B and C are roles from the old plan, not people.
5. Check the proofs and the 5 `UNVERIFIED` references, then compile (never compiled; `pdflatex` is installed, `latexmk` is not).

Open questions for Toàn: what the independent report is for (deadline, page limit), and whether to close PR #15 (`toan-e1-results` → `main`, still open).

Rules while an experiment runs: no edits, commits, branch switches or tests in this folder, and the tree must be clean at the start. Do not run PRM* jobs in parallel, because each run has a fixed time budget of 1 s.

### 0.3 Continuing from `main`

`main` is 34 commits ahead of the point where this branch started (`7205ce8`) and has moved the older work to `archive/`. This file on `main` is `archive/docs/HANDOVER.md`, in its **old version without this section**.

- **Team report:** work on `main` directly. Nothing from this branch is needed.
- **Independent report:** staying on `toan-e1-results` is simplest, because the LaTeX files and the E2 configs are in their normal places here.
- **Read one file without switching branch:** `git show toan-e1-results:docs/HANDOVER.md`
- **Bring this work into a branch made from `main`:** `git switch -c <new-branch> origin/main`, then `git merge toan-e1-results`. A trial merge on 24/12 had no conflicts. The results, `analysis/e1_report.py` and `scripts/run_e2_e3.sh` keep their paths, but these stay in `archive/`:

| On this branch | After merging with `main` |
|---|---|
| `report/main.tex`, `report/sections/*.tex`, `report/tables/` | `archive/report-latex/` |
| `experiments/configs/e2_*.yaml`, `repro_*.yaml` | `archive/experiments/configs/` |
| `report/figures/e2_*.pdf`, `e3_*.pdf` | `archive/report-figures/` |
| `docs/HANDOVER.md` | `archive/docs/HANDOVER.md` |

  After such a merge `scripts/run_e2_e3.sh` does not find its configs until its `CFG` path is changed.

The team README on `main` puts E1–E6 out of scope for the team report, so do not copy these numbers into it.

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
