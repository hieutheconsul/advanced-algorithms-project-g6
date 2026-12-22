# Topic 3: Progress log

> **Work now happens in the team repo** `advanced-algorithms-project-g6` (https://github.com/hieutheconsul/advanced-algorithms-project-g6), Toàn's branch `toan` → PRs into `main`. Toàn's personal repo `~/source/advanced-algorithm` was merged into it with full history on 22/12 and is kept unchanged for reference.
> Companion files: `docs/HANDOVER.md` (start here), `migration_status.md`, `docs/review_queue.md`, `docs/REPRODUCE.md`, `urgent-plan.md` (team plan, override note at the top).
> Last update: 2026-12-22, after PR #12.

## How we run
- In the team repo: one change per PR from `toan`; the full test suite runs before every push; git identity `huatoanduong <huatoan.duong@gmail.com>`; push over the SSH alias `github.com-toanduong`; PRs are created with the gh account `huatoanduong` (switch back to the work account afterwards).
- Anything runnable from the command line is scripted and logged in `docs/REPRODUCE.md`; agents are used only for real coding/writing.
- Earlier (personal repo): tasks are grouped into **tracks** (one subagent per track, sequential tasks inside), several tracks in parallel, each with its own files.
- Agents never commit. The main session verifies (`.venv/bin/python -m pytest -q`) and commits per wave with the `huatoanduong` identity.
- HYBRID/HUMAN items and agent-made decisions go to `docs/review_queue.md`.

## Done and committed (personal repo)
| Commit | Scope |
|---|---|
| `d7dbead` | W1 Wave 1: skeleton, pyproject, README, env_check, PR template/CODEOWNERS, ai_use, plan.md draft, requirements matrix, LaTeX skeleton |
| `26634e9` | W1 Wave 2: pinned requirements (Py 3.12), envinfo, smoke/solver tests, CI workflow |
| `5e3fe42` | W2-A1 Instance/Polygon types + schema draft; W2-R1/R2 report §3 draft; review_queue.md |
| `fe3c70a` | W2 tracks: geometry kernel (slit rule), naive VG + A*, instance families + traps + gallery, CDT decomposition |
| `5f5d056` | W2-C5 PRM* v1, W2-C6 runner skeleton |
| `497a75c` | W3: sweep VG (== naive) + oracle, Hertel–Mehlhorn, GCS relaxation/restriction/solve_gcs, PRM* knn/union-find/budget, full JSONL runner, W2-T1 demo, report §3–5 drafts |

Test status at `497a75c`: 2075 passed, 1 skipped (MOSEK), 1 xfailed (GCS rounding on CDT random_convex size 33 seed 19), 1 xpassed.

## Done after the interruption (personal repo)
| Commit | Scope |
|---|---|
| `00b2133` | W3 milestone: vg_sweep/gcs in runner, milestone_w3 table (260 runs), metrics schema draft |
| `eded4a9` | W4-B4/B5 trapezoid + boxes decompositions |
| `23e4162` | W4-A1..A3 L* cache, A* counters, pyvisgraph cross-check (identical on 100 maps) |
| `4a1ddc3` | W4-B1..B3 MICP (SCIP via cvxpy), solver adapter, randomised rounding ("mixed" default) |

| `d3d427f` | W4-C1/C2 stats module, OMPL PRM* cross-check |
| `04f83e0` | W4-B6 Drake GCS cross-check (LB matches to 8e-9 with Drake's two-cycle rows) |
| `bffe6d1` | W4-R1/R2 report aligned with path-safe GCS, T3/T4(b) drafts, matrix |
| `2c52664` | W4-C4 runner resume, randomised gcs + gcs_micp, W4-C3 e1.yaml DRAFT, W4-C6 e1 table |
| `91e17e6` | resume-test fix |

Test status: 2822 passed, 11 skipped, 2 xpassed. **All agent-doable Week 1–4 cards are done.**

## Moved to the team repo (22/12)
| PR | Merged | Content |
|---|---|---|
| #8 | ✅ | Merge of the personal repo with full history (gcsplan package, common runner, stats, LaTeX report drafts, ~2,900 tests); README §1 "Why this experiment framework" (course standard §2.4); override note in `urgent-plan.md`; team single-run script kept as `experiments/run_single.py` |
| #9 | ✅ | Team methods registered in the runner: `vg_hieu` (src/visibility_graph.py), `fpp_thu` (src/fpp.py) + cross-check config `experiments/configs/team_methods.yaml` (env.json committed, clean tree) |
| #10 | ✅ | `migration_status.md`; old PRM* prototype `src/prm_star.py` removed → `gcsplan.prm.solve_map` for run_single / visualization / team test |
| #11 | ✅ | Placeholder `experiments/analyze.py` removed → `analysis/tables.py` + `analysis/stats.py` |
| #12 | open | Report rule: new content in LaTeX; markdown-to-LaTeX port deferred (open merge decision) |

Decisions taken for the move (details in `docs/HANDOVER.md` §1): our runner/stats framework is the team standard; GCS is method (b) with FPP as the paper-reproduction part; LaTeX report; generator benchmark (E1, 273 maps) + M01–M04 for illustration; full E1; teammates' code kept and registered as methods.

## Current state (2026-12-22)
- `main` at PR #11 (`90029b6`); `toan` = `main` + PR #12 + this update. Full suite: **2956 passed**, 14 skipped, 1 xfailed.
- E1 frozen at tag `e1-frozen-v2` (personal repo; config unchanged in the team repo). **Not run yet** — Toàn runs it.
- Cross-check of team methods (28 tuning maps): `vg_hieu` = L* on all random maps but slides along touching edges on mazes/traps (no slit rule); `fpp_thu` exact on M01–M04, false "no path" on non-axis-aligned maps (bounding-box decomposition).
- Report: LaTeX drafts §1–9 + appendix never compiled; markdown sections 01–05, 07 (Hiếu, Thư) not ported yet.

## Next steps (team repo)
1. **E1 (Toàn):** `cd ~/source/advanced-algorithms-project-g6 && ./scripts/run_e1.sh` overnight (plugged in, idle; ~8–12 h, resumable). Monitor: `.venv/bin/python scripts/progress.py`. Then E1 sanity check, main table, tag `e1-final`.
2. **Rewrite `urgent-plan.md`** into one team plan (Report Structure mapped to the LaTeX sections, Daily Plan 22–24/12 per member, References & Maps updated).
3. **M01–M04 in the runner** (loader + `{team: ...}` entries) and path-overlay figure — only with the team's agreement.
4. **Team decisions:** collision convention (slit rule vs `src/geometry.py`); FPP bounding-box limitation; merge the two FPP reproductions (`experiments/reproduce_fpp.py` vs `analysis/repro.py`).
5. **Report:** first LaTeX compile; port markdown sections (decide a/b/c first, see `migration_status.md`); new text only in `.tex`; Sections 6–7 from E1.
6. Final Week 5 timings: `./scripts/run_week5_timing.sh` on an idle machine; video (each member ≥ 5 min); clean re-run; LMS submission by **24/12**.

## History: personal repo (21–22/12)
### Autonomous run plan: Week 5 before E1 (started 2026-12-21, user away)
Decision (user): do the Week 5 tuning-seed work now, before E1. Claude runs it unattended; the user checks results on return.

**Phase A: 4 agents in parallel**
| Agent | Cards | Output |
|---|---|---|
| P: plotting + PRM* | W5-C5 `loglog_with_fit`, W5-C4 E2 PRM*, W5-C6 E3 PRM* | `analysis/plots.py`, `e2_prm_loglog.pdf`, `e3_prm.pdf` |
| A: visibility graph | W5-A2 E2 VG, W5-A3 slope fit, W5-A4 E3 sweep profile | `e2_vg_loglog.pdf`, `e3_vg.pdf`, slopes |
| B: GCS scaling | W5-B1 E2 GCS, W5-B2 figure, W5-B3 E3 GCS profile | `e2_gcs_loglog.pdf`, `e3_gcs.pdf` |
| R: paper reproduction | W5-B4 maze δ_relax, W5-B5 Euclidean tightness, W5-C7 scaling figure (W5-B6 FPP-lite optional) | `report/tables/repro.tex`, `repro_scaling.pdf` |

Rules for this phase:
- Tuning seeds only (0–99). No reporting seeds; E1 is untouched.
- Timings from this phase are **dev timings**: agents share the CPU. Each agent writes its timing configs; one script `scripts/run_week5_timing.sh` re-runs all E2/E3 timing configs one after another on an idle machine for the final figures (human step, after or before E1).

**Phase B (after A, Claude)**: run the full test suite, commit each track, write `scripts/run_week5_timing.sh`, then one report agent drafts §5 empirical paragraphs (T1 slope, GCS compile vs solve) and §7 E2/E3 plus the "Comparison with the paper" subsection from generated numbers.

**Not done in this run** (needs E1 or the human): W5-C1 finish E1, W5-A1 E1 sanity check, W5-C2 E1 main table, tag `e1-final`, gate G5, extension design W5-B7 (needs G5).

**When you return**: read the "Autonomous run log" below, then `docs/review_queue.md`, then launch E1 (`./scripts/run_e1.sh`) and optionally `./scripts/run_week5_timing.sh` on an idle machine.

### Autonomous run log
- (Claude appends one line per finished track/commit here.)
- `bd073e5` docs/REPRODUCE.md (step-by-step commands). From now on CLI-runnable work is scripted, not given to agents.
- `53dbcc8` W5 P: plotting helper `analysis/plots.py`; PRM* E2 slope 1.22±0.02 (build), E3 profile (collision checks 84–99%). Dev timings.
- `ddd6d45` W5 R: paper reproduction — maze δ_relax ≈ 0% (reproduced), tightness median 2.24% (differs from paper, documented), FPP-lite scaling; `report/tables/repro.tex`.
- W5 B: GCS E2 (CDT solve slope 1.39, boxes ~4.0) and E3 (restriction build is 46–55% of pipeline); Clarabel inaccurate from ~158 regions — **decide before E1** (see review_queue).
- `4dbdf24` W5 A: VG E2 naive slope 2.39 (not 3; early-exit scan), sweep 1.94; sweep profile dominated by SortedList.
- Phase A complete. Phase B: `scripts/run_week5_timing.sh` written (no agent), full suite 2905 passed. Next: report agent drafts W5 text.
- `77236bc`/`afce943` W5 report: `analysis/numbers_tex.py` (266 macros), §7 E2/E3 + paper comparison, §5 empirical paragraphs. Suite 2917 passed.
- **Autonomous run finished (2026-12-22).** Week 5 agent work done except E1-dependent cards. See review_queue "Week 5" sections, then run E1.
- `47f5eb7` tag **`e1-frozen-v2`** (2026-12-22): vectorised restriction (13–17x faster, identical results), Clarabel static_reg 1e-7 (24/24 optimal, LB valid), `scripts/verify_freeze.sh` passed (2927 tests, milestone unchanged in quality, Drake match 4e-10). **E1 is ready to run.**

## Human to-dos (details in docs/review_queue.md and migration_status.md)
- Review/merge PR #12; agree the collision convention and the report merge rule (a/b/c).
- Run E1 and the final Week 5 timing script on the timing machine.
- Install LaTeX (or use CI) for the first compile; verify every `UNVERIFIED` citation and every `\todoA/B/C`.
- Contribution % and AI-use declaration signed by all three.
