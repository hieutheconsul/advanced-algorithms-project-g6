# Topic 3: Progress log (subagent execution)

> Companion to `Topic_3_Task_Breakdown.md`. Code repo: `~/source/advanced-algorithm` (branch `main`, git identity `huatoanduong <huatoan.duong@gmail.com>`, no remote yet). Open human items: `~/source/advanced-algorithm/docs/review_queue.md`.
> Last update: 2026-12-21, after the usage-limit interruption.

## How we run
- Tasks are grouped into **tracks** (one subagent per track, sequential tasks inside), several tracks in parallel, each with its own files.
- Agents never commit. The main session verifies (`.venv/bin/python -m pytest -q`) and commits per wave with the `huatoanduong` identity.
- HYBRID/HUMAN items and agent-made decisions go to `docs/review_queue.md`.

## Done and committed
| Commit | Scope |
|---|---|
| `d7dbead` | W1 Wave 1: skeleton, pyproject, README, env_check, PR template/CODEOWNERS, ai_use, plan.md draft, requirements matrix, LaTeX skeleton |
| `26634e9` | W1 Wave 2: pinned requirements (Py 3.12), envinfo, smoke/solver tests, CI workflow |
| `5e3fe42` | W2-A1 Instance/Polygon types + schema draft; W2-R1/R2 report §3 draft; review_queue.md |
| `fe3c70a` | W2 tracks: geometry kernel (slit rule), naive VG + A*, instance families + traps + gallery, CDT decomposition |
| `5f5d056` | W2-C5 PRM* v1, W2-C6 runner skeleton |
| `497a75c` | W3: sweep VG (== naive) + oracle, Hertel–Mehlhorn, GCS relaxation/restriction/solve_gcs, PRM* knn/union-find/budget, full JSONL runner, W2-T1 demo, report §3–5 drafts |

Test status at `497a75c`: 2075 passed, 1 skipped (MOSEK), 1 xfailed (GCS rounding on CDT random_convex size 33 seed 19), 1 xpassed.

## Done after the interruption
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

## Current state (2026-12-21)
- Last commit `dd6fb51`, tag **`e1-frozen`**: G4 decisions applied (incremental PRM* budget, GCS cycle cuts, s/t attach online, e1.yaml frozen, run/progress scripts, milestone re-run).
- Tests: 2849 passed, 11 skipped, 1 xfailed. No agent running.
- Milestone (new defaults): VG 20/20 exact; GCS CDT 19/20, HM 19/20 exact; median δ_relax 1.3–3.3%; PRM* median gap 1.1–1.5%.

## Autonomous run plan: Week 5 before E1 (started 2026-12-21, user away)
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

## Autonomous run log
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

## Next steps after the autonomous run
1. **You run E1 overnight on this Mac (tag e1-frozen-v2)** (plugged in, idle): `cd ~/source/advanced-algorithm && ./scripts/run_e1.sh` (47,775 runs, likely 8–12 h; resumable). Monitor: `.venv/bin/python scripts/progress.py`.
2. Final E2/E3 timing figures: `./scripts/run_week5_timing.sh` on an idle machine.
3. After E1: W5-A1 sanity check, W5-C2 E1 main table, tag `e1-final`, G5 gate (extension go/no-go).
4. Weeks 5–8 per `Topic_3_Task_Breakdown.md` waves 18–29.

## Things you can do yourself any time (saves time)
- `gh repo create topic3-gcs --private --source=. --push` in the repo, then branch protection, invite B/C, fix CODEOWNERS handles.
- `brew install --cask basictex`, then `cd report && latexmk -pdf main.tex`; send errors to Claude.
- Verify `UNVERIFIED` citations in `report/refs.bib`.

## Human to-dos so far (details in docs/review_queue.md)
- GitHub repo + remote + branch protection + CI check; replace `@B_HANDLE`/`@C_HANDLE`.
- Kick-off decisions (§13 Q1–Q4), TBDs in `docs/plan.md`.
- Freeze `docs/schema.md` (EPS policy), confirm the slit rule and the GCS edge-intersection constraint.
- Verify every citation flagged `UNVERIFIED` and every `\todoA/B/C` in the report.
- Install LaTeX (or rely on CI) to compile the report for the first time.
