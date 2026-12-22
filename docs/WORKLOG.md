# Work log: how this repo was built

This file records what was done, how, and which decisions were taken, so the work can be audited and reproduced.
Commands to reproduce each step: `docs/REPRODUCE.md`. Open human decisions and checks: `docs/review_queue.md`. Freeze decisions: `docs/meetings/g4_e1_freeze.md`. Detailed progress: `docs/project/Topic_3_Progress.md`.

## Method
- **Source documents.** `docs/project/Topic_3_Project_Plan.md` (the plan) was split into task cards in `docs/project/Topic_3_Task_Breakdown.md`, ordered in dependency waves and labelled AGENT / HYBRID / HUMAN / GATE.
- **Execution.** Member A (`huatoanduong`) ran the project with Claude Code (Claude Opus 5.5). Code-writing tasks were given to subagents in parallel *tracks* (one agent per track, each owning its own files). The main session verified every track (`pytest`, re-runs), committed it with A's git identity, and logged agent-made decisions in `docs/review_queue.md`.
- **Agents never committed.** All commits are by `huatoanduong <huatoan.duong@gmail.com>` with a `Co-Authored-By: Claude` trailer (declare in the AI-use appendix, `docs/ai_use.md`).
- **Since 2026-12-22**, anything runnable from the command line (experiments, tables, figures, cross-checks, checks before a freeze) is done with scripts (`scripts/*.sh`, `analysis/*.py`), not agents, and every command is added to `docs/REPRODUCE.md`.
- **Timing.** Results produced while several agents shared the CPU are *dev timings*. Final timings are re-run on the official timing machine (this Mac) with `scripts/run_e1.sh` and `scripts/run_week5_timing.sh`.

## What was built (by plan week)
| Week | Done | Notes |
|---|---|---|
| 1 | Repo skeleton, pinned Python 3.12 env, CI workflow, LaTeX skeleton, plan/matrix/AI-log docs | GitHub repo not created yet (human) |
| 2 | Geometry kernel (relative EPS, slit rule), naive visibility graph + own A*, instance families (random convex/non-convex, perfect maze, 3 traps), CDT decomposition, PRM* v1, runner skeleton, demo figure | Slit rule = paths may not slide along edges shared by touching obstacles |
| 3 | Rotational-sweep VG (identical to naive on 266 maps), L* oracle, Hertel–Mehlhorn, GCS relaxation + restriction (path-safe edge constraint), PRM* k-nearest/union-find/budget, full JSONL runner, milestone table, report §3–5 drafts | GCS edge constraint x_v ∈ X_u ∩ X_v added (without it MICP < L*) |
| 4 | L* cache, A* counters, pyvisgraph/OMPL/Drake cross-checks, trapezoid + box covers, exact MICP (SCIP), randomised "mixed" rounding, stats module, runner resume, E1 config + table generator, report alignment | All three cross-checks agree |
| G4 | E1 frozen (8 decisions + 2 amendments), tags `e1-frozen`, `e1-frozen-v2` | Timing machine = this Mac; MICP moved to E5; PRM* budget 1 s; two-cycle cuts in core model; s/t attach counted online |
| 5 (pre-E1) | E2 scaling + E3 profiles for VG, GCS, PRM*; paper reproduction (maze, tightness, FPP-lite scaling); `numbers.tex` generator; §5/§7 text; vectorised restriction (13–17x faster); Clarabel accuracy fix | Dev timings; E1 not run yet |

## Key results so far (dev timings)
- VG: sweep == naive (edge sets and L*) on all test maps; naive slope 2.39 (early-exit scan, O(n³) worst case), sweep 1.94.
- GCS: LB ≤ L* everywhere; UB = L* on 19/20 milestone maps per cover; LB matches Drake to ~1e-9; maze relaxation gap ≈ 0% (paper reproduced); tightness on 2D cover graphs median 2.24% (differs from the paper's random graphs).
- PRM*: ~1% above L* at n=2000; within 0.15 pp of OMPL PRMstar at a 1 s budget.

## Still to do
See `docs/project/Topic_3_Progress.md` §Next steps and `docs/review_queue.md`. In short: run E1 (`./scripts/run_e1.sh`), final Week 5 timings, E1 sanity/table/`e1-final`, gate G5 (extension), Weeks 6–8 (ablations E4–E6, statistics, extension, full report, video, clean re-run, submission), plus human items (GitHub repo, LaTeX compile, citation checks).

## How to sync the project documents
```bash
VAULT="$HOME/Library/CloudStorage/GoogleDrive-toanduong.drive@gmail.com/My Drive/Backup/ObsidianVault/Master BK - HCMUT/Advanced Algorithm - Giải thuật nâng cao/Thầy Lê Hồng Trang/Assignments"
cp "$VAULT"/*.md docs/project/ && git add docs/project && git commit -m "docs: sync project documents from the vault"
```

## Commit history
- d7dbead 2026-12-21 W1: package skeleton, docs, report skeleton (Wave 1)
- 26634e9 2026-12-21 W1: pinned requirements, solver/smoke tests, env info, CI workflow (Wave 2)
- 5e3fe42 2026-12-21 W2: Instance/Polygon types, EPS policy, schema draft, report §3 draft (Wave 3)
- fe3c70a 2026-12-21 W2: geometry kernel, naive VG + A*, instance families, CDT decomposition (Waves 4-7)
- 5f5d056 2026-12-21 W2: PRM* v1 and experiment runner skeleton (Wave 6-7)
- 497a75c 2026-12-21 W3: sweep VG + oracle, Hertel-Mehlhorn, GCS relaxation/restriction, PRM* final, full JSONL runner, report drafts
- 00b2133 2026-12-21 W3: milestone table (vg_sweep/gcs methods, milestone config, analysis/tables.py, metrics schema draft)
- eded4a9 2026-12-21 W4: trapezoidal and axis-aligned box decompositions
- 23e4162 2026-12-21 W4: L* oracle cache, A* counters, pyvisgraph cross-check
- 4a1ddc3 2026-12-21 W4: exact GCS MICP (SCIP via cvxpy), solver adapter, randomised rounding
- d3d427f 2026-12-21 W4: statistics module and OMPL PRM* cross-check
- 04f83e0 2026-12-21 W4: Drake GCS cross-check
- bffe6d1 2026-12-21 W4: report aligned with path-safe GCS model, T3/T4(b) drafts, new algorithms, VG cross-check table; matrix update
- 2c52664 2026-12-21 W4: runner resume/hardening, randomised gcs + gcs_micp methods, E1 config draft, E1 table generator
- 4d8d1f9 2026-12-21 Fix flaky resume test when the truncation lands on a line boundary
- 91e17e6 2026-12-21 Make the resume test always produce a torn last line
- e4c18ee 2026-12-21 G4: record E1 freeze decisions
- dd6fb51 2026-12-21 G4: apply E1 freeze decisions
- bd073e5 2026-12-21 docs: REPRODUCE.md with step-by-step commands
- 53dbcc8 2026-12-21 W5: shared log-log plotting helper, PRM* E2 scaling and E3 profile (dev timings)
- 2fa1a1e 2026-12-21 docs: reproduce steps for PRM* E2/E3
- ddd6d45 2026-12-21 W5: paper reproduction (maze relaxation gap, tightness, FPP-style scaling)
- acbf364 2026-12-21 docs: reproduce steps and review items for paper reproduction
- e0307cc 2026-12-21 W5: GCS E2 scaling and E3 profile (dev timings)
- 2e467dc 2026-12-21 docs: GCS E2/E3 reproduce steps and review items
- 4dbdf24 2026-12-21 W5: visibility-graph E2 scaling and E3 sweep profile (dev timings)
- d810e42 2026-12-22 W5: run_week5_timing.sh (final idle-machine timing re-runs), reproduce steps, review items
- 77236bc 2026-12-22 W5: numbers.tex generator and report text for E2/E3 and paper comparison
- afce943 2026-12-22 Regenerate numbers.tex at a clean commit
- 696ab07 2026-12-22 docs: numbers.tex step and Week 5 report review items
- 4058419 2026-12-22 G4 amendment: vectorised restriction and Clarabel accuracy before E1
- 47f5eb7 2026-12-22 Vectorised GCS restriction, Clarabel accuracy fix, verify_freeze.sh
