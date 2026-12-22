# Gate G4 — E1 freeze decisions (2026-12-21, decided by A)

| # | Decision | Value |
|---|---|---|
| 1 | Official timing machine | This Mac (Apple M5 Max, macOS); plugged in, idle during runs; tracemalloc off for timing runs |
| 2 | MICP | Not in E1; run in E5 on small maps (<= ~40 regions) |
| 3 | PRM* time budget | `budget_s = 1.0` per run |
| 4 | PRM* budget mode | Fix before E1: grow the roadmap incrementally / keep partial work (no discard of the last doubling round); re-run the OMPL cross-check |
| 5 | GCS relaxation | Add Marcucci/Drake two-cycle elimination (perspective) rows to the core model; the version without them becomes an ablation (E4/E5) |
| 6 | GCS rounding default | "mixed" (greedy + flow + up to N=10 random walks, M=100 trials), 30 rounding seeds per map; pure "random" kept for E4(ii) |
| 7 | E1 instances and seeds | random_convex / random_nonconvex sizes 50/100/200, maze 6/10/14, 3 traps; 30 maps per cell (seeds 1000–1029); PRM* 50 seeds; GCS 30 rounding seeds; boxes n_cells=64; vg_sweep 5 timing repeats |
| 8 | Offline/online split | Attaching start/goal to the GCS graph counts as **online** (Plan §1.3), consistent with VG and PRM* |

Still to sign: B and C approve this file (PR review) before the `e1-frozen` tag.

## Amendment (2026-12-22, decided by A) — before the E1 run
| # | Decision |
|---|---|
| 9 | Vectorise the GCS convex restriction (results must be identical within 1e-8; online time expected to roughly halve) |
| 10 | Fix Clarabel accuracy on larger graphs (scaling/settings) instead of accepting `optimal_inaccurate` |

These change GCS timings, so the freeze tag moves: `e1-frozen-v2` replaces `e1-frozen` once applied and tested.
