# Report — active Markdown draft

**Single source of truth:** the Markdown sections in `report/sections/`. Earlier LaTeX files and generated E1/E2/E3 figures are preserved under `archive/report-latex/` and `archive/report-figures/`; they are **not part of the final report**.

## Confirmed contents
1. Introduction & goals — Hiếu.
2. Related work and **FPP-only** paper reproduction scope — Thư.
3. Problem formulation, original collision policy, axis-aligned rectangular obstacle setting — Hiếu.
4. Visibility Graph + A* — Hiếu, **the** optimal-length baseline.
5. Partial FPP — Thư, including axis-aligned limitations.
6. Independent GCS method — Toàn, **one** fixed decomposition/configuration.
7. PRM* — Toàn.
8. Algorithm correctness, guarantees, theoretical complexity and limitations — contributors.
9. Common **30-map** benchmark: 10 simple / 10 cluttered / 10 narrow/maze, 4 algorithms on every map — Toàn.
10. FPP reproduction (25/100/400 boxes) **and application** of FPP to the benchmark — Thư.
11. Conclusion — Hiếu.
12. References, contributions, AI use, reproducibility — all.

**Current sections:** `01_introduction.md`, `02_related_work_and_paper_reproduction_scope.md`, `03_problem_formulation.md`, `04_visibility_graph_astar.md`, `05_algorithm2_partial_fpp.md`, `06_gcs.md`, `07_prm_star.md`, `08_algorithm_analysis_fpp_gcs.md`, `09_benchmark_results.md`, `10_references.md` (legacy filename; content is FPP paper reproduction, **not a bibliography**), and `11_conclusion_and_limitations.md`. References, author contributions and AI-use disclosure must still be consolidated into the final submission; no placeholder is considered complete.

## Evidence and freeze
- Use **original** M01–M04 maps for visual explanation.
- Include results for the **same 30 benchmark maps** and the 4 algorithm implementations; show failures.
- Paper reproduction: **FPP only**. Do not include GCS paper reproduction, E1–E6, standalone scaling/profiling/ablation, or cross-check tables in the final report or appendix.
- Keep the FPP 25/100/400-box comparison as paper reproduction evidence.
- Do not assert final quantitative results until the 30-map runs are completed and validated.
- All figures/tables used in the report belong in active `report/figures/` and source files; archived figures are not report evidence.
- Use Markdown + inline/display LaTeX maths. PDF compilation/export is a separate final step; the old LaTeX CI job is intentionally retired.

**Reviewer checklist:** consistent map and collision contract; named authors; verified citations; no TODO placeholders; matching metrics and units; reproducibility details; contribution and AI-use statement; video and LMS deliverables.

**Map split:** M01–M04 are sanity checks/illustrations only. Generated B01–B30 are the comparative experimental dataset. Hiếu's VG baseline has already been run 5 times per map (150 runs in `results/benchmark30/`).
