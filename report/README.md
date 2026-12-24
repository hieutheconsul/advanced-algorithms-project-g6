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
9. Common **30-map** benchmark: 10 simple / 10 cluttered / 10 narrow, 4 algorithms on every map — repository activity attributed to Toàn, final ownership pending confirmation.
10. FPP reproduction (25/100/400 boxes) **and application** of FPP to the benchmark — Thư.
11. Conclusion — Hiếu.
12. References, contributions, AI use, reproducibility — all.

**Current sections:** `01_introduction.md`, `02_related_work_and_paper_reproduction_scope.md`, `03_problem_formulation.md`, `04_visibility_graph_astar.md`, `05_algorithm2_partial_fpp.md`, `06_gcs.md`, `07_prm_star.md`, `08_algorithm_analysis_fpp_gcs.md`, `09_benchmark_results.md`, `10_references.md` (legacy filename; content is FPP paper reproduction, **not a bibliography**), `11_conclusion_and_limitations.md`, and `12_references_and_contributions.md`. Section 12 consolidates references, author contributions and AI-use disclosure; its marked owner confirmations remain open before submission.

## Evidence and freeze
- Use **original** M01–M04 maps for visual explanation.
- Include results for the **same 30 benchmark maps** and the 4 algorithm implementations; show failures.
- Paper reproduction: **FPP only**. Sections 8–9 may discuss verified WP1/WP4/WP5 results as separate analyses; archived E1–E6 numeric summaries are not final evidence. WP4 is radius sensitivity, not literal component-removal ablation.
- Keep the FPP 25/100/400-box comparison as paper reproduction evidence.
- The 2,700-run B01–B30 benchmark is complete; its frozen raw log and WP1 postprocessing are the source for Section 9. Verified WP2 clearance/smoothness data are unavailable, and WP3 is excluded from the adopted evaluation.
- All figures/tables used in the report belong in active `report/figures/` and source files; archived figures are not report evidence.
- Use Markdown + inline/display LaTeX maths. PDF compilation/export is a separate final step; the old LaTeX CI job is intentionally retired.

**Reviewer checklist:** consistent map and collision contract; named authors; verified citations; no TODO placeholders; matching metrics and units; reproducibility details; contribution and AI-use statement; video and LMS deliverables.

**Map split:** M01–M04 are sanity checks/illustrations only. Generated B01–B30 are the comparative experimental dataset. Hiếu's VG baseline has already been run 5 times per map (150 runs in `results/benchmark30/`).

## Deterministic assembly

Edit `report/sections/*.md` as the authoritative report source. The explicit 12-file order, heading numbering, title metadata and image-path rebasing are in `report/build_final_report.py`:

```bash
python3 report/build_final_report.py
python3 report/build_final_report.py --check
```

The generated `report/final_report.md` uses manual heading numbers with `numbersections: false` for Pandoc. The builder checks that all 12 section files and referenced images exist. Submission date, member identifiers/roles and final AI declarations still need owner confirmation.
