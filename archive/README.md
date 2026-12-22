# Archive — historical, non-final material

This folder preserves out-of-scope **tracked** files by moving their Git blobs into a documented historical location, without deleting data or rewriting Git history.

The active team scope (23 Dec 2026): 4 algorithms (VG by Hiếu, partial FPP by Thư, GCS and PRM* by Toàn), **FPP-only** reproduction, and a **shared 30-map axis-aligned rectangular-obstacle benchmark**. Original M01–M04 remain case-study illustrations. See root `README.md` and `report/README.md`.

## Archive groups
- `plans/`: obsolete urgent plan, old spreadsheet snapshot, migration note.
- `docs/`: Toàn's 8-week personal planning material, old handover/reproduction guide, review notes.
- `experiments/configs/`: old E2, legacy FPP-lite/GCS reproduction and milestone YAML configs.
- `results/`: E2/E3, other historic tuning/reproduction and environment data.
- `crosscheck/`: prior cross-check tables; not part of the final benchmark.
- `report-latex/`: earlier IEEE/LaTeX report, sections, tables and formulas.
- `report-figures/`: E2/E3, secondary reproduction, and gallery graphics.
- `scripts/` and `media/`: old E1/timing/freeze/demo scripts and demo asset.

## Why some old modules stay outside archive
Some legacy code remains at its original import path (`analysis/`, `src/gcsplan/`, `tests/`, `experiments/configs/e1.yaml`), because current Python modules or CI tests **still depend on it**. Moving those blindly would break imports or test contracts. Retaining code does **not** make the corresponding study part of the deliverable.

## How to restore
Browse history or retrieve a file using:
```bash
git show <pre-cleanup-commit>:<original-path>
```
To reuse something, copy it back explicitly on a branch, update references/imports, and run the tests.

**Do not use archived data to claim results for the 30-map benchmark.** Any new paper/report results must be rerun or verified using the current common protocol.
