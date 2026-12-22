# How to reproduce every step

All commands run from the repo root (`cd ~/source/advanced-algorithm`) unless noted.
Steps are listed in the order they were done. Generated files are overwritten; raw `results/**/*.jsonl` are git-ignored and regenerable.

## 0. Environment (once)
```bash
uv venv --python 3.12 .venv            # uv downloads Python 3.12 if needed
uv pip install --python .venv/bin/python -r requirements.txt
uv pip install --python .venv/bin/python -e .
# optional cross-check extras (macOS arm64 / Linux / WSL2)
uv pip install --python .venv/bin/python -r requirements-extra.txt   # drake, ompl, pyvisgraph, tqdm, ...
.venv/bin/python scripts/env_info.py                                 # prints OS/CPU/library/solver versions
```

## 1. Tests
```bash
.venv/bin/python -m pytest -q                                        # ~3 min, ~2850 tests
.venv/bin/python -m pytest -q --cov=gcsplan.geometry --cov-report=term-missing
```

## 2. Instances, traps, gallery, demo (Week 2)
```bash
.venv/bin/python scripts/make_traps.py        # regenerates src/gcsplan/instances/traps/*.json
.venv/bin/python scripts/gallery.py           # -> report/figures/instances_gallery.png
.venv/bin/python scripts/w2_demo.py           # -> media/w2_demo.png (VG + CDT + PRM* on one maze)
```

## 3. Runner smoke test
```bash
.venv/bin/python experiments/run.py experiments/configs/smoke.yaml --dry-run
.venv/bin/python experiments/run.py experiments/configs/smoke.yaml
```

## 4. Week 3 milestone table (20 tuning maps, ~2 min)
```bash
rm -f results/milestone_w3/runs.jsonl
.venv/bin/python experiments/run.py experiments/configs/milestone_w3.yaml > /dev/null
.venv/bin/python analysis/tables.py milestone results/milestone_w3/runs.jsonl --out results/milestone_w3.md
```

## 5. Cross-checks (Week 4; need requirements-extra)
```bash
.venv/bin/python -m gcsplan.crosscheck.vg_pyvisgraph --out crosscheck/vg_table.csv          # ~3 s
.venv/bin/python -m gcsplan.crosscheck.gcs_drake --out crosscheck/gcs_table.csv             # ~40 s, also writes gcs_summary.md
.venv/bin/python -m gcsplan.crosscheck.prm_ompl --seeds 50 --budget 1.0 --workers 5         # ~10 min, writes prm_table.csv, prm_runs.csv, prm_summary.md
```

## 6. E1 (main experiment, frozen at tag `e1-frozen`)
Run on the official timing machine (this Mac), plugged in, nothing else running.
```bash
.venv/bin/python experiments/run.py experiments/configs/e1.yaml --dry-run   # 47,775 runs, estimate
./scripts/run_e1.sh                                                          # resumable: re-run to continue
.venv/bin/python scripts/progress.py                                         # % done, errors, ETA
.venv/bin/python analysis/tables.py e1 results/e1/runs.jsonl --out report/tables/e1_partial.tex
```

## 6b. E1-lite (reduced E1 for the 24/12 deadline, incl. the team's maps M01–M04)
```bash
.venv/bin/python -m pytest -q tests/test_team_maps.py                       # M01–M04 load; L* matches the team repo
.venv/bin/python experiments/run.py experiments/configs/e1_lite.yaml --dry-run   # 6,305 runs, ~1–1.5 h
./scripts/run_e1.sh experiments/configs/e1_lite.yaml                          # same out file as full E1 (resume-compatible)
.venv/bin/python scripts/progress.py experiments/configs/e1_lite.yaml
```

## 7. Week 5: E2 scaling, E3 profiling, paper reproduction
PRM* (dev run took ~10 min; final run: set `method_seeds: {start: 0, count: 50}` and `out: results/e2/prm_final.jsonl` in the config):
```bash
.venv/bin/python experiments/run.py experiments/configs/e2_prm.yaml > /dev/null
.venv/bin/python analysis/plots.py e2_prm results/e2/prm.jsonl          # -> report/figures/e2_prm_loglog.pdf, results/e2/prm_fits.json
.venv/bin/python analysis/profile_prm.py                                # -> results/e3/prm_profile.json
.venv/bin/python analysis/plots.py e3_prm results/e3/prm_profile.json   # -> report/figures/e3_prm.pdf
```
Paper reproduction (maze ~10 min incl. vg_sweep L* ~107 s/maze; tightness and scaling a few minutes each):
```bash
.venv/bin/python analysis/repro.py run experiments/configs/repro_maze.yaml
.venv/bin/python analysis/repro.py run experiments/configs/repro_tightness.yaml
.venv/bin/python analysis/repro.py run experiments/configs/repro_scaling.yaml
.venv/bin/python analysis/repro.py table     # -> report/tables/repro.tex, results/repro/summary.json
.venv/bin/python analysis/repro.py figure    # -> report/figures/repro_scaling.pdf
```
GCS scaling and profile (dev sweep ~1.5 h):
```bash
.venv/bin/python experiments/run.py experiments/configs/e2_gcs.yaml > /dev/null
.venv/bin/python analysis/fig_gcs.py                         # -> report/figures/e2_gcs_loglog.pdf, results/e2/gcs_slopes.json
OMP_NUM_THREADS=1 .venv/bin/python analysis/profile_gcs.py   # -> results/e3/gcs_profile.json, report/figures/e3_gcs.pdf
```
Visibility graph scaling and sweep profile (dev run ~1.5 h, naive at n=2^11 ~85 s per build):
```bash
.venv/bin/python experiments/run.py experiments/configs/e2_vg.yaml > /dev/null
.venv/bin/python analysis/fig_vg.py          # -> report/figures/e2_vg_loglog.pdf, results/e2/vg_slopes.json
.venv/bin/python analysis/profile_vg.py      # -> results/e3/vg_profile.json, report/figures/e3_vg.pdf
```

### 7.1 G4 amendment: vectorised restriction and Clarabel accuracy (2026-12-22)
Decisions 9 and 10 of `docs/meetings/g4_e1_freeze.md`. Regression tests (direct Clarabel restriction
identical to the cvxpy reference; relaxation `optimal` on a ~160-region refined CDT):
```bash
.venv/bin/python -m pytest -q tests/test_gcs_restriction.py tests/test_gcs_relaxation.py
```
Relaxation accuracy on the E2 CDT sizes (seeds 0–2, all `max_area` values of `e2_gcs.yaml`; ~5 min) and on
the E2 box grids (~10 min, includes SCIP references):
```bash
OMP_NUM_THREADS=1 .venv/bin/python scripts/check_clarabel.py                 # -> results/e2/clarabel_check.json
OMP_NUM_THREADS=1 .venv/bin/python scripts/check_clarabel.py --kind boxes --out results/e2/clarabel_check_boxes.json
```
Before/after timing of the GCS pipeline at 3 sizes (before = cvxpy restriction + Clarabel default
regularisation; after = defaults):
```bash
OMP_NUM_THREADS=1 .venv/bin/python analysis/profile_gcs.py --restriction-method cvxpy --relax-static-reg default \
    --out results/e3/gcs_profile_before.json --no-plot
OMP_NUM_THREADS=1 .venv/bin/python analysis/profile_gcs.py   # -> results/e3/gcs_profile.json, report/figures/e3_gcs.pdf
```
After these changes E2 (`e2_gcs.yaml`) and E3 must be re-run before `analysis/numbers_tex.py`; E1 runs only
after the `e1-frozen-v2` tag.

**Final Week 5 timings (idle machine):** one script re-runs all timing steps above (archives old dev results first):
```bash
./scripts/run_week5_timing.sh                # all: vg gcs prm repro  (several hours)
./scripts/run_week5_timing.sh vg prm         # or a subset
```

## Map comparison with the team repo
```bash
.venv/bin/python scripts/compare_maps.py --g6 ~/source/advanced-algorithms-project-g6   # -> docs/map_comparison.md
```

## Before tagging an E1 freeze
```bash
./scripts/verify_freeze.sh      # tests, milestone table, Drake cross-check, E1 dry-run, numbers.tex (~10 min)
```

## Report
```bash
.venv/bin/python analysis/numbers_tex.py --out report/tables/numbers.tex   # all numbers quoted in the text (macros)
cd report && latexmk -pdf main.tex     # needs TeX (e.g. `brew install --cask basictex`); CI also builds it
```
