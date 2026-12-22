# Reproduce the current Group 6 scope

This document replaces the historical E1–E6 / LaTeX reproduction guide, which is preserved in `archive/docs/REPRODUCE.md`.

## Setup
Use Python 3.12 from repository root:
```bash
python3.12 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install -e .
python -m pytest -q
```

## Existing case studies
```bash
python -m experiments.run_single --map instances/M01_simple.json --method visibility
python -m experiments.run_single --map instances/M01_simple.json --method fpp
python -m experiments.run_single --map instances/M01_simple.json --method prm_star --seed 42
python -m experiments.benchmark_visibility
python -m experiments.reproduce_fpp
```

The common YAML runner remains `python experiments/run.py CONFIG.yaml`. Current `experiments/configs/smoke.yaml` is for an integration smoke test, **not** the final 30-map protocol.

## Final 30-map experiment (pending)
Toàn must commit/record:
1. Exact generator version/config and 30 fixed map seeds (10 simple, 10 cluttered, 10 narrow/maze, all axis-aligned rectangular obstacles).
2. Same map inputs and start/goal for VG (Hiếu), FPP (Thư), one fixed GCS config, and PRM*.
3. Clear timing boundaries and fixed PRM* budget/seeds. No discarded timeouts/failures.
4. Raw and summary results with success, validity, path length, VG gap, times, n_regions when meaningful, machine/library/solver versions, git commit hash.
5. Exact one-command rerun procedure and output paths, **after it has been tested**.

Collision geometry: obstacle interiors forbidden, boundary contact allowed, per the original team policy. Exclude touching-obstacle/zero-width-slit cases from the shared 30-map benchmark unless the two code paths have been made semantically identical.

## Not part of the current report
Old E1/E2/E3/E4/E5/E6, profiling, ablation, secondary GCS/FPP-lite reproduction and historical cross-check outputs. Refer to `archive/` for provenance; these are not final evidence.
