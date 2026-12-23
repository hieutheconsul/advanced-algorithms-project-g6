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
python -m experiments.run_single --map instances/M01_simple.json --method gcs --seed 42
python -m experiments.benchmark_visibility
python -m experiments.reproduce_fpp
```

The common YAML runner remains `python experiments/run.py CONFIG.yaml`. Current `experiments/configs/smoke.yaml` is for an integration smoke test, **not** the final 30-map protocol.

## Final 30-map experiment
All four methods run on the same 30 maps (`instances/benchmark30/`) with `experiments/configs/benchmark30.yaml`: 2,700 runs, about 40 minutes on an Apple M5 Max. Failures and timeouts are recorded, never dropped.

```bash
# 1. Run the benchmark. It resumes if interrupted. Do not edit code while it runs.
python experiments/run.py experiments/configs/benchmark30.yaml > /dev/null
python scripts/progress.py experiments/configs/benchmark30.yaml      # progress, from a second terminal

# 2. Build the summary files and the tables of report section 9
python -m analysis.benchmark30_report

# 3. Rebuild every GCS and PRM* path and validate it with src/geometry.py
python -m experiments.qa_gcs_prm_benchmark30
```

The finished results are already in `results/benchmark30/`, so steps 2 and 3 also work without step 1. To run the benchmark again from scratch, first move `results/benchmark30/runs.jsonl` away if it exists; otherwise finished runs are skipped. `python -m analysis.benchmark30_report --check` verifies that the committed files match the raw data.

| File in `results/benchmark30/` | Content |
|---|---|
| `runs.jsonl.gz` | Raw log: one line per run with status, length, times, seed, parameters, versions and commit |
| `per_map.csv`, `summary.csv` | Results per map and per group |
| `path_qa.csv` | Path validation for GCS and PRM* |
| `env.json` | Machine and library versions |

- **Timing:** offline is map preprocessing and online is the query. For VG and PRM*, the offline part already includes start and goal, so compare **total** times.
- **PRM* budget:** the benchmark gives PRM* 1.0 s per run (about 10,000 samples). `run_single` uses 2,000 samples instead, so its path length differs slightly.
- **Repeatability:** VG, FPP and GCS paths are the same on every rerun with the same library versions. PRM* lengths can change slightly, because the number of samples reached in 1.0 s depends on the machine.

Collision geometry: obstacle interiors forbidden, boundary contact allowed, per the original team policy. Exclude touching-obstacle/zero-width-slit cases from the shared 30-map benchmark unless the two code paths have been made semantically identical.

## Not part of the current report
Old E1/E2/E3/E4/E5/E6, profiling, ablation, secondary GCS/FPP-lite reproduction and historical cross-check outputs. Refer to `archive/` for provenance; these are not final evidence.
