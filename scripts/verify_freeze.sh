#!/usr/bin/env bash
# Checks to run before tagging an E1 freeze: full tests, milestone table, Drake cross-check, E1 dry-run,
# then regenerate numbers.tex. Usage: ./scripts/verify_freeze.sh
set -euo pipefail
cd "$(dirname "$0")/.."
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=.venv/bin/python
echo "== tests";            $PY -m pytest -q | tail -1
echo "== milestone";        rm -f results/milestone_w3/runs.jsonl
$PY experiments/run.py experiments/configs/milestone_w3.yaml > /dev/null 2> results/milestone_w3/run.log; tail -1 results/milestone_w3/run.log
$PY analysis/tables.py milestone results/milestone_w3/runs.jsonl --out results/milestone_w3.md
echo "== drake cross-check"
if $PY -c "import pydrake" 2>/dev/null; then $PY -m gcsplan.crosscheck.gcs_drake --out crosscheck/gcs_table.csv | tail -3; else echo "pydrake not installed, skipped"; fi
echo "== e1 dry-run";       $PY experiments/run.py experiments/configs/e1.yaml --dry-run | tail -3
echo "== numbers.tex";      $PY analysis/numbers_tex.py --out report/tables/numbers.tex
