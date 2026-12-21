#!/usr/bin/env bash
# Re-run every Week 5 timing experiment (E2 scaling, E3 profiles, paper-reproduction scaling)
# on an IDLE machine, one after another, then regenerate all figures and tables.
#
# Usage:  ./scripts/run_week5_timing.sh            # all steps (several hours; see docs/REPRODUCE.md)
#         ./scripts/run_week5_timing.sh vg gcs     # only some steps: vg gcs prm repro
#
# Old dev results are moved to results/<dir>/dev_<timestamp>/ first, because the runner's resume
# would otherwise skip run_ids that already exist.
set -euo pipefail
cd "$(dirname "$0")/.."
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=.venv/bin/python
STAMP=$(date +%Y%m%d_%H%M%S)
STEPS=${*:-"vg gcs prm repro"}

if pmset -g batt 2>/dev/null | grep -q "Battery Power"; then
  echo "WARNING: running on battery; plug in for stable timings." >&2
fi
if ! git diff --quiet HEAD -- src experiments analysis; then
  echo "WARNING: uncommitted changes in src/experiments/analysis; results will be marked dirty." >&2
fi
echo "commit $(git rev-parse --short HEAD) — steps: $STEPS"

archive() {  # archive <jsonl> : move an existing results file aside
  local f=$1
  if [ -f "$f" ]; then
    local d; d="$(dirname "$f")/dev_$STAMP"; mkdir -p "$d"; mv "$f" "$d/"
    echo "archived $f -> $d/"
  fi
}
run() { echo; echo "== $*"; caffeinate -dims "$@"; }

for step in $STEPS; do
  case $step in
    vg)
      archive results/e2/vg.jsonl
      run $PY experiments/run.py experiments/configs/e2_vg.yaml > /dev/null
      run $PY analysis/fig_vg.py
      run $PY analysis/profile_vg.py ;;
    gcs)
      archive results/e2/gcs.jsonl
      run $PY experiments/run.py experiments/configs/e2_gcs.yaml > /dev/null
      run $PY analysis/fig_gcs.py
      run $PY analysis/profile_gcs.py ;;
    prm)
      archive results/e2/prm.jsonl
      run $PY experiments/run.py experiments/configs/e2_prm.yaml > /dev/null
      run $PY analysis/plots.py e2_prm results/e2/prm.jsonl
      run $PY analysis/profile_prm.py
      run $PY analysis/plots.py e3_prm results/e3/prm_profile.json ;;
    repro)
      archive results/repro/scaling.jsonl
      run $PY analysis/repro.py run experiments/configs/repro_scaling.yaml
      run $PY analysis/repro.py table
      run $PY analysis/repro.py figure ;;
    *) echo "unknown step: $step (use vg gcs prm repro)" >&2; exit 2 ;;
  esac
done
run $PY analysis/numbers_tex.py --out report/tables/numbers.tex  # numbers quoted in the report text
echo; echo "done. Figures in report/figures/, slopes in results/e2/*_slopes.json / prm_fits.json"
