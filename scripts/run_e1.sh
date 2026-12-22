#!/usr/bin/env bash
# Launch E1 on the official timing machine (W4-C5; G4 decision 1: this Mac, plugged in, idle).
#
#   scripts/run_e1.sh                 # start, or resume after an interruption
#   nohup scripts/run_e1.sh &         # detach from the terminal (or run inside tmux)
#
# Rows are appended (fsync'ed one by one) to the config's `out` (results/e1/runs.jsonl) by
# the runner itself; the runner's stdout copy of the rows is discarded so nothing is
# written twice. Progress lines and warnings (stderr) go to results/e1/run.log.
# Resume is the default: running this script again skips every run_id already final in
# results/e1/runs.jsonl and cuts a torn last line first.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1

CONFIG="${1:-experiments/configs/e1.yaml}"
OUT_DIR="results/e1"
LOG="$OUT_DIR/run.log"
PY=".venv/bin/python"

export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

if [ ! -x "$PY" ]; then
    echo "error: $PY not found (create the venv first)" >&2
    exit 1
fi

# Timing rule: plugged in. pmset exists on macOS only.
if command -v pmset >/dev/null 2>&1 && pmset -g batt 2>/dev/null | grep -q "Battery Power"; then
    echo "WARNING: running on battery power; E1 timings must be taken plugged in (G4 decision 1)." >&2
fi

# Reproducibility: reported rows must come from a clean tree at the frozen tag.
COMMIT="$(git rev-parse HEAD 2>/dev/null || echo unknown)"
if [ -n "$(git status --porcelain --untracked-files=no 2>/dev/null)" ]; then
    echo "WARNING: git working tree has uncommitted changes to tracked files; rows will carry git.dirty=true." >&2
fi
echo "commit: $COMMIT  ($(git describe --tags --always --dirty 2>/dev/null || echo 'no tag'))"

mkdir -p "$OUT_DIR"
echo "config: $CONFIG"
echo "rows:   $OUT_DIR/runs.jsonl (appended; resume skips finished run_ids)"
echo "log:    $LOG"
echo
echo "Monitor progress from another terminal:"
echo "  cd $ROOT && $PY scripts/progress.py"
echo "  tail -f $LOG"
echo "After an interruption (crash, kill, reboot): just run scripts/run_e1.sh again."
echo

{
    echo "=== $(date '+%Y-%m-%d %H:%M:%S') start E1 at commit $COMMIT ==="
} >>"$LOG"

# caffeinate: -d display, -i idle, -m disk, -s system sleep (on AC) are prevented while the runner lives.
caffeinate -dims "$PY" experiments/run.py "$CONFIG" >/dev/null 2>>"$LOG"
STATUS=$?

echo "=== $(date '+%Y-%m-%d %H:%M:%S') runner exited with status $STATUS ===" >>"$LOG"
echo "runner exited with status $STATUS (see $LOG); run scripts/run_e1.sh again to resume if incomplete."
exit "$STATUS"
