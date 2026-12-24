#!/usr/bin/env bash
# Run E4 (ablations: PRM* connection rule, VG pruning) and E5 (exact GCS) on the 270 maps of E1.
#
#   scripts/run_e4_e5.sh            # start, or continue after an interruption (about 5.5 h)
#   scripts/run_e4_e5.sh status     # progress; safe to use while the run is active
#
# Everything is written to results/e4e5_run/ (git-ignored), so the git tree stays clean.
# Interrupted (Ctrl-C, crash, reboot)? Run the same command again: finished runs are skipped.
#
# Environment: OUT=<dir> changes the output folder; ALLOW_DIRTY=1 accepts uncommitted changes.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
OUT="${OUT:-results/e4e5_run}"
PY=".venv/bin/python"
CFG="experiments/configs"
LOG="$OUT/run.log"
PIDFILE="$OUT/run.pid"
STEPS="e4_vg e5_micp e4_prm"     # shortest first
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

[ -x "$PY" ] || { echo "error: $PY not found" >&2; exit 1; }

running() { [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; }

case "${1:-run}" in
    run) ;;
    status)
        if running; then echo "state: RUNNING (pid $(cat "$PIDFILE"))"; else echo "state: not running"; fi
        for s in $STEPS; do
            echo; echo "--- $s"
            "$PY" scripts/progress.py "$CFG/$s.yaml" --out "$OUT/$s.jsonl"
        done
        [ -f "$LOG" ] && { echo; grep '^===' "$LOG" | tail -4; }
        exit 0 ;;
    *) echo "usage: $0 [status]" >&2; exit 2 ;;
esac

if running; then echo "error: already running (pid $(cat "$PIDFILE"))" >&2; exit 1; fi
if [ -n "$(git status --porcelain)" ] && [ "${ALLOW_DIRTY:-0}" != 1 ]; then
    echo "error: the git tree has uncommitted changes; commit them first:" >&2
    git status --short >&2
    exit 1
fi
if command -v pmset >/dev/null 2>&1 && pmset -g batt | grep -q "Battery Power"; then
    echo "error: plug in the charger first (timings on battery are not reliable)" >&2
    exit 1
fi

mkdir -p "$OUT"
echo $$ >"$PIDFILE"
trap 'rm -f "$PIDFILE"' EXIT
trap 'say "INTERRUPTED; run the same command again to continue"; exit 130' INT TERM HUP

say() { echo "=== $(date '+%Y-%m-%d %H:%M:%S') $*" | tee -a "$LOG"; }
FAILED=""

say "start E4+E5 at commit $(git rev-parse --short HEAD), load $(uptime | sed 's/.*averages*: //')"
echo "Progress, from another terminal:  scripts/run_e4_e5.sh status"

for s in $STEPS; do
    t0=$SECONDS
    say "start $s"
    if caffeinate -dims "$PY" experiments/run.py "$CFG/$s.yaml" --out "$OUT/$s.jsonl" \
        --env-out "$OUT/env_$s.json" >/dev/null 2>>"$LOG"; then
        say "done  $s ($(( (SECONDS - t0) / 60 )) min $(( (SECONDS - t0) % 60 )) s)"
    else
        say "FAILED $s"; FAILED="$FAILED $s"
    fi
done

if [ -n "$FAILED" ]; then
    say "FINISHED WITH FAILURES:$FAILED (see $LOG; run the same command again to retry)"
    exit 1
fi
say "ALL DONE. Results: $OUT/"
