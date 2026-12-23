#!/usr/bin/env bash
# Run E2 (scaling) and E3 (profiling) for VG, GCS and PRM* on this Mac, one step after another.
#
#   scripts/run_e2_e3.sh            # start, or continue after an interruption (about 2.5 h)
#   scripts/run_e2_e3.sh status     # progress; safe to use while the run is active
#
# Everything is written to results/e2e3_run/ (git-ignored). Older results in results/e2,
# results/e3 and report/figures are not touched, and the git tree stays clean, so that no
# row is marked git.dirty=true.
# Interrupted (Ctrl-C, crash, reboot)? Run the same command again: finished runs are skipped.
#
# Environment: OUT=<dir> changes the output folder; ALLOW_DIRTY=1 accepts uncommitted changes.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT" || exit 1
OUT="${OUT:-results/e2e3_run}"
PY=".venv/bin/python"
CFG="experiments/configs"
LOG="$OUT/run.log"
PIDFILE="$OUT/run.pid"
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

[ -x "$PY" ] || { echo "error: $PY not found" >&2; exit 1; }

running() { [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; }

case "${1:-run}" in
    run) ;;
    status)
        if running; then echo "state: RUNNING (pid $(cat "$PIDFILE"))"; else echo "state: not running"; fi
        for m in prm gcs vg; do
            echo; echo "--- E2 $m"
            "$PY" scripts/progress.py "$CFG/e2_$m.yaml" --out "$OUT/$m.jsonl"
        done
        echo; echo "--- E3"
        for m in gcs prm vg; do
            if [ -f "$OUT/${m}_profile.json" ]; then echo "$m: done"; else echo "$m: not done"; fi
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

# step <name> <command...> : run, log, remember failures, go on with the next step
step() {
    local name=$1 t0=$SECONDS rc; shift
    say "start $name"
    caffeinate -dims "$@" >/dev/null 2>>"$LOG"; rc=$?
    if [ $rc -eq 0 ]; then
        say "done  $name ($(( (SECONDS - t0) / 60 )) min $(( (SECONDS - t0) % 60 )) s)"
    else
        say "FAILED $name (exit $rc)"; FAILED="$FAILED $name"
    fi
    return $rc
}

e2() {  # e2 <vg|gcs|prm>
    step "E2-$1" "$PY" experiments/run.py "$CFG/e2_$1.yaml" --out "$OUT/$1.jsonl" --env-out "$OUT/env_$1.json"
}

e3() {  # e3 <name> <args...> : skipped when its result exists; the final name appears only on success
    local m=$1; shift
    [ -f "$OUT/${m}_profile.json" ] && { say "skip  E3-$m (already done)"; return 0; }
    step "E3-$m" "$PY" "analysis/profile_$m.py" --out "$OUT/${m}_profile.partial.json" "$@" \
        && mv "$OUT/${m}_profile.partial.json" "$OUT/${m}_profile.json"
}

say "start E2+E3 at commit $(git rev-parse --short HEAD), load $(uptime | sed 's/.*averages*: //')"
echo "Progress, from another terminal:  scripts/run_e2_e3.sh status"

# Timed work first, shortest first; figures last, so nothing else runs between timings.
e2 prm
e2 gcs
e2 vg
e3 gcs --no-plot
e3 prm
e3 vg --e2 "$OUT/vg.jsonl" --fig "$OUT/e3_vg.pdf"

step fig-E2-prm "$PY" analysis/plots.py e2_prm "$OUT/prm.jsonl" --out "$OUT/e2_prm_loglog.pdf" --fits-out "$OUT/prm_fits.json"
step fig-E2-gcs "$PY" analysis/fig_gcs.py "$OUT/gcs.jsonl" --out "$OUT/e2_gcs_loglog.pdf" --slopes-out "$OUT/gcs_slopes.json"
step fig-E2-vg "$PY" analysis/fig_vg.py "$OUT/vg.jsonl" --out "$OUT/e2_vg_loglog.pdf" --slopes-out "$OUT/vg_slopes.json"
step fig-E3-gcs "$PY" analysis/profile_gcs.py --plot-only --out "$OUT/gcs_profile.json" --fig "$OUT/e3_gcs.pdf"
step fig-E3-prm "$PY" analysis/plots.py e3_prm "$OUT/prm_profile.json" --out "$OUT/e3_prm.pdf"

if [ -n "$FAILED" ]; then
    say "FINISHED WITH FAILURES:$FAILED (see $LOG; run the same command again to retry)"
    exit 1
fi
say "ALL DONE. Results and figures: $OUT/"
