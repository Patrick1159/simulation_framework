#!/usr/bin/env bash
# Metrics of finished Arena runs, INSIDE the scot-arena container (shared by arena_scot_run.sh inline and post_queue.sh).
#   process_run.sh <run-dir | /runs/<run-id>>...     run dir = the directory with raw.bag (<out-root>/<scene>/arena/run_<seed>)
# Runs arena_metrics.py with the arguments arena_scot_run.sh wrote to <run-dir>/metrics_args.txt (one process, one pass over the bag: csv/, the metrics, the run's
# records stamped into planning_metrics.json), and records `metrics_done` in phase_times.{tsv,json}.
# A run dir that already has planning_metrics.json is skipped (FORCE=1 recomputes; delete csv/ yourself for a fresh bag_to_csv).
# No ROS master is needed (bag_to_csv.py reads /tf into a tf2 buffer without the debug service).
# Per-episode extras (extras/), beside the metrics (as soon as csv/ is written), into <run-dir>/extras/: coverage.json (batch/coverage.py).
#   EXTRAS=auto (default): on when the run's scene is a scenes/fb scene; EXTRAS=1 on for every run; EXTRAS=0 off. A failed step leaves its file missing
#   (WARNING, exit status 1); an existing output is skipped unless FORCE=1. It needs csv/, so it runs before CLEAN_RUN deletes the run's files.
#   arena_launch.sh does not forward env into the container: only the default applies there.
set -uo pipefail
[[ ":${CMAKE_PREFIX_PATH:-}:" == *:/scot_ws/devel:* ]] || { source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash; }   # (inline, arena_scot_run.sh has sourced them)
export PYTHONUNBUFFERED=1; PY=/opt/arena_venv/bin/python3; SD=/scripts
log() { printf '[process_run %s] %s\n' "$(date +%T)" "$*" >&2; }
[[ $# -ge 1 ]] || { echo "usage: process_run.sh <run-dir | /runs/<run-id>>..." >&2; exit 2; }
DIRS=()
for a in "$@"; do
  if [[ -f "$a/raw.bag" ]]; then DIRS+=("$a")
  else for d in "$a"/data/*/*/run_*; do [[ -f "$d/raw.bag" ]] && DIRS+=("$d"); done; fi
done
[[ ${#DIRS[@]} -gt 0 ]] || { echo "no run dir with raw.bag under: $*" >&2; exit 2; }
# study maps scot_m1..m4: arena_metrics.py loads the map through map_check.load (worlds/<map>/map); a metrics container that never ran arena_scot_run.sh needs the links too
SCRIPTS=$SD bash $SD/install_worlds.sh >&2 || log "WARNING: install_worlds.sh failed"
# ---- extras (a per-run temp dir holds the intermediate files)
SCOT_PY=${SCOT_PY:-/opt/conda/envs/scot/bin/python}; EXTRAS=${EXTRAS:-auto}
extras_wanted() {   # extras_wanted <run-dir>
  case "$EXTRAS" in 1) return 0;; 0) return 1;; esac
  grep -q -- '--scene /scripts/scenes/fb/' "$1/metrics_args.txt" 2>/dev/null
}
run_extras() {      # run_extras <run-dir>; returns 1 when the output is missing
  local R=$1 E=$1/extras rc=0
  mkdir -p "$E"
  log "extras $R"
  if [[ ! -s $E/coverage.json || "${FORCE:-0}" == 1 ]]; then
    $SCOT_PY $SD/batch/coverage.py "$R" "$E/coverage.json" >> "$E/extras.log" 2>&1 || log "WARNING: coverage.py failed ($R)"
  fi
  [[ -s $E/coverage.json ]] || { log "WARNING: extras/coverage.json missing ($R), keep the bag"; rc=1; }
  if [[ $rc == 0 ]]; then rm -f "$E/INCOMPLETE"; else echo "an expected extras output is missing (extras.log)" > "$E/INCOMPLETE"; fi   # read by clean_run (run_queue_arena_par.sh): keep the bag
  return $rc
}
RC=0
for R in "${DIRS[@]}"; do
  [[ -f "$R/metrics_args.txt" ]] || { log "SKIP $R: no metrics_args.txt"; RC=1; continue; }
  if [[ -f "$R/planning_metrics.json" && "${FORCE:-0}" != 1 ]]; then
    log "SKIP $R: planning_metrics.json exists"
    extras_wanted "$R" && { run_extras "$R" || RC=1; }   # a run whose metrics exist still gets its missing extras
    continue
  fi
  log "metrics $R"
  eval "$PY $SD/arena_metrics.py $(cat "$R/metrics_args.txt")" 2>&1 | tee "$R/metrics.log" &
  M=$!
  if extras_wanted "$R"; then   # the extras read csv/, which the metrics process writes first (meta.json is its last file there): they run beside the metrics.
    until [[ -s "$R/csv/meta.json" ]] || ! kill -0 $M 2>/dev/null; do sleep 0.02; done
    [[ -s "$R/csv/meta.json" ]] && { run_extras "$R" || RC=1; echo "extras_done $(date +%s.%N)" >> "$R/phase_times.tsv"; }
  fi
  wait
  [[ -f "$R/planning_metrics.json" ]] || RC=1
  echo "metrics_done $(date +%s.%N)" >> "$R/phase_times.tsv"
  awk 'BEGIN{printf "{"} {printf "%s\"%s\": %s", (NR>1?", ":""), $1, $2} END{print "}"}' "$R/phase_times.tsv" > "$R/phase_times.json"
done
exit $RC
