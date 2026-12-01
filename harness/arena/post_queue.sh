#!/usr/bin/env bash
# Host-side metrics queue: runs the post-processing (process_run.sh = arena_metrics.py + stamping) of FINISHED Arena runs in their own container, pinned to
# the E-cores and niced, so that it does not occupy a simulation slot. Run it in its own tmux window of session `scot`.
#   post_queue.sh <tag> [--follow FILE]    follow FILE (default ~/SCOT/runs/queue-<tag>.post): one run id per line (a run that has ended, EXIT= in its
#                                          run.log); the line `DONE` ends the follower. run_queue_arena_par.sh POST=queue feeds this file.
#   post_queue.sh --once <run-id>...       process these runs now and exit (runs started with --no-process)
# Env: POST_CPUSET (cpu list; default = the host's E-cores = logical CPUs whose core has no SMT sibling, found with lscpu; empty/none = no pinning),
#      POST_NICE (default 10), FORCE=1 (recompute metrics that exist), SF / OVERLAY / SCRIPTS (as arena_launch.sh), LAUNCH, CHECK.
# Each post job is an arena_launch.sh `job` in the FOREGROUND (run dir ~/SCOT/runs/post-<run-id> with cmd.txt + run.log; no extra tmux window).
# After the metrics of a run: verdict (check_runs.py) in queue-<tag>.progress; a VALID run's tmux window (named after the run id) is killed
# (cmd.txt and run.log in the run dir are the permanent record), a failed one keeps its window.
set -uo pipefail
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$(dirname "$HERE")/scot.env}; if [ -f "$CFG" ]; then . "$CFG"; fi   # host paths (as arena_launch.sh)
RUNS=${RUNS_DIR:-$HOME/SCOT/runs}; SF=${SF:-$HOME/SCOT/simulation_framework}
LAUNCH=${LAUNCH:-$HERE/arena_launch.sh}; CHECK=${CHECK:-$SF/harness/docker/check_runs.py}
NICE=${POST_NICE:-10}
ecores() {   # logical CPUs of cores with exactly one hardware thread (hybrid CPUs: E-cores); empty when there is no such split
  lscpu -p=CPU,CORE 2>/dev/null | grep -v '^#' | awk -F, '{c[$2]++; core[$1]=$2} END{for (i in core) if (c[core[i]]==1) print i}' | sort -n | paste -sd, -
}
CS=${POST_CPUSET-$(ecores)}; [ "$CS" = none ] && CS=""
TAG=""; MODE=follow; IDS=()
if [ "${1:-}" = "--once" ]; then MODE=once; shift; IDS=("$@"); else TAG=${1:?tag or --once}; shift; fi
FOLLOW=$RUNS/queue-$TAG.post; [ "${1:-}" = "--follow" ] && FOLLOW=$2
P=$RUNS/queue-${TAG:-post-once}.progress
log() { echo "$(date -Is) [post] $*" >> "$P"; echo "[post_queue $(date +%T)] $*"; }
log "start mode=$MODE cpuset=${CS:-all} nice=$NICE list=${FOLLOW:-}"
FAILS=0
process() {
  local id=$1 n=0 rl=$RUNS/$1/run.log v
  until grep -aq '^EXIT=' "$rl" 2>/dev/null; do sleep 2; n=$((n + 1)); [ $n -gt 600 ] && { log "TIMEOUT waiting for $id to end"; FAILS=$((FAILS + 1)); return; }; done
  ls "$RUNS/$id"/data/*/*/run_*/raw.bag >/dev/null 2>&1 || { log "SKIP $id: no raw.bag"; FAILS=$((FAILS + 1)); return; }
  CPUSET=$CS SF_MODE=ro FG=1 FORCE=${FORCE:-0} "$LAUNCH" job "post-$id" nice -n "$NICE" bash /scripts/process_run.sh "/runs/$id" > /dev/null 2>&1
  v=$(python3 "$CHECK" "$RUNS/$id/data" 2>/dev/null | grep -a "VALID\|[a-z]" | tail -1 | awk '{print $NF}')
  log "metrics $id ${v:-no-metrics} (post-$id)"
  if [ "${v:-}" = VALID ]; then tmux kill-window -t "${TMUX_SESSION:-scot}:$id" 2>/dev/null; else FAILS=$((FAILS + 1)); fi
}
if [ "$MODE" = once ]; then
  for id in "${IDS[@]}"; do process "$id"; done
else
  seen=0
  while true; do
    total=$(wc -l < "$FOLLOW" 2>/dev/null || echo 0)
    if [ "$total" -gt "$seen" ]; then
      mapfile -t NEW < <(sed -n "$((seen + 1)),${total}p" "$FOLLOW"); seen=$total
      for id in "${NEW[@]}"; do [ "$id" = DONE ] && break 2; [ -n "$id" ] && process "$id"; done
    else sleep 3; fi
  done
fi
log "post_queue done (not valid / failed: $FAILS)"
echo "EXIT=$FAILS" >> "$RUNS/queue-${TAG:-post-once}.post.log"
exit 0
