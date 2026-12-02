#!/usr/bin/env bash
# inj_follow.sh <tag> <queue-file> [keep_scenes=5]: per-run follower of an error-injection queue (run_queue_arena_par.sh, spec 2026-12-02).
# For every finished run q-<tag>-<suffix> with EXIT=0 and a planning_metrics.json: measured injection (analysis/inj_check.py ->
# <run dir>/inj_check.json), then delete roslog/ and ros_home/; raw.bag (which holds /frontend/tracks_raw and /frontend/tracks) is kept only
# for the first <keep_scenes> scenes of the queue (storage rule: per-episode records and metrics only). Failed runs keep everything.
# Triggered by the driver's "done <id> EXIT=<n>" lines in queue-<tag>.progress; ends after QUEUE_DONE. Log: $RUNS_DIR/inj_follow-<tag>.log
# Env DRIVER_WIN=<tmux target of the driver window>: killed when / has less than MIN_ROOT_GB (default 2) free.
set -uo pipefail
TAG=${1:?tag}; Q=${2:?queue file}; KEEP=${3:-5}
H=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd); CFG=${SCOT_ENV:-$H/scot.env}; . "$CFG"
RUNS=$RUNS_DIR; LOG=$RUNS/inj_follow-$TAG.log; A=$H/arena/scot/analysis
mapfile -t SUF < <(grep -v '^#' "$Q" | grep . | awk '{print $1}')
declare -A KEEPBAG; n=0; last=""
for s in "${SUF[@]}"; do sc=${s%-*}; [ "$sc" != "$last" ] && { n=$((n + 1)); last=$sc; }; [ $n -le "$KEEP" ] && KEEPBAG[$s]=1; done
declare -A DONE
log() { echo "[$(date +%T)] $*" | tee -a "$LOG"; }
handle() {   # handle <run id>
  local id=$1 R=$RUNS/$1 d rel
  d=$(ls -d "$R"/data/*/*/run_* 2>/dev/null | head -1)
  [ -n "$d" ] && [ -f "$d/planning_metrics.json" ] || { log "$id: no planning_metrics.json, KEEP everything"; return; }
  rel=${d#$R/}
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$R":/r -v "$A":/a:ro "$IMG" bash -c \
    "source /opt/ros/noetic/setup.bash; /opt/arena_venv/bin/python3 /a/inj_check.py /r/$rel /r/inj_check.json" > "$R/inj_check.log" 2>&1 \
    || { log "$id: inj_check failed (see inj_check.log), KEEP everything"; return; }
  rm -rf "$d/roslog" "$d/ros_home"
  local sfx=${id#q-$TAG-}; sfx=${sfx%-retry1}
  [ -n "${KEEPBAG[$sfx]:-}" ] || rm -f "$d/raw.bag"
  log "$id: inj_check ok, roslog removed$([ -n "${KEEPBAG[$sfx]:-}" ] && echo ', raw.bag kept' || echo ', raw.bag removed')"
}
log "start tag=$TAG queue=$Q keep_scenes=$KEEP (${#KEEPBAG[@]} runs keep raw.bag)"
P=$RUNS/queue-$TAG.progress
while true; do
  qdone=0; grep -q QUEUE_DONE "$P" 2>/dev/null && qdone=1
  while read -r id ec; do   # the driver's "done <id> EXIT=<n>" lines: the run and its inline metrics are finished
    [ -n "${DONE[$id]:-}" ] && continue
    if [ "$ec" = 0 ]; then handle "$id"; else log "$id: EXIT=$ec, KEEP everything"; fi
    DONE[$id]=1
  done < <(sed -n 's/.* done \(q-[^ ]*\) EXIT=\([0-9]*\).*/\1 \2/p' "$P" 2>/dev/null)
  [ $qdone = 1 ] && { log "FOLLOW_DONE"; break; }
  free=$(df --output=avail -BG / | tail -1 | tr -dc 0-9)   # containers write their layer to /; run_queue_arena_par.sh has no stop file
  if [ -n "$free" ] && [ "$free" -lt "${MIN_ROOT_GB:-2}" ] && [ -n "${DRIVER_WIN:-}" ]; then
    log "DISK_LOW: / has ${free}G free, killing the driver window $DRIVER_WIN (runs in flight finish; the follower keeps handling them)"
    tmux kill-window -t "$DRIVER_WIN" 2>/dev/null; DRIVER_WIN=""
  fi
  sleep 30
done
