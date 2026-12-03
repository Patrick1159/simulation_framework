#!/usr/bin/env bash
# Host-side parallel driver for the Arena harness (omen / any host with scot-arena:noetic). Run it in its own tmux window of session `scot`.
#   run_queue_arena_par.sh <tag> <queue-file>              # validation / preliminary multi-seed, multi-scene runs: default SLOTS=3 RENDER=gpu
#   FORMAL=1 run_queue_arena_par.sh <tag> <queue-file>     # formal (paper) results: forces SLOTS=1, default RENDER=cpu (xvfb/llvmpipe)
#   SLOTS=n / RENDER=cpu|gpu                               # explicit overrides win (SLOTS is still forced to 1 by FORMAL=1)
#   RENDER=gpu = Gazebo cameras on the host GPU via host X :1; if :1 is unavailable arena_launch.sh falls back to cpu and records it in render.txt (see README)
#   VIDEOS=1               record overview + robot mp4 (the queue lines' own `--videos`). Default (2026-11-25): `--videos` is removed from every queue line, batch runs do not record.
#   SLOT_CPUSETS="0-3;4-7"  pin slot k's container to the k-th cpu list (default: no pinning, see below)
#   POST=queue              metrics out of the slot: runs get --no-process, finished run ids are appended to queue-<tag>.post and post_queue.sh (own tmux
#                           window post-<tag>, E-cores, nice 10) computes the metrics in a separate container; the summary waits for it. Default: inline (as before).
#   CLEAN_RUN=1             per-run storage rule (needs POST=inline): when a run has ended with EXIT=0 and a planning_metrics.json, delete its roslog/ and
#                           ros_home/, and its raw.bag unless the run belongs to the first KEEP_BAG_SCENES (default 0) scenes of the queue (scene = run suffix
#                           without its last `-token`; all runs of a kept scene keep their bag). A run with inject.json (--inject) first gets inj_check.json
#                           (analysis/inj_check.py, from the bag, in a job container). Failed runs keep everything. Every action is logged to the queue
#                           progress file (`clean <id> ...`). The metrics and csv/ stay. MIN_ROOT_GB=<n> (default 0 = off): stop launching when / has less than n GB.
# Queue file: one run per line, `<run-suffix> <arena_scot_run.sh args...>` ('#' comments), e.g.
#   gt-s3  --frontend gt --scene /scripts/scenes/fb/base-M2I10boxlowS1/study1_M2_I10box_low_S1_s3.yaml --map scot_m2_rackhall --floor-z 0.0 --duration 29.95 --seed 3 --start-mode progress --vref 1.2 --lighting lit
# Run id = q-<tag>-<suffix>; every run is launched by arena_launch.sh scot (one container, one tmux window, own run dir, cmd.txt + run.log).
#
# Isolation (checked 2026-11-07): each container has its own network namespace (own ROS master 11311, Gazebo master 11345, pedsim, tf), own /tmp
#   (xvfb-run -a picks :99 inside the container), own ~/.gazebo, own ROS_LOG_DIR (= run dir). The only shared files are on the mounts:
#   /ws scenarios dir  -> the scenario json name carries the container hostname (arena_scot_run.sh; before: only scene+seed+PID, and PID 1.. is
#                         the same in every container, so equal scene+seed collided),
#   /ws worlds         -> make_world_variant.py creates `scot_<world>__<preset>` atomically + idempotently,
#   task_generator.yaml is NOT patched (the scenario is chosen through dynamic_reconfigure),  /scot_ws, SF tree: read only.
# All runs of one queue use the SAME solver (it lives in the shared tree): never switch planners / check out a snapshot while a queue runs.
#
# Policy (user, 2026-11-06, SCOT_re/CLAUDE.md): parallel containers = validation and preliminary results; formal results one at a time (FORMAL=1).
#   N-up is NOT equivalent to 1-up by default (omen 3-up: MPC solve 45 -> 56-86 ms); numbers from different SLOTS / RENDER are never mixed.
#   Every run dir gets slots.txt (SLOTS, render, concurrent count at start / end / mean, host load); a run that overlapped fewer jobs than SLOTS
#   (queue tail) says so there (conc_mean < slots).
# Start-up retry (retry_rule.sh): a run that ended with EXIT!=0 BEFORE GO and whose run.log has `FATAL: scene spawn failed` or a ROS service transport
#   error is repeated ONCE under the run id <id>-retry1 (new run dir; the old one stays as the record, `retried_as` / `retry_of` files + queue log). Never after GO.
# Windows: a finished VALID run's window is killed; a retried run's window too (reason in the queue log); other failures keep their window until
#   somebody has diagnosed them.
# Outputs: $RUNS_DIR/queue-<tag>.{progress,queue,summary}   (never reused)
set -uo pipefail
TAG=${1:?tag}; Q=${2:?queue file}; SLOTS=${SLOTS:-3}; [ "${FORMAL:-0}" = 1 ] && SLOTS=1
RENDER=${RENDER:-$([ "${FORMAL:-0}" = 1 ] && echo cpu || echo gpu)}; export RENDER   # requested; the effective one per run is in <run>/render.txt
STAGGER=${STAGGER:-20}   # [s] between launches (Gazebo + model loading peaks)
# SLOT_CPUSETS="<cpus slot 0>;<cpus slot 1>;..." (env, optional): pin slot k's container to that cpu list (docker --cpuset-cpus, via CPUSET of
#   arena_launch.sh); each run keeps its slot until it ends. Unset = no pinning (default, as before). omen (i7-14650HX): P-core threads 0-15, E-cores 16-23.
IFS=';' read -r -a CPUSETS <<< "${SLOT_CPUSETS:-}"
[ -n "${SLOT_CPUSETS:-}" ] && [ "${#CPUSETS[@]}" -lt "$SLOTS" ] && { echo "SLOT_CPUSETS has ${#CPUSETS[@]} sets < SLOTS=$SLOTS" >&2; exit 2; }
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
. "$HERE/retry_rule.sh"; SPAWN_FAIL=0; RETRIES=0
# host paths: harness/scot.env or SCOT_ENV (as arena_launch.sh), required
CFG=${SCOT_ENV:-$(dirname "$HERE")/scot.env}; [ -f "$CFG" ] || { echo "missing $CFG: copy harness/scot.env.example to harness/scot.env and edit (or set SCOT_ENV)" >&2; exit 2; }
. "$CFG"
RUNS=${RUNS_DIR:?RUNS_DIR (scot.env)}; SF=${SF:?SF (scot.env)}; TS=${TMUX_SESSION:?TMUX_SESSION (scot.env)}
LAUNCH=${LAUNCH:-$HERE/arena_launch.sh}; CHECK=${CHECK:-$SF/harness/docker/check_runs.py}
MODE=$([ "$SLOTS" = 1 ] && echo formal-eligible || echo preliminary)
P=$RUNS/queue-$TAG.progress
CLEAN_RUN=${CLEAN_RUN:-0}; KEEP_BAG_SCENES=${KEEP_BAG_SCENES:-0}; MIN_ROOT_GB=${MIN_ROOT_GB:-0}
[ "$CLEAN_RUN" = 0 ] || [ "$CLEAN_RUN" = 1 ] || { echo "CLEAN_RUN must be 0|1" >&2; exit 2; }
POST=${POST:-inline}; POSTLIST=$RUNS/queue-$TAG.post; POSTLOG=$RUNS/queue-$TAG.post.log
[ "$POST" = inline ] || [ "$POST" = queue ] || { echo "POST must be inline|queue" >&2; exit 2; }
[ "$CLEAN_RUN" = 1 ] && [ "$POST" = queue ] && { echo "CLEAN_RUN=1 needs POST=inline (the cleanup follows the run's own metrics)" >&2; exit 2; }
[ -e "$P" ] && { echo "queue $TAG already exists ($P); pick a new tag" >&2; exit 1; }
cp "$Q" "$RUNS/queue-$TAG.queue"
log() { echo "$(date -Is) $*" >> "$P"; echo "[queue $(date +%T)] $*"; }
log "start tag=$TAG slots=$SLOTS post=$POST slot_cpusets=${SLOT_CPUSETS:-none} mode=$MODE render=$RENDER host=$(hostname) planner=$(cat $SF/.planner_config 2>/dev/null || echo unknown) sf=$(git -C $SF rev-parse --short HEAD 2>/dev/null)"
[ "$MODE" = preliminary ] && log "NOTE preliminary: parallel runs are not equivalent to 1-up; do not mix with formal numbers"

if [ "$POST" = queue ]; then   # the metrics follower in its own tmux window
  : > "$POSTLIST"; rm -f "$POSTLOG"
  tmux has-session -t "$TS" 2>/dev/null || tmux new-session -d -s "$TS" -n idle
  PW=$(tmux new-window -d -P -F '#{window_id}' -t "$TS:" -n "post-$TAG"); tmux set-option -t "$PW" remain-on-exit on
  # the new tmux window does not inherit this shell's env: pass the tree/overlay/scripts overrides explicitly (else post_queue.sh uses the main tree)
  PENV=""; for v in SCOT_ENV SF OVERLAY POST_CPUSET POST_NICE TMUX_SESSION; do [ -n "${!v:-}" ] && PENV="$PENV $v=$(printf '%q' "${!v}")"; done
  tmux send-keys -t "$PW" "$PENV bash $HERE/post_queue.sh $TAG --follow $POSTLIST" C-m
  log "metrics follower started (window $PW, list $POSTLIST)"
fi
declare -A WIN SUF ARGS ATT SUM_CONC N_TICK SLOT_OF
running=()
n_conc() { echo "${#running[@]}"; }
finished() { grep -aq "^EXIT=" "$RUNS/$1/run.log" 2>/dev/null; }

launch_job() {   # suffix args attempt  -> 0 when launched
  local suffix=$1 args=$2 att=$3 R out k=0 used r cs=""
  R=q-$TAG-$suffix; [ "$att" -gt 1 ] && R=$R-retry$((att - 1))
  [ "$POST" = queue ] && [[ " $args " != *" --no-process "* ]] && args="$args --no-process"
  [ "${VIDEOS:-0}" = 1 ] || args=${args// --videos/}   # (2026-11-25) batch runs do not record: the pilot queue files carry `--videos` on every line, it is dropped unless VIDEOS=1 is set for the queue
  if [ -n "${SLOT_CPUSETS:-}" ]; then   # lowest slot index not held by a running job
    for ((k = 0; k < SLOTS; k++)); do used=0; for r in "${running[@]}"; do [ "${SLOT_OF[$r]:-}" = "$k" ] && used=1; done; [ $used = 0 ] && break; done
    cs=${CPUSETS[$k]}
  fi
  if out=$(CPUSET="$cs" "$LAUNCH" scot "$R" $args 2>&1 </dev/null); then
    SLOT_OF[$R]=$k
    WIN[$R]=$(sed -n 's/.*(window \(@[0-9]*\)).*/\1/p' <<< "$out"); SUF[$R]=$suffix; ARGS[$R]=$args; ATT[$R]=$att
    SUM_CONC[$R]=0; N_TICK[$R]=0
    running+=("$R")
    { echo "slots=$SLOTS"; echo "mode=$MODE"; sed -n "s/^render=/render=/p;s/^fallback_reason=/render_fallback_reason=/p" "$RUNS/$R/render.txt" 2>/dev/null; echo "queue=$TAG"; echo "attempt=$att"; } > "$RUNS/$R/slots.txt"
    log "launched $R (window ${WIN[$R]}, conc=${#running[@]}/$SLOTS${out:+, }$(grep -o 'STALE_OVERLAY' <<< "$out" | head -1))"
    return 0
  fi
  log "LAUNCH_FAIL $R: $(tr '\n' ' ' <<< "$out" | cut -c1-200)"; return 1
}
tick() {   # sample the concurrency of every running job (called every poll); conc_mean < slots = the job overlapped fewer jobs than SLOTS (queue tail)
  local r c=${#running[@]}
  for r in "${running[@]}"; do
    finished "$r" && continue
    SUM_CONC[$r]=$(( ${SUM_CONC[$r]} + c )); N_TICK[$r]=$(( ${N_TICK[$r]} + 1 ))
  done
}
# CLEAN_RUN=1: the storage rule for one finished run (header). inj_check.py runs inside a job container (own run dir inj-<id>, cmd.txt + run.log) from the bag.
KEEPBAG=()
clean_run() {   # clean_run <run id> <suffix>
  local id=$1 sfx=${2%-retry1} R=$RUNS/$1 d rel
  d=$(ls -d "$R"/data/*/*/run_* 2>/dev/null | head -1)
  { [ -n "$d" ] && [ -f "$d/planning_metrics.json" ]; } || { log "clean $id: no planning_metrics.json, KEEP everything"; return; }
  [ -f "$d/extras/INCOMPLETE" ] && { log "clean $id: extras incomplete (extras/INCOMPLETE), KEEP everything"; return; }
  rel=${d#$RUNS/}
  if [ -f "$d/inject.json" ]; then
    FG=1 "$LAUNCH" job "inj-$id" "source /opt/ros/noetic/setup.bash; /opt/arena_venv/bin/python3 /scripts/analysis/inj_check.py /runs/$rel /runs/$id/inj_check.json" >/dev/null 2>&1 \
      || { log "clean $id: inj_check failed (see $RUNS/inj-$id/run.log), KEEP everything"; return; }
  fi
  rm -rf "$d/roslog" "$d/ros_home"
  if [ -n "${KEEPSCENE[${sfx%-*}]:-}" ]; then log "clean $id: roslog removed, raw.bag kept"; else rm -f "$d/raw.bag"; log "clean $id: roslog and raw.bag removed"; fi
}
retryable() { retry_rule "$RUNS/$1/run.log" "$2"; }   # the rule itself: retry_rule.sh (shared with batch/mini_batch.sh)
reap() {
  local keep=() r ec v c l n retry=()
  for r in "${running[@]}"; do
    if finished "$r"; then
      n=${N_TICK[$r]:-0}; [ "$n" -eq 0 ] && n=1
      echo "conc_mean=$(awk -v s="${SUM_CONC[$r]}" -v n="$n" 'BEGIN{printf "%.2f", s/n}')" >> "$RUNS/$r/slots.txt"
      ec=$(grep -a "^EXIT=" "$RUNS/$r/run.log" | tail -1 | cut -d= -f2)
      [ "$ec" != 0 ] && spawn_failed "$RUNS/$r/run.log" && SPAWN_FAIL=$((SPAWN_FAIL + 1))
      if [ "${ATT[$r]}" = 1 ] && retryable "$r" "$ec"; then
        RETRIES=$((RETRIES + 1))
        log "STARTUP_FAIL $r EXIT=$ec (before GO): $(grep -a 'FATAL\|EXIT_REASON' "$RUNS/$r/run.log" | tail -1 | cut -c1-120); retrying once as ${r}-retry1"
        echo "${r}-retry1" > "$RUNS/$r/retried_as"; retry+=("$r")
        tmux kill-window -t "${WIN[$r]}" 2>/dev/null
        continue
      fi
      if [ "$POST" = queue ]; then   # metrics are computed by post_queue.sh, which also kills the window of a VALID run
        [ "$ec" = 0 ] && echo "$r" >> "$POSTLIST"
        log "done $r EXIT=$ec metrics-queued conc_mean=$(sed -n 's/^conc_mean=//p' "$RUNS/$r/slots.txt") attempt=${ATT[$r]}"
        continue
      fi
      v=$(python3 "$CHECK" "$RUNS/$r/data" 2>/dev/null | grep -a "VALID\|[a-z]" | tail -1 | awk '{print $NF}')
      log "done $r EXIT=$ec ${v:-no-metrics} conc_mean=$(sed -n 's/^conc_mean=//p' "$RUNS/$r/slots.txt") attempt=${ATT[$r]}"
      [ "$CLEAN_RUN" = 1 ] && [ "$ec" = 0 ] && clean_run "$r" "${SUF[$r]}"
      [ "${v:-}" = "VALID" ] && tmux kill-window -t "${WIN[$r]}" 2>/dev/null
    else
      keep+=("$r")
    fi
  done
  running=("${keep[@]}")
  for r in "${retry[@]}"; do
    launch_job "${SUF[$r]}" "${ARGS[$r]}" 2 && echo "$r" > "$RUNS/${r}-retry1/retry_of" || log "RETRY_LAUNCH_FAIL $r"
  done
}
declare -A KEEPSCENE; _n=0; _last=""
while read -r _s _rest; do [ -z "${_s:-}" ] && continue; [[ $_s == \#* ]] && continue; _sc=${_s%-*}; [ "$_sc" != "$_last" ] && { _n=$((_n + 1)); _last=$_sc; }; [ $_n -le "$KEEP_BAG_SCENES" ] && KEEPSCENE[$_sc]=1; done < "$Q"
trap 'log "INTERRUPTED (driver only; running containers/windows are left alone): ${running[*]:-none}"; exit 130' INT TERM

while read -r suffix args; do
  [ -z "${suffix:-}" ] && continue; [[ $suffix == \#* ]] && continue
  while [ "${#running[@]}" -ge "$SLOTS" ]; do sleep 5; tick; reap; done
  if [ "$MIN_ROOT_GB" -gt 0 ] && [ "$(df --output=avail -BG / | tail -1 | tr -dc 0-9)" -lt "$MIN_ROOT_GB" ]; then log "DISK_LOW: / has less than ${MIN_ROOT_GB} GB free, no further launch (runs in flight finish)"; break; fi
  if launch_job "$suffix" "$args" 1; then for ((i = 0; i < STAGGER; i += 5)); do sleep 5; tick; done; fi   # stagger, still sampling
done < "$Q"
while [ "${#running[@]}" -gt 0 ]; do sleep 5; tick; reap; done
if [ "$POST" = queue ]; then   # tell the follower we are done and wait for it (the summary needs the metrics)
  echo DONE >> "$POSTLIST"; log "waiting for the metrics follower"
  until grep -aq '^EXIT=' "$POSTLOG" 2>/dev/null; do sleep 5; done
  [ "$(sed -n 's/^EXIT=//p' "$POSTLOG" | tail -1)" = 0 ] && tmux kill-window -t "$PW" 2>/dev/null
fi
{ echo "run verdict exit conc_mean slots render"
  for f in "$RUNS"/q-$TAG-*/slots.txt; do d=$(dirname "$f"); r=$(basename "$d")
    echo "$r $(python3 "$CHECK" "$d/data" 2>/dev/null | tail -1 | awk '{print $NF}') $(grep -a '^EXIT=' "$d/run.log" | tail -1) $(sed -n 's/^conc_mean=//p' "$f") $SLOTS $(sed -n 's/^render=//p' "$d/render.txt" 2>/dev/null || echo $RENDER)"
  done; } > "$RUNS/queue-$TAG.summary"
echo "# spawn_failures=$SPAWN_FAIL retries=$RETRIES" >> "$RUNS/queue-$TAG.summary"
log "QUEUE_DONE spawn_failures=$SPAWN_FAIL retries=$RETRIES (summary $RUNS/queue-$TAG.summary)"
