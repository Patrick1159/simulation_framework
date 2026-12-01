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
#   CLEAN=batch             after the summary (and after the metrics follower with POST=queue) delete the batch's intermediate files to save disk
#                           (opt-in, default off): raw.bag, roslog/, ros_home/ and every other file larger than CLEAN_MAX_KB (default 2048) except
#                           cmd.txt run.log phase_times.* slots.txt planning_metrics.json tracking_metrics.json metrics_args.txt. Only run dirs that
#                           have a planning_metrics.json are cleaned (failed runs keep everything for diagnosis). Every deleted path + size goes to
#                           ~/SCOT/runs/CLEANUP_<tag>.txt. CLEAN_CSV=keep (default) leaves csv/ as is, gzip gzips each csv/*.csv in place, drop removes csv/ (the 2-run
#                           test without gzip: csv/ was ~3.2 MB of the 4.3 MB kept per run). NOTE arena_metrics.py needs raw.bag, so per-run metrics cannot be recomputed after cleaning; only the
#                           table/summary step (reads planning_metrics.json) can. The validity table (check_runs.py) is computed before and after and the two are diffed
#                           (queue-<tag>.table.before / .after; the verdict line is in the CLEANUP file). Do not use the run ids again.
# Queue file: one run per line, `<run-suffix> <arena_scot_run.sh args...>` ('#' comments), e.g.
#   s3A-r1  --scene /scripts/scenes/sampled/arena_map_empty_v1.2_s3_A.yaml --scenario-json /scripts/scenes/sampled/arena_map_empty_v1.2_s3_A.json --export-level 0a --duration 30 --seed 1 --vref 1.2 --lighting lit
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
# Start-up retry: a run that ended with EXIT!=0 BEFORE GO and either EXIT=3 or a service transport error in run.log is repeated ONCE under the
#   run id <id>-retry1 (new run dir; the old one stays as the record, `retried_as` / `retry_of` files + queue log). Never after GO.
# Windows: a finished VALID run's window is killed; a retried run's window too (reason in the queue log); other failures keep their window until
#   somebody has diagnosed them.
# Outputs: ~/SCOT/runs/queue-<tag>.{progress,queue,summary}   (never reused)
set -uo pipefail
TAG=${1:?tag}; Q=${2:?queue file}; SLOTS=${SLOTS:-3}; [ "${FORMAL:-0}" = 1 ] && SLOTS=1
RENDER=${RENDER:-$([ "${FORMAL:-0}" = 1 ] && echo cpu || echo gpu)}; export RENDER   # requested; the effective one per run is in <run>/render.txt
STAGGER=${STAGGER:-20}   # [s] between launches (Gazebo + model loading peaks)
# SLOT_CPUSETS="<cpus slot 0>;<cpus slot 1>;..." (env, optional): pin slot k's container to that cpu list (docker --cpuset-cpus, via CPUSET of
#   arena_launch.sh); each run keeps its slot until it ends. Unset = no pinning (default, as before). omen (i7-14650HX): P-core threads 0-15, E-cores 16-23.
IFS=';' read -r -a CPUSETS <<< "${SLOT_CPUSETS:-}"
[ -n "${SLOT_CPUSETS:-}" ] && [ "${#CPUSETS[@]}" -lt "$SLOTS" ] && { echo "SLOT_CPUSETS has ${#CPUSETS[@]} sets < SLOTS=$SLOTS" >&2; exit 2; }
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
# host paths: harness/scot.env or SCOT_ENV (as arena_launch.sh); without it the lab layout under ~/SCOT
CFG=${SCOT_ENV:-$(dirname "$HERE")/scot.env}; if [ -f "$CFG" ]; then . "$CFG"; fi
RUNS=${RUNS_DIR:-$HOME/SCOT/runs}; SF=${SF:-$HOME/SCOT/simulation_framework}; TS=${TMUX_SESSION:-scot}
LAUNCH=${LAUNCH:-$HERE/arena_launch.sh}; CHECK=${CHECK:-$SF/harness/docker/check_runs.py}
MODE=$([ "$SLOTS" = 1 ] && echo formal-eligible || echo preliminary)
P=$RUNS/queue-$TAG.progress
CLEAN=${CLEAN:-off}; CLEAN_MAX_KB=${CLEAN_MAX_KB:-2048}; CLEANLOG=$RUNS/CLEANUP_$TAG.txt
CLEAN_CSV=${CLEAN_CSV:-keep}   # only used with CLEAN=batch: keep (default since 2026-11-24: Part D reads plain csv) | gzip | drop
[ "$CLEAN_CSV" = gzip ] || [ "$CLEAN_CSV" = keep ] || [ "$CLEAN_CSV" = drop ] || { echo "CLEAN_CSV must be gzip|keep|drop" >&2; exit 2; }
[ "$CLEAN" = off ] || [ "$CLEAN" = batch ] || { echo "CLEAN must be off|batch" >&2; exit 2; }
POST=${POST:-inline}; POSTLIST=$RUNS/queue-$TAG.post; POSTLOG=$RUNS/queue-$TAG.post.log
[ "$POST" = inline ] || [ "$POST" = queue ] || { echo "POST must be inline|queue" >&2; exit 2; }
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
  PENV=""; for v in SCOT_ENV SF OVERLAY SCRIPTS POST_CPUSET POST_NICE TMUX_SESSION; do [ -n "${!v:-}" ] && PENV="$PENV $v=$(printf '%q' "${!v}")"; done
  tmux send-keys -t "$PW" "$PENV bash $HERE/post_queue.sh $TAG --follow $POSTLIST" C-m
  log "metrics follower started (window $PW, list $POSTLIST)"
fi
declare -A WIN SUF ARGS ATT SUM_CONC N_TICK MAX_CONC SUM_LOAD CONC0 LOAD0 SLOT_OF
running=()
n_conc() { echo "${#running[@]}"; }
finished() { grep -aq "^EXIT=" "$RUNS/$1/run.log" 2>/dev/null; }
load1() { cut -d' ' -f1 /proc/loadavg; }
gpu() { nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader,nounits 2>/dev/null | tr -d ' ' || echo na; }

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
    SUM_CONC[$R]=0; N_TICK[$R]=0; MAX_CONC[$R]=0; SUM_LOAD[$R]=0
    running+=("$R"); CONC0[$R]=${#running[@]}; LOAD0[$R]=$(load1)
    { echo "slots=$SLOTS"; echo "mode=$MODE"; echo "render_requested=$RENDER"; sed -n "s/^render=/render=/p;s/^fallback_reason=/render_fallback_reason=/p" "$RUNS/$R/render.txt" 2>/dev/null; echo "queue=$TAG"; echo "host=$(hostname)"; echo "attempt=$att"; echo "slot_index=$k"; echo "cpuset=${cs:-all}"
      echo "conc_start=${CONC0[$R]}"; echo "host_load1_start=${LOAD0[$R]}"; echo "gpu_util_mem_start=$(gpu)"
      echo "started=$(date -Is)"; } > "$RUNS/$R/slots.txt"
    log "launched $R (window ${WIN[$R]}, conc=${CONC0[$R]}/$SLOTS${out:+, }$(grep -o 'STALE_OVERLAY' <<< "$out" | head -1))"
    return 0
  fi
  log "LAUNCH_FAIL $R: $(tr '\n' ' ' <<< "$out" | cut -c1-200)"; return 1
}
tick() {   # sample concurrency + host load for every running job (called every poll)
  local r c=${#running[@]} l; l=$(load1)
  for r in "${running[@]}"; do
    finished "$r" && continue
    SUM_CONC[$r]=$(( ${SUM_CONC[$r]} + c )); N_TICK[$r]=$(( ${N_TICK[$r]} + 1 )); [ "$c" -gt "${MAX_CONC[$r]}" ] && MAX_CONC[$r]=$c
    SUM_LOAD[$r]=$(awk -v a="${SUM_LOAD[$r]}" -v b="$l" 'BEGIN{print a+b}')
  done
}
retryable() {   # run id -> 0 when the failure is a start-up one (before GO) worth one repeat
  local R=$1 ec=$2 rl=$RUNS/$1/run.log
  [ "$ec" = 0 ] && return 1
  grep -aq "GO (goal + scripted crossers started)" "$rl" && return 1                 # never after GO
  grep -aqE "map_check failed|unknown (arg|map)|need --scene|run dir exists|only --method|must be topk" "$rl" && return 1   # deterministic setup errors
  [ "$ec" = 3 ] && return 0
  grep -aqiE "transport error|ServiceException|service call failed|unable to communicate with master" "$rl" && return 0
  return 1
}
reap() {
  local keep=() r ec v c l n retry=()
  for r in "${running[@]}"; do
    if finished "$r"; then
      c=${#running[@]}; n=${N_TICK[$r]:-0}; [ "$n" -eq 0 ] && n=1
      { echo "ended=$(date -Is)"; echo "conc_end=$c"; echo "conc_max=${MAX_CONC[$r]}"
        echo "conc_mean=$(awk -v s="${SUM_CONC[$r]}" -v n="$n" 'BEGIN{printf "%.2f", s/n}')"
        echo "host_load1_end=$(load1)"; echo "host_load1_mean=$(awk -v s="${SUM_LOAD[$r]}" -v n="$n" 'BEGIN{printf "%.2f", s/n}')"
        echo "gpu_util_mem_end=$(gpu)"; echo "ticks=${N_TICK[$r]}"; } >> "$RUNS/$r/slots.txt"
      ec=$(grep -a "^EXIT=" "$RUNS/$r/run.log" | tail -1 | cut -d= -f2)
      if [ "${ATT[$r]}" = 1 ] && retryable "$r" "$ec"; then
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
trap 'log "INTERRUPTED (driver only; running containers/windows are left alone): ${running[*]:-none}"; exit 130' INT TERM

while read -r suffix args; do
  [ -z "${suffix:-}" ] && continue; [[ $suffix == \#* ]] && continue
  while [ "${#running[@]}" -ge "$SLOTS" ]; do sleep 5; tick; reap; done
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
log "QUEUE_DONE (summary $RUNS/queue-$TAG.summary)"
table() { for f in "$RUNS"/q-$TAG-*/slots.txt; do d=$(dirname "$f"); python3 "$CHECK" "$d/data" 2>/dev/null | tail -n +2 | sed "s#^#$(basename "$d") #"; done; }
if [ "$CLEAN" = batch ]; then   # opt-in post-batch cleanup (see header): statistics stay, bags/logs go; the table must be identical afterwards
  table > "$RUNS/queue-$TAG.table.before"
  { echo "# CLEANUP tag=$TAG $(date -Is) CLEAN=batch max_kb=$CLEAN_MAX_KB csv=$CLEAN_CSV keep: cmd.txt run.log phase_times.* slots.txt planning_metrics.json tracking_metrics.json metrics_args.txt"; } > "$CLEANLOG"
  tot_b=0; tot_a=0
  for f in "$RUNS"/q-$TAG-*/slots.txt; do R=$(dirname "$f"); id=$(basename "$R")
    ls "$R"/data/*/*/run_*/planning_metrics.json >/dev/null 2>&1 || { echo "SKIP $id: no planning_metrics.json (failed run, kept for diagnosis)" >> "$CLEANLOG"; continue; }
    b=$(du -sk "$R" | cut -f1); tot_b=$((tot_b + b))
    for M in "$R"/data/*/*/run_*/planning_metrics.json; do D=$(dirname "$M")
      if [ "$CLEAN_CSV" = drop ] && [ -d "$D/csv" ]; then echo "DIR $(du -sk "$D/csv" | cut -f1)kB $D/csv" >> "$CLEANLOG"; rm -rf "$D/csv"
      elif [ "$CLEAN_CSV" = gzip ] && [ -d "$D/csv" ]; then   # gzip each csv in place (before the size rule below, so a big csv is compressed, not deleted)
        for c in "$D"/csv/*.csv; do [ -f "$c" ] || continue; s0=$(stat -c %s "$c"); gzip -9 -f "$c"; echo "GZIP $((s0 / 1024))kB -> $(($(stat -c %s "$c.gz") / 1024))kB $c" >> "$CLEANLOG"; done
      fi
      find "$D" \( -name roslog -o -name ros_home \) -type d -prune -print 2>/dev/null | while read -r x; do echo "DIR $(du -sk "$x" | cut -f1)kB $x" >> "$CLEANLOG"; rm -rf "$x"; done
      find "$D" -type f \( -name '*.bag' -o -size +${CLEAN_MAX_KB}k \) ! \( -path '*/csv/*' ! -name static_lethal.csv \) ! -path '*/kf_log/*' ! -path '*/static_map/*' ! -name '*.json' ! -name 'videos.txt' ! -name cmd.txt ! -name run.log ! -name 'phase_times.*' ! -name slots.txt ! -name planning_metrics.json \
        ! -name tracking_metrics.json ! -name metrics_args.txt -printf '%s %p\n' 2>/dev/null | while read -r sz x; do echo "FILE $((sz / 1024))kB $x" >> "$CLEANLOG"; rm -f "$x"; done
    done
    a=$(du -sk "$R" | cut -f1); tot_a=$((tot_a + a)); echo "RUNDIR $id ${b}kB -> ${a}kB" >> "$CLEANLOG"
  done
  table > "$RUNS/queue-$TAG.table.after"
  if diff -q "$RUNS/queue-$TAG.table.before" "$RUNS/queue-$TAG.table.after" >/dev/null; then v=IDENTICAL; else v=DIFFERENT; fi
  echo "TABLE_RECHECK $v (queue-$TAG.table.before vs .after, $(wc -l < "$RUNS/queue-$TAG.table.after") runs)" >> "$CLEANLOG"
  echo "TOTAL ${tot_b}kB -> ${tot_a}kB" >> "$CLEANLOG"
  log "CLEAN=batch done: ${tot_b}kB -> ${tot_a}kB, table recheck $v (log $CLEANLOG)"
fi
