#!/usr/bin/env bash
# Host-side parallel driver (run it inside its own tmux window on omen / puyuan / 4090D).
# Runs a queue of harness jobs with up to SLOTS containers at once, all from the same image and the
# same workspace. Each job is still one container + one tmux window + its own run dir (launch_run.sh).
#
#   SLOTS=3 run_queue_par.sh <tag> <queue-file>      # validation / preliminary multi-seed, multi-scene runs
#   FORMAL=1 run_queue_par.sh <tag> <queue-file>     # formal (paper) results: forces SLOTS=1
#
# Queue file: one job per line, `<run-suffix> <run_avoidance_exp.sh args...>`, '#' comments allowed, e.g.
#   pair_crossing-0a-r1  --subscene pair_crossing --method scot_v2 --export-level 0a --duration 60 --repeats 1
#
# Rules this script relies on (see SCOT_re/CLAUDE.md, docker/README.md):
# - All jobs in one queue use the SAME planner solver (the solver lives in the shared workspace).
#   Switch planners (select_planner.sh) only between queues, never while jobs are running.
# - Compare methods only within runs made with the same SLOTS on the same machine type
#   (CPU contention changes real-time factor and perception timing).
# - Policy (user, 2026-11-06): parallel instances for validation and preliminary multi-seed / multi-scene results
#   (most of the time); formal paper results only one at a time (FORMAL=1). On omen 3 slots were NOT equivalent
#   to 1 slot (MPC solve 45 -> 56-86 ms, perception latency +20-50 ms; .planning/2026-11-06-n1-impl/review_d1.md),
#   so parallel numbers are indicative only and never mixed with formal ones. Every run dir gets slots.txt.
# - A finished job's window is closed once its verdict is VALID; failed jobs keep their window.
set -uo pipefail
TAG=$1; Q=$2; SLOTS=${SLOTS:-3}; [ "${FORMAL:-0}" = 1 ] && SLOTS=1
MODE=$([ "$SLOTS" = 1 ] && echo formal-eligible || echo preliminary)
P=$HOME/SCOT/runs/queue-$TAG.progress; : > "$P"
echo "start $(date -Is) slots=$SLOTS mode=$MODE host=$(hostname) planner=$(cat $HOME/SCOT/simulation_framework/.planner_config 2>/dev/null || echo unknown)" >> "$P"
running=()   # run ids in flight

finished() { grep -aq "^EXIT=" "$HOME/SCOT/runs/$1/run.log" 2>/dev/null; }
reap() {     # collect finished jobs, record verdicts, close VALID windows
  local keep=() r v
  for r in "${running[@]}"; do
    if finished "$r"; then
      v=$(python3 "$HOME/SCOT/docker/check_runs.py" "$HOME/SCOT/runs/$r/data" 2>/dev/null | tail -1 | awk '{print $NF}')
      echo "done $r ${v:-no-metrics} $(date -Is)" >> "$P"
      [ "${v:-}" = "VALID" ] && tmux kill-window -t "scot:$r" 2>/dev/null
    else
      keep+=("$r")
    fi
  done
  running=("${keep[@]}")
}

while read -r suffix args; do
  [ -z "${suffix:-}" ] && continue; [[ $suffix == \#* ]] && continue
  while [ "${#running[@]}" -ge "$SLOTS" ]; do sleep 10; reap; done
  R=q-$TAG-$suffix
  if "$HOME/SCOT/docker/launch_run.sh" exp "$R" $args >/dev/null; then
    running+=("$R"); echo "launched $R" >> "$P"
    echo "slots=$SLOTS mode=$MODE queue=$TAG host=$(hostname)" > "$HOME/SCOT/runs/$R/slots.txt"
  else
    echo "LAUNCH_FAIL $R" >> "$P"
  fi
  sleep 15   # stagger start-up (Gazebo + model loading peaks)
done < "$Q"
while [ "${#running[@]}" -gt 0 ]; do sleep 10; reap; done
echo "QUEUE_DONE $(date -Is)" >> "$P"
