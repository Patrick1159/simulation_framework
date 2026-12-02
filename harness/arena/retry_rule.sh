#!/usr/bin/env bash
# retry_rule.sh: the one retry rule of the queue drivers (sourced by run_queue_arena_par.sh and batch/mini_batch.sh).
#   retry_rule <run.log> <exit code>   returns 0 when the failed run is to be repeated ONCE, 1 otherwise.
# A run is repeated only when it ended before GO and its run.log carries a known transient start-up signature:
#   `FATAL: scene spawn failed` (Gazebo failed while spawning the scene, e.g. std::bad_alloc), or a ROS master / service transport error.
# Never after GO. Deterministic setup errors (map_check, A*, missing arg ...) are never repeated, whatever the exit code: a plain exit 3 is not a reason.
#   spawn_failed <run.log>             returns 0 when the log shows the scene spawn failure (for the driver's spawn_failures count).
spawn_failed() { grep -aq "FATAL: scene spawn failed" "$1" 2>/dev/null; }
retry_rule() {
  local rl=$1 ec=$2
  [ "$ec" = 0 ] && return 1
  grep -aq "GO (goal + scripted crossers started)" "$rl" 2>/dev/null && return 1
  grep -aqE "map_check failed|unknown (arg|map)|need --scene|run dir exists|only --method|must be topk" "$rl" 2>/dev/null && ! spawn_failed "$rl" && return 1
  spawn_failed "$rl" && return 0
  grep -aqiE "transport error|ServiceException|service call failed|unable to communicate with master" "$rl" 2>/dev/null && return 0
  return 1
}
