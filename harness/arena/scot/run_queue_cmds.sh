#!/usr/bin/env bash
# Sequential (1-up) queue: one container and one tmux window per entry (via arena_launch.sh), waits for EXIT= before the next.
#   run_queue_cmds.sh <queue-file>      lines: <run-id> <mode: scot|xjob> <args...>      ('#' comments)
# Never reuses a run dir (arena_launch.sh refuses). Start this driver itself in a tmux window (CLAUDE.md).
# Startup failures are retried ONCE (RETRY=0 disables): EXIT=3 and no "GO (goal" line in run.log = the run never started
# (Arena/Gazebo start-up crash, scene spawn failure, perception not ready). The retry runs as <run-id>r with the same arguments
# (--out-root rewritten); the failed dir stays as record, both are logged here ("STARTUP FAILURE ... retrying").
set -uo pipefail
cd "$(dirname "$0")"
RETRY=${RETRY:-1}
runone() {  # <id> <mode> <args...>
  local id=$1 mode=$2; shift 2
  echo "[queue $(date +%T)] launching $id ($mode)"
  ./arena_launch.sh "$mode" "$id" "$@" || { echo "launch failed for $id"; return 9; }
  until grep -q '^EXIT=' ~/SCOT/runs/$id/run.log 2>/dev/null; do sleep 10; done
  echo "[queue $(date +%T)] $id $(grep '^EXIT=' ~/SCOT/runs/$id/run.log)"
}
while read -r ID MODE ARGS; do
  [[ -z "${ID:-}" || "$ID" == \#* ]] && continue
  runone "$ID" "$MODE" $ARGS
  if [[ $RETRY == 1 ]] && grep -q '^EXIT=3' ~/SCOT/runs/$ID/run.log 2>/dev/null && ! grep -q 'GO (goal' ~/SCOT/runs/$ID/run.log; then
    echo "[queue $(date +%T)] STARTUP FAILURE $ID ($(grep -m1 'FATAL\|ARENA DIED' ~/SCOT/runs/$ID/run.log | cut -c1-120)); retrying once as ${ID}r"
    runone "${ID}r" "$MODE" ${ARGS//\/runs\/$ID\//\/runs\/${ID}r\/}
  fi
done < "$1"
echo "[queue $(date +%T)] all done"
