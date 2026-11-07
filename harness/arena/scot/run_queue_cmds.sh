#!/usr/bin/env bash
# Sequential (1-up) queue: one container and one tmux window per entry (via arena_launch.sh), waits for EXIT= before the next.
#   run_queue_cmds.sh <queue-file>      lines: <run-id> <mode: scot|xjob> <args...>      ('#' comments)
# Never reuses a run dir (arena_launch.sh refuses). Start this driver itself in a tmux window (CLAUDE.md).
set -uo pipefail
cd "$(dirname "$0")"
while read -r ID MODE ARGS; do
  [[ -z "${ID:-}" || "$ID" == \#* ]] && continue
  echo "[queue $(date +%T)] launching $ID ($MODE)"
  ./arena_launch.sh "$MODE" "$ID" $ARGS || { echo "launch failed for $ID"; continue; }
  until grep -q '^EXIT=' ~/SCOT/runs/$ID/run.log 2>/dev/null; do sleep 10; done
  echo "[queue $(date +%T)] $ID $(grep '^EXIT=' ~/SCOT/runs/$ID/run.log)"
done < "$1"
echo "[queue $(date +%T)] all done"
