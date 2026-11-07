#!/usr/bin/env bash
# Sequential (1-up) queue of SCOT closed-loop runs in Arena, one container and one tmux window per run.
#   run_queue_seq.sh <prefix> <scene-letter>:<seed>[:<extra arena_scot_run.sh args, '+' separated>] ...
# e.g. run_queue_seq.sh arena-scot-20261107-r3 A:1:--record-debug A:2 B:1
# Run ids: <prefix>-<letter><seed>; scenes /scripts/scenes/arena_cross_off0.6_v1.2_<letter>.yaml (Part C round-1 settings: vref 1.2,
# export 0a, topk_nearest, 30 s). Runs on the host (omen, cwd ~/SCOT/arena/docker) inside tmux via arena_launch.sh; waits for EXIT= in each
# run.log before it starts the next (1-up = formal timing, see CLAUDE.md). Never reuses a run dir.
set -uo pipefail
cd "$(dirname "$0")"
PREFIX=$1; shift
for spec in "$@"; do
  IFS=: read -r L SEED EXTRA <<< "$spec"
  ID=$PREFIX-$L$SEED
  ARGS="--scene /scripts/scenes/arena_cross_off0.6_v1.2_$L.yaml --method scot_v2 --export-level 0a --duration 30 --seed $SEED --vref 1.2 --selection topk_nearest ${EXTRA//+/ }"
  echo "[queue $(date +%T)] launching $ID"
  ./arena_launch.sh scot "$ID" $ARGS || { echo "launch failed for $ID"; continue; }
  until grep -q '^EXIT=' ~/SCOT/runs/$ID/run.log 2>/dev/null; do sleep 10; done
  echo "[queue $(date +%T)] $ID $(grep '^EXIT=' ~/SCOT/runs/$ID/run.log)"
done
echo "[queue $(date +%T)] all done"
