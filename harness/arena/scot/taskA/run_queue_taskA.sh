#!/usr/bin/env bash
# Sequential (1-up) validation queue for Task A (per-seed sampled scenes, occluders spawned by Arena). Host side (omen, cwd ~/SCOT/arena/docker):
#   run_queue_taskA.sh <prefix> <map> <A|B>:<seed> ...      e.g. run_queue_taskA.sh taskA-val-20261107 map_empty A:1 B:1 A:2 B:2
# Scenes /scripts/scenes/sampled/arena_<map>_v1.2_s<seed>_<A|B>.{yaml,json}; runs the Task A copy of the run script (--scenario-json),
# one container + tmux window per run via arena_launch.sh xjob; waits for EXIT= before the next one.
set -uo pipefail
cd ~/SCOT/arena/docker
PREFIX=$1; MAP=$2; shift 2
for spec in "$@"; do
  IFS=: read -r L SEED <<< "$spec"
  ID=$PREFIX-$L$SEED; SC=/scripts/scenes/sampled/arena_${MAP}_v1.2_s${SEED}_$L
  echo "[queue $(date +%T)] launching $ID"
  ./arena_launch.sh xjob "$ID" "bash /scripts/arena_scot_run_taskA.sh --scene $SC.yaml --scenario-json $SC.json --map $MAP --method scot_v2 --export-level 0a --duration 30 --seed $SEED --vref 1.2 --selection topk_nearest --out-root /runs/$ID/data" || { echo "launch failed for $ID"; continue; }
  until grep -q '^EXIT=' ~/SCOT/runs/$ID/run.log 2>/dev/null; do sleep 10; done
  echo "[queue $(date +%T)] $ID $(grep '^EXIT=' ~/SCOT/runs/$ID/run.log)"
done
echo "[queue $(date +%T)] all done"
