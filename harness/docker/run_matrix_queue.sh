#!/usr/bin/env bash
# Queued matrix: wait for a previous matrix to finish, fast-forward the omen tree to a staged branch, then run.
# Usage: run_matrix_queue.sh <wait_progress_file> <ff_branch> <tag> <duration_s> "<planners>" "<subscenes>" <method> [extra harness args...]
set -uo pipefail
WAITP=$1; FF=$2; TAG=$3; DUR=$4; PLANNERS=$5; SCENES=$6; M=$7; shift 7; EXTRA="$*"
P=$HOME/SCOT/runs/matrix-$TAG.progress; : > "$P"
until grep -q MATRIX_DONE "$WAITP" 2>/dev/null; do sleep 30; done
WS=$HOME/SCOT/simulation_framework
git -C $WS merge -q --ff-only "$FF" && git -C $WS submodule update -q && echo "tree $(git -C $WS log -1 --format=%h) dirty=$(git -C $WS status --porcelain | wc -l)" >> "$P" || { echo "FAIL ff $FF" >> "$P"; exit 1; }
waitrun() { until grep -aq "^EXIT=" "$HOME/SCOT/runs/$1/run.log" 2>/dev/null; do sleep 10; done; }
for PL in $PLANNERS; do
  R=select-planner-$TAG-$PL; ~/SCOT/docker/launch_run.sh job $R "bash /scripts/select_planner.sh $PL"; waitrun $R
  grep -aq "^EXIT=0" ~/SCOT/runs/$R/run.log || { echo "FAIL select $PL" >> "$P"; continue; }
  echo "planner $PL ready" >> "$P"
  for S in $SCENES; do
    R=matrix-$TAG-$S-$PL; ~/SCOT/docker/launch_run.sh exp $R --subscene $S --method $M --duration $DUR --repeats 1 $EXTRA; waitrun $R
    V=$(python3 ~/SCOT/docker/check_runs.py ~/SCOT/runs/$R/data 2>/dev/null | tail -1 | awk '{print $NF}')
    echo "done $S $PL ${V:-no-metrics}" >> "$P"
  done
done
R=select-planner-$TAG-restore; ~/SCOT/docker/launch_run.sh job $R "bash /scripts/select_planner.sh lmpcc_goal"; waitrun $R
echo "MATRIX_DONE" >> "$P"
