#!/usr/bin/env bash
# Host-side driver (run in tmux on omen): for each planner, regenerate + rebuild, then one harness run per scene.
# Usage: [EXTRA="--export-level 0a"] run_matrix.sh <tag> <duration_s> "<planners>" "<subscenes>" [method]
# EXTRA is appended to every harness call. Finished run windows are closed once their verdict is recorded (CLAUDE.md cleanup rule).
set -uo pipefail
TAG=$1; DUR=$2; PLANNERS=$3; SCENES=$4; M=${5:-ours_full}
P=$HOME/SCOT/runs/matrix-$TAG.progress; : > "$P"
waitpane() { until grep -aq "^EXIT=" "$HOME/SCOT/runs/$1/run.log" 2>/dev/null; do sleep 10; done; }  # pane never dies: send-keys runs in a live shell
closewin() { tmux kill-window -t "scot:$1" 2>/dev/null || true; }
for PL in $PLANNERS; do
  R=select-planner-$TAG-$PL; ~/SCOT/docker/launch_run.sh job $R "bash /scripts/select_planner.sh $PL"; waitpane $R
  grep -aq "^EXIT=0" ~/SCOT/runs/$R/run.log || { echo "FAIL select $PL (window kept)" >> "$P"; continue; }
  closewin $R
  echo "planner $PL ready" >> "$P"
  for S in $SCENES; do
    R=matrix-$TAG-$S-$PL; ~/SCOT/docker/launch_run.sh exp $R --subscene $S --method $M --duration $DUR --repeats 1 ${EXTRA:-}; waitpane $R
    V=$(python3 ~/SCOT/docker/check_runs.py ~/SCOT/runs/$R/data 2>/dev/null | tail -1 | awk '{print $NF}')
    echo "done $S $PL ${V:-no-metrics}" >> "$P"
    [ "${V:-}" = "VALID" ] && closewin $R
  done
done
R=select-planner-$TAG-restore; ~/SCOT/docker/launch_run.sh job $R "bash /scripts/select_planner.sh ${RESTORE:-lmpcc_goal}"; waitpane $R
grep -aq "^EXIT=0" ~/SCOT/runs/$R/run.log && closewin $R
echo "MATRIX_DONE" >> "$P"
