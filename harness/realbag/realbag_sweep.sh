#!/usr/bin/env bash
# realbag_sweep.sh <tag> <list-file>  -- a real-bag sweep: the runs of <list-file> one at a time, each through realbag_launch.sh in the
# foreground (FG=1: no own tmux window; cmd.txt + run.log in its run dir as always), and each run holds the 1-up lock
# $RUNS_DIR/.gazebo_1up.lock while it replays (realbag_run.sh), so a sweep never overlaps another lock holder (mini_batch.sh, other sweeps).
# Start it in its own tmux window with cmd.txt + run.log, e.g.:
#   bash harness/arena/arena_launch.sh host rbsweep-<tag> 'bash ../realbag/realbag_sweep.sh <tag> ../realbag/sweeps/<list>'
# (host mode runs in $SF/harness/arena). List file: one run per line, `<suffix> <realbag_run.sh args...>`, '#' comments, e.g.
#   v2      --arm scot --bag multi_3_occlusion --params config/scot_tune_20261202/v2.yaml
#   w02     --arm scot --bag multi_3_occlusion --scot-arg velocity_window:=0.2
#   c1      --arm dodt --bag multi_3_occlusion
# Run id = rb-<tag>-<suffix>; an existing run dir stops the sweep before anything starts. Outputs: $RUNS_DIR/realbag-<tag>.list (copy of
# the list), realbag-<tag>.summary (one line per run: id, EXIT, idf1, ids, idsw, mota, recall, prec, n_hyp; all frames). Replaces omen
# scratch/tune_scot/sweep*.sh and scratch/rb30/sweep*/driver*.sh (2026-12-03).
set -uo pipefail
TAG=${1:?tag}; LIST=${2:?list file}
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$(dirname "$H")/scot.env}; [ -f "$CFG" ] || { echo "missing $CFG" >&2; exit 2; }
. "$CFG"; RUNS=${RUNS_DIR:?RUNS_DIR (scot.env)}
S=$RUNS/realbag-$TAG.summary; [ -e "$S" ] && { echo "sweep $TAG exists ($S); pick a new tag" >&2; exit 1; }
mapfile -t LINES < <(grep -v '^[[:space:]]*#' "$LIST" | grep -v '^[[:space:]]*$')
for l in "${LINES[@]}"; do set -- $l; [ -e "$RUNS/rb-$TAG-$1" ] && { echo "run dir exists: $RUNS/rb-$TAG-$1" >&2; exit 1; }; done
cp "$LIST" "$RUNS/realbag-$TAG.list"; echo -e "run\texit\tidf1\tids\tidsw\tmota\trecall\tprec\tn_hyp" > "$S"
for l in "${LINES[@]}"; do
  set -- $l; SUF=$1; shift; ID=rb-$TAG-$SUF
  echo "[$(date +%T)] start $ID: $*"
  FG=1 bash "$H/realbag_launch.sh" "$ID" "$@" > /dev/null 2>&1; X=$?
  J=$RUNS/$ID/score.json
  if [ -s "$J" ]; then V=$(python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print('\t'.join(str(d[k]) for k in ('idf1','ids','idsw','mota','recall','prec','n_hyp')))" "$J")
  else V="-"; fi
  echo -e "$ID\t$X\t$V" >> "$S"; echo "[$(date +%T)] done $ID EXIT=$X $V"
done
echo SWEEP_DONE
