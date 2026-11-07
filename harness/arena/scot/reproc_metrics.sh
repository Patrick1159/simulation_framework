#!/usr/bin/env bash
# In container (arena_launch.sh job): recompute the metrics of OLD run dirs with the current arena_metrics.py, in a COPY
# (the source run dirs are not touched). usage: reproc_metrics.sh <dest-run-id> <src-run-id>:<scene-yaml-basename>:<seed> ...
# e.g. reproc_metrics.sh before-reproc-20261107 arena-scot-20261106-v1.2-A1:arena_cross_off0.6_v1.2_A:1
set -uo pipefail
source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
export PYTHONUNBUFFERED=1 PY=/opt/arena_venv/bin/python3
DEST=$1; shift
roscore -p 11311 > /tmp/roscore.log 2>&1 & RC=$!; sleep 5
for spec in "$@"; do
  IFS=: read -r SRC SCENE SEED <<< "$spec"
  S=$(ls -d /runs/$SRC/data/*/scot_v2/run_$SEED); SID=$(basename $(dirname $(dirname $S)))
  D=/runs/$DEST/data/$SID-$SRC/scot_v2/run_$SEED
  [[ -e $D ]] && { echo "exists $D" >&2; continue; }
  mkdir -p $(dirname $D); cp -r $S $D; rm -rf $D/csv
  VREF=$(head -1 $D/vref.txt)
  $PY /scripts/arena_metrics.py --run-dir $D --scene /scripts/scenes/$SCENE.yaml --sigma-a 0.15 --export-level 0a --goal-tol 0.6 --goal-settle 1 --vref "$VREF" --vref-source override 2>&1 | tail -3
done
kill -INT $RC
