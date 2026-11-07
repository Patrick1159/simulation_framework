#!/usr/bin/env bash
# One scene per container. Usage: diag_one.sh <dynamic_scene> <config> <hold_seconds>
# Launches the pipeline, records 30 s (wall clock) of stage topics with rosbag, prints counts + stage-II log summary, then holds.
source /ws/devel/setup.bash
SCENE=$1; CFG=$2; HOLD=${3:-0}
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=$SCENE config_file:=/ws/src/exp/configs/$CFG \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch.log 2>&1 &
sleep 15; echo "STAGE recording scene=$SCENE"
T="/clock /umap/3D_bounding_boxes /umap/2D_bounding_boxes /tracker/dynamic_obstacles /model_output/obstacles_sam /model_output/obstacles_clip /model_output/obstacles /rematch/tracker_details /doa_obstacles_tmpc /d435/depth/image_raw /cmd_vel"
timeout -s INT 30 rosbag record -q -O /tmp/b.bag $T >/dev/null 2>&1; sleep 2
rosbag info /tmp/b.bag 2>&1 | grep -E "^duration|^ +/|^topics" | sed 's/^topics://' | awk '{print "  "$1, $2, $3, $4}'; rm -f /tmp/b.bag
echo "  coarse frame summaries: $(grep -ac 'Frame summary' /tmp/launch.log)"
echo "  -- stage II log lines (counted)"
grep -aE "SAM|CLIP|Aggregat|aggregat|Rematch|rematch|Detailed|para_" /tmp/launch.log | sed -E 's/\[[0-9. ,]+\]//g; s/[0-9]+(\.[0-9]+)?/N/g' | sort | uniq -c | sort -rn | head -15 | cut -c1-200
echo "STAGE hold ${HOLD}s pid_coarse=$(pgrep -f '/coarse_match ')"; sleep $HOLD
kill -INT %1; sleep 5
