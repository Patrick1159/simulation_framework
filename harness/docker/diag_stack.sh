#!/usr/bin/env bash
# Part A: corridor, leave coarse spinning for an external gdb. Part B: rosbag-based stage counts + stage-II logs.
source /ws/devel/setup.bash
launch() { roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=$1 config_file:=/ws/src/exp/configs/$2 \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch_$1.log 2>&1 & }
echo "STAGE A corridor"; launch 1 avoidance_corridor.yaml; sleep 30
echo "coarse lines: $(grep -ac 'Coarse tracker' /tmp/launch_1.log)"; grep -a -iE "coarse|tf|transform|wait" /tmp/launch_1.log | grep -v DEBUG | tail -5 | cut -c1-200
echo "READY_FOR_GDB pid=$(pgrep -f '/coarse_match ')"; sleep 100; kill -INT %1; sleep 8
T="/umap/3D_bounding_boxes /umap/2D_bounding_boxes /tracker/dynamic_obstacles /model_output/obstacles_sam /model_output/obstacles_clip /model_output/obstacles /rematch/tracker_details /doa_obstacles_tmpc /d435/image_raw"
for s in "2 avoidance_crossing.yaml" "0 avoidance_crossing.yaml"; do
  set -- $s; echo "STAGE B scene=$1"; launch $1 $2; sleep 15
  rosbag record -q --duration=25 -O /tmp/b$1.bag $T >/dev/null 2>&1
  rosbag info /tmp/b$1.bag | grep -E "^\s+/|duration" | awk '{print "  "$1, $2, $3}'; rm -f /tmp/b$1.bag
  echo "  -- stage II log (sam/clip/aggregate/rematch warnings, errors, timings)"
  grep -aE "para_|SAM|CLIP|aggregat|rematch|Detailed|detailed" /tmp/launch_$1.log | grep -aiE "warn|error|fail|timeout|skip|drop|ms|device|loaded|ready|waiting" | sort | uniq -c | sort -rn | head -12 | cut -c1-220
  kill -INT %1; sleep 8
done
