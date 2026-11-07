#!/usr/bin/env bash
# Per-stage message counts over time. Usage (in container): diag_pipe.sh <dynamic_scene> <config> [method]
source /ws/devel/setup.bash
SCENE=$1; CFG=$2; M=${3:-ours_full}
roslaunch sup_exp avoidance_exp.launch method:=$M dynamic_scene:=$SCENE config_file:=/ws/src/exp/configs/$CFG \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch_$SCENE.log 2>&1 &
cnt() { timeout 3 rostopic echo "$1/header/seq" 2>/dev/null | grep -c '^[0-9]'; }
echo "STAGE scene=$SCENE method=$M  (msgs per 3 s)"
printf "%4s %6s %6s %6s %6s %6s %6s %7s %7s  %s\n" t umap3D umap2D coarse sam clip aggr rematch adapter "coarse ps"
for t in 10 20 30 40 50; do
  sleep 7
  printf "%4s %6s %6s %6s %6s %6s %6s %7s %7s  %s\n" $t $(cnt /umap/3D_bounding_boxes) $(cnt /umap/2D_bounding_boxes) $(cnt /tracker/dynamic_obstacles) \
    $(cnt /model_output/obstacles_sam) $(cnt /model_output/obstacles_clip) $(cnt /model_output/obstacles) $(cnt /rematch/tracker_details) $(cnt /doa_obstacles_tmpc) \
    "$(ps -C coarse_match -o stat=,pcpu= | tr -s ' ' | tr '\n' ' ')"
done
echo "died: $(grep -c 'process has died' /tmp/launch_$SCENE.log)"; grep -a 'process has died' /tmp/launch_$SCENE.log | cut -c1-200 | head -3
echo "coarse frame summaries: $(grep -ac 'Frame summary' /tmp/launch_$SCENE.log)  last: $(grep -a 'Frame summary' /tmp/launch_$SCENE.log | tail -1 | grep -oE '[0-9]+ of [0-9]+ boxes kept.*' | cut -c1-80)"
echo "coarse last log line: $(grep -a 'Coarse tracker' /tmp/launch_$SCENE.log | tail -1 | cut -c1-160)"
kill -INT %1; sleep 8
