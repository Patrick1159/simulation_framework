#!/usr/bin/env bash
# Diagnose the avoidance pipeline: launch, wait, then report rate of key topics.
source /ws/devel/setup.bash
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=1 \
  config_file:=/ws/src/exp/configs/avoidance_corridor.yaml use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 \
  > /tmp/launch.log 2>&1 &
sleep 60
echo "== glxinfo"; glxinfo -B 2>&1 | grep -E "renderer|version" | head -3
echo "== topics with d435/umap/tracker/rematch/goal/obstacle"
rostopic list | grep -E "d435|umap|tracker|rematch|goal|obstacle|model_output|input" 
for t in /d435/image_raw /d435/depth/image_raw /umap/3D_bounding_boxes /tracker/dynamic_obstacles /model_output/obstacles /rematch/tracker_details /doa_obstacles_tmpc /move_base_simple/goal /input/goal /odom; do
  printf "%-32s " $t; timeout 6 rostopic hz $t 2>&1 | grep -m1 -E "average rate|no new" || echo "NO MSGS"
done
echo "== goal publishers"; rostopic info /move_base_simple/goal 2>&1 | head -8
echo "== launch errors"; grep -iE "error|died|exception|failed|not found|plugin" /tmp/launch.log | grep -v "Data is not ready" | sort -u | head -25
kill -INT %1; sleep 5
