#!/usr/bin/env bash
# H1 retest on a clean single-scene container: count NaN centroids published by umap.
source /ws/devel/setup.bash
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=$1 config_file:=/ws/src/exp/configs/$2 \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch.log 2>&1 &
sleep 20
timeout 15 rostopic echo -n 40 /umap/3D_bounding_boxes 2>/dev/null > /tmp/u.txt
echo "STAGE nan scene=$1 msgs=$(grep -c '^header:' /tmp/u.txt) msgs_with_nan_x=$(grep -E '^x: ' /tmp/u.txt | grep -c nan) boxes_total=$(grep -E '^x: ' /tmp/u.txt | tr ',' '\n' | wc -l)"
grep -E '^(x|y|z|width|height|thickness): ' /tmp/u.txt | grep -m6 nan
kill -INT %1; sleep 5
