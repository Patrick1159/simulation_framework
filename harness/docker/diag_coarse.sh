#!/usr/bin/env bash
# H1 test: NaN boxes -> coarse_match hang. Usage (in container): diag_coarse.sh <dynamic_scene> <config>
source /ws/devel/setup.bash
SCENE=$1; CFG=$2
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=$SCENE config_file:=/ws/src/exp/configs/$CFG \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch.log 2>&1 &
for t in 15 30 45; do
  sleep 15
  echo "== t=${t}s"
  echo -n "umap msgs with nan (of 10): "; timeout 6 rostopic echo -n 10 /umap/3D_bounding_boxes 2>/dev/null | grep -E "^x: " | grep -c nan
  echo -n "tracker/dynamic_obstacles msgs in 4s: "; timeout 4 rostopic echo /tracker/dynamic_obstacles/header/seq 2>/dev/null | grep -c "^[0-9]"
  echo -n "rematch msgs in 4s: "; timeout 4 rostopic echo /rematch/tracker_details/header/seq 2>/dev/null | grep -c "^[0-9]"
  top -b -n1 | grep -E "coarse_match|detailed_match|umap_node" | awk '{print "  cpu", $9, $12}'
done
echo "== coarse log lines"; grep -E "Coarse tracker|coarse_match" /tmp/launch.log | grep -v DEBUG | head -8
grep -cE "Initializing first tracker" /tmp/launch.log
kill -INT %1; sleep 5
