#!/usr/bin/env bash
source /ws/devel/setup.bash
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=1 \
  config_file:=/ws/src/exp/configs/avoidance_corridor.yaml use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 \
  > /tmp/launch.log 2>&1 &
sleep 50
echo "== renderer"; glxinfo 2>/dev/null | grep -iE "OpenGL renderer"
echo "== rtf"; timeout 5 rostopic echo -n 1 /gazebo/performance_metrics 2>/dev/null | grep real_time_factor
echo "== umap boxes per msg (5 msgs)"; timeout 8 rostopic echo -n 5 /umap/3D_bounding_boxes 2>/dev/null | grep -cE "^\s*-\s*(header|id|center|Class)" 
timeout 8 rostopic echo -n 1 /umap/3D_bounding_boxes 2>/dev/null | head -25
echo "== tracker msg"; timeout 8 rostopic echo -n 1 /tracker/dynamic_obstacles 2>/dev/null | head -15
echo "== obstacles gt"; timeout 5 rostopic echo -n 1 /obstacles 2>/dev/null | head -12
echo "== goal"; timeout 5 rostopic echo -n 1 /move_base_simple/goal 2>/dev/null | head -12
echo "== nodes"; rosnode list
echo "== launch log (coarse/rematch/goal/planner lines)"; grep -E "coarse|rematch|goal|Goal|planner.*(ready|received)" /tmp/launch.log | grep -v "Data is not ready" | tail -25
echo "== count not-ready"; grep -c "Data is not ready" /tmp/launch.log
kill -INT %1; sleep 5
