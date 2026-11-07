#!/usr/bin/env bash
# In container under xvfb (cwd /ws): launch Arena (gazebo, pedsim, jackal + RGB-D) and dump what exists. Exploration step before smoke.sh.
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /opt/arena_venv/bin/activate
export JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf
OUT=${RUN_DIR:-/runs/explore}; mkdir -p $OUT
export ROS_LOG_DIR=$OUT/roslog; mkdir -p $ROS_LOG_DIR
MAP=${MAP:-arena_hospital_small}
roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=jackal local_planner:=teb \
  map_file:=$MAP tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false > $OUT/roslaunch.log 2>&1 &
LP=$!
for i in $(seq 1 18); do sleep 10; N=$(timeout 8 rostopic echo -n1 /gazebo/model_states/name 2>/dev/null | tr -d '\n'); echo "STAGE t=$((i*10))s n_models=$(echo "$N" | grep -o ' - ' | wc -l) dyn=$(echo "$N" | grep -oE "(jackal|[0-9]+)(-|$)" | tr '\n' ' ' | cut -c1-200)"; done
echo "--- topics"; rostopic list
echo "--- nodes"; rosnode list
echo "--- roslaunch.log tail"; tail -40 $OUT/roslaunch.log | cut -c1-250
kill -INT $LP; sleep 5
