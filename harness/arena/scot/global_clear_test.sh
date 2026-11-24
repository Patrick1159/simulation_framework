#!/usr/bin/env bash
# Inside the container (arena_launch.sh job <id> 'bash /scripts/global_clear_test.sh'): node-level test of the obstacle-layer clear, no Gazebo.
# roscore + map_server (Arena map_empty) + static tf map -> scot_disc/base_link (6,6) + arena_global_path.launch, then global_clear_test.py. Needs the overlay with scot_global_planner.
set -u
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /scot_ws/devel/setup.bash
MAP=${MAP:-/ws/src/arena/simulation-setup/worlds/map_empty/map/map.yaml}
roscore > /tmp/roscore.log 2>&1 &
for i in $(seq 1 50); do rostopic list > /dev/null 2>&1 && break; sleep 0.2; done
rosparam set use_sim_time false
rosrun map_server map_server $MAP > /tmp/map_server.log 2>&1 &
rosrun tf2_ros static_transform_publisher 6 6 0 0 0 0 map scot_disc/base_link > /tmp/tf.log 2>&1 &
roslaunch /scripts/arena_global_path.launch > /tmp/gp.log 2>&1 &
for i in $(seq 1 100); do rosservice list 2>/dev/null | grep -q clear_obstacle_layers && break; sleep 0.3; done
sleep 3
timeout 120 /opt/arena_venv/bin/python3 /scripts/global_clear_test.py; RC=$?
echo "TEST_RC=$RC"
[ $RC -ne 0 ] && { tail -20 /tmp/gp.log; }
kill %1 %2 %3 %4 2>/dev/null; exit $RC
