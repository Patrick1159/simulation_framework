#!/usr/bin/env bash
# Run INSIDE the scot-arena container (arena_launch.sh job <id> "bash /scripts/scot/static_low_obstacle_test.sh"): own roscore (port 11512),
# costmap_2d_node with /scripts/arena_static_costmap.yaml (robot frame replaced by the test's base_link), then static_low_obstacle_test.py.
set -uo pipefail
export ROS_MASTER_URI=http://localhost:11512
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash
roscore -p 11512 > /tmp/roscore_slo.log 2>&1 &
RC=$!; sleep 4
rosparam set use_sim_time false
rosparam load /scripts/arena_static_costmap.yaml /static_costmap/costmap_node/costmap
rosparam set /static_costmap/costmap_node/costmap/robot_base_frame base_link
rosrun costmap_2d costmap_2d_node __name:=costmap_node __ns:=static_costmap > /tmp/costmap_slo.log 2>&1 &
CM=$!; sleep 4
/opt/arena_venv/bin/python3 /scripts/scot/static_low_obstacle_test.py
RES=$?
kill $CM $RC 2>/dev/null; sleep 1
[[ $RES == 0 ]] || { echo "--- costmap log tail"; tail -15 /tmp/costmap_slo.log; }
exit $RES
