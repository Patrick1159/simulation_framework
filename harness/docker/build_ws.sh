#!/usr/bin/env bash
# Run inside the scot:noetic container: switch packages to ROS1, generate the MPC solver, catkin build.
# Usage: build_ws.sh [catkin build args...]
set -eo pipefail
source /opt/ros/noetic/setup.bash
cd /ws/src
for d in mpc_planner ros_tools guidance_planner pedestrian_simulator; do
  (cd $d && python3 switch_to_ros.py 1 >/dev/null) && echo "ros1: $d"
done
(cd mpc_planner && $MPC_PY mpc_planner_jackalsimulator/scripts/generate_jackalsimulator_solver.py) 2>&1 | tail -15
cd /ws
catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 >/dev/null
# Other robots' planners need their own solver generation; SCOT only uses mpc_planner_jackalsimulator.
catkin config --skiplist mpc_planner_dingo mpc_planner_jackal mpc_planner_rosnavigation >/dev/null
catkin build --no-status --summarize "$@"
