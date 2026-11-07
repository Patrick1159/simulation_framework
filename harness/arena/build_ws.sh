#!/usr/bin/env bash
# In container (cwd /ws): catkin build the Arena workspace with the Arena poetry venv active (as install2.sh does).
# Usage: build_ws.sh [catkin build args]; env BUILD_TYPE (default: none = upstream behaviour, no CMAKE_BUILD_TYPE).
source /opt/ros/noetic/setup.bash
source /opt/arena_venv/bin/activate
cd /ws
if [ -n "${BUILD_TYPE:-}" ]; then
  catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=$BUILD_TYPE >/dev/null
else
  catkin config --extend /opt/ros/noetic --no-cmake-args >/dev/null
fi
catkin build --no-notify "$@"
echo "catkin build rc=$?"
catkin build --summarize --no-notify 2>&1 | tail -15
