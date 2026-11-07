#!/usr/bin/env bash
# In container (scot-arena:noetic): build the SCOT overlay workspace /scot_ws on top of the Arena workspace /ws.
# Only SCOT packages (umap, mpc_planner family + generated tmpc solver, mpc_nav, scot_bench, ros_tools, ...);
# NOT pedestrian_simulator / pedsim_original (package-name clash with Arena's pedsim_ros).
# Since 2026-11-06 /scot_ws/src/* are SYMLINKS into the simulation_framework git tree (link_overlay.sh), which is mounted at its host
# path ($SF); the overlay therefore builds exactly the checked-out snapshot. The solver (git-ignored, generated code) is produced by
# `WS=$SF BUILD=0 select_planner.sh tmpc` BEFORE this build. Writes /scot_ws/BUILT_FROM.txt (sf/doa sha, dirty state, planner).
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
: "${SF:?SF (simulation_framework path) not set; start via arena_launch.sh}"
cd /scot_ws
for l in src/*; do [[ -L $l ]] || { echo "src/$(basename $l) is not a symlink into $SF (run link_overlay.sh)" >&2; exit 2; }; done
catkin config --extend /ws/devel --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 >/dev/null
catkin config --skiplist mpc_planner_dingo mpc_planner_jackal mpc_planner_rosnavigation >/dev/null
catkin build --no-status --summarize "$@"
# build stamp: what the binaries were built from (arena_launch.sh compares it with the tree before every run)
SFSHA=$(git -C $SF rev-parse HEAD); DOASHA=$(git -C $SF/src/DOA rev-parse HEAD)
DIRTY=$( (git -C $SF status --porcelain; git -C $SF/src/DOA status --porcelain) )
{ echo "built $(date -u +%FT%TZ)"; echo "sf $SFSHA"; echo "doa $DOASHA"; echo "planner $(cat $SF/.planner_config 2>/dev/null)"
  echo "dirty_lines $(printf '%s' "$DIRTY" | grep -c .)"; [[ -n "$DIRTY" ]] && printf '%s\n' "$DIRTY"
  echo "stamp: $SFSHA $DOASHA $( (git -C $SF status --porcelain; git -C $SF/src/DOA status --porcelain) | md5sum | cut -c1-12)"; } > /scot_ws/BUILT_FROM.txt
cat /scot_ws/BUILT_FROM.txt
