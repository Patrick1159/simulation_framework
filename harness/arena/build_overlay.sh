#!/usr/bin/env bash
# In container (scot-arena:noetic): build the SCOT overlay workspace /scot_ws on top of the Arena workspace /ws.
# Only SCOT packages (umap, mpc_planner family + generated tmpc solver, mpc_nav, scot_bench, ros_tools, ...);
# NOT pedestrian_simulator / pedsim_original (package-name clash with Arena's pedsim_ros).
# Since 2026-11-06 /scot_ws/src/* are SYMLINKS into the simulation_framework git tree (link_overlay.sh), which is mounted at its host
# path ($SF); the overlay therefore builds exactly the checked-out snapshot. The solver (git-ignored, generated code) is produced by
# `WS=$SF BUILD=0 select_planner.sh tmpc` BEFORE this build. Writes /scot_ws/BUILT_FROM.txt (sf/doa sha, dirty state, planner).
# OV=/v11_ws (env): build the SCOT v1.1 overlay instead (arena_launch.sh OVERLAY_V11; src/umap -> the v1.1 DOA tree, mounted at its host path = $V11_TREE). It extends /ws/devel only
# (NOT /scot_ws: its `umap` is the v1.1 package and must be built without the v2 one in the environment).
# `stamp:` in BUILT_FROM.txt = overlay_stamp.sh of the overlay (hash of the build-input files only, see there); sf/doa/v11 sha and dirty lines are informational.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
if [[ "${OV:-/scot_ws}" == /v11_ws ]]; then
  : "${V11_TREE:?V11_TREE not set (start via arena_launch.sh with OVERLAY_V11=...)}"
  cd /v11_ws
  for l in src/*; do [[ -L $l ]] || { echo "src/$(basename $l) is not a symlink" >&2; exit 2; }; done
  [[ -d .catkin_tools ]] || catkin init
  catkin config --extend /ws/devel --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 >/dev/null
  catkin build --no-status --summarize "$@"
  SHA=$(git -C $V11_TREE rev-parse HEAD); ST=$(git -C $V11_TREE status --porcelain)
  { echo "built $(date -u +%FT%TZ)"; echo "v11 tree $V11_TREE"; echo "v11 sha $SHA"; echo "dirty_lines $(printf '%s' "$ST" | grep -c .)"; [[ -n "$ST" ]] && printf '%s\n' "$ST"
    echo "stamp: $(env -u SF bash /scripts/overlay_stamp.sh /v11_ws)"; } > /v11_ws/BUILT_FROM.txt
  cat /v11_ws/BUILT_FROM.txt
  exit 0
fi
: "${SF:?SF (simulation_framework path) not set; start via arena_launch.sh}"
cd /scot_ws
for l in src/*; do [[ -L $l ]] || { echo "src/$(basename $l) is not a symlink into $SF (run link_overlay.sh)" >&2; exit 2; }; done
catkin config --extend /ws/devel --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 >/dev/null
catkin config --skiplist mpc_planner_dingo mpc_planner_jackal mpc_planner_rosnavigation >/dev/null
catkin clean -y --orphans   # build products of packages link_overlay.sh no longer links
catkin build --no-status --summarize "$@"
# build stamp: hash of the build inputs the binaries were built from (arena_launch.sh recomputes it before every scot run and refuses to start on a mismatch)
SFSHA=$(git -C $SF rev-parse HEAD); DOASHA=$(git -C $SF/src/DOA rev-parse HEAD)
DIRTY=$( (git -C $SF status --porcelain; git -C $SF/src/DOA status --porcelain) )
{ echo "built $(date -u +%FT%TZ)"; echo "sf $SFSHA"; echo "doa $DOASHA"; echo "planner $(cat $SF/.planner_config 2>/dev/null)"
  echo "dirty_lines $(printf '%s' "$DIRTY" | grep -c .)"; [[ -n "$DIRTY" ]] && printf '%s\n' "$DIRTY"
  echo "stamp: $(bash /scripts/overlay_stamp.sh /scot_ws)"; } > /scot_ws/BUILT_FROM.txt
cat /scot_ws/BUILT_FROM.txt
