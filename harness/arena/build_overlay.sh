#!/usr/bin/env bash
# In container (scot-arena:noetic): build the ONE overlay workspace /scot_ws on top of the Arena workspace /ws.
# Packages: the framework's (mpc_planner family + generated tmpc solver, mpc_nav, scot_bench, frontend_msgs, ros_tools, baselines, ...) and the SCOT
# tree's (umap = SCOT front end, scot_static = static channel); NOT pedestrian_simulator / pedsim_original (package-name clash with Arena's pedsim_ros).
# /scot_ws/src/* are SYMLINKS (link_overlay.sh) into the simulation_framework tree ($SF) and the SCOT tree ($SCOT_TREE), both mounted at their host
# paths (arena_launch.sh); the overlay therefore builds exactly the checked-out snapshots. The solver (git-ignored, generated code) is produced by
# `WS=$SF BUILD=0 select_planner.sh tmpc` BEFORE this build. Writes /scot_ws/BUILT_FROM.txt: sf / scot sha, dirty state of both, planner, the link
# target of every package (`link <pkg> <target>`), and `stamp:` = overlay_stamp.sh of the overlay (hash of the build-input files only, see there;
# arena_launch.sh recomputes it before every scot run and refuses to start on a mismatch); the sha and dirty lines are informational.
# A package whose link target changed since the last build (e.g. `umap` was the v2 package of src/DOA until 2026-12-03) is `catkin clean`ed first,
# so no build products of the other source survive.
# OV=/v11_ws (the separate SCOT overlay) was removed on 2026-12-03: exit 2.
set -eo pipefail
[[ "${OV:-/scot_ws}" == /scot_ws ]] || { echo "build_overlay.sh: OV=${OV} is no longer supported (2026-12-03: one overlay /scot_ws holds the SCOT packages too)" >&2; exit 2; }
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
: "${SF:?SF (simulation_framework path) not set; start via arena_launch.sh}"
: "${SCOT_TREE:?SCOT_TREE (SCOT tree path) not set; start via arena_launch.sh}"
cd /scot_ws
for l in src/*; do
  [[ -L $l ]] || { echo "$l is not a symlink (run link_overlay.sh)" >&2; exit 2; }
  [[ -e $l ]] || { echo "$l -> $(readlink $l) is dangling (tree not mounted, or link_overlay.sh not run for this SF / SCOT_TREE)" >&2; exit 2; }
done
[[ -d .catkin_tools ]] || catkin init
catkin config --extend /ws/devel --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 >/dev/null
catkin config --skiplist mpc_planner_dingo mpc_planner_jackal mpc_planner_rosnavigation >/dev/null
catkin clean -y --orphans   # build products of packages link_overlay.sh no longer links
if [[ -f BUILT_FROM.txt ]]; then   # same package name, other source (link target changed): clean that package
  if grep -q '^link ' BUILT_FROM.txt; then
    while read -r _ k old; do
      [[ -L src/$k && -d build/$k ]] || continue; new=$(readlink src/$k)
      [[ "$new" == "$old" ]] || { echo "link target of $k changed ($old -> $new): catkin clean $k"; catkin clean -y "$k"; }
    done < <(grep '^link ' BUILT_FROM.txt)
  else   # overlay built before 2026-12-03 (no link lines): umap was the v2 package, pointcloud_generator its copy in src/DOA
    for k in umap pointcloud_generator; do [[ -d build/$k ]] && { echo "overlay built from the old layout: catkin clean $k"; catkin clean -y "$k"; }; done
  fi
fi
catkin build --no-status --summarize "$@"
SFSHA=$(git -C $SF rev-parse HEAD); SCOTSHA=$(git -C $SCOT_TREE rev-parse HEAD)
DIRTY_SF=$(git -C $SF status --porcelain); DIRTY_SCOT=$(git -C $SCOT_TREE status --porcelain)
{ echo "built $(date -u +%FT%TZ)"; echo "sf $SFSHA"; echo "scot $SCOTSHA ($SCOT_TREE)"; echo "planner $(cat $SF/.planner_config 2>/dev/null)"
  echo "dirty_lines sf $(printf '%s' "$DIRTY_SF" | grep -c .) scot $(printf '%s' "$DIRTY_SCOT" | grep -c .)"
  [[ -n "$DIRTY_SF" ]] && sed 's/^/sf: /' <<< "$DIRTY_SF"; [[ -n "$DIRTY_SCOT" ]] && sed 's/^/scot: /' <<< "$DIRTY_SCOT"
  for l in src/*; do echo "link $(basename $l) $(readlink $l)"; done
  echo "stamp: $(bash /scripts/overlay_stamp.sh /scot_ws)"; } > /scot_ws/BUILT_FROM.txt
cat /scot_ws/BUILT_FROM.txt
