#!/usr/bin/env bash
# HOST script: make $OV/src/* symlinks into the two source trees of the ONE overlay, so the overlay builds the checked-out snapshots
# (user rule 2026-11-06: cmd.txt `sf <sha>` / `scot <sha>` must describe the code that ran). A real directory in the way is an error.
#   link_overlay.sh [--dry]
# Env (all required; build_overlays.sh sets them from scot.env):
#   SF=<simulation_framework tree>   framework packages (planner family, mpc_nav, scot_bench, frontend_msgs, baselines, ...): the list MAP below
#   SCOT_TREE=<SCOT tree>            the method: EVERY package directly under $SCOT_TREE/src (a dir with package.xml; today umap = the SCOT front end,
#                                    scot_static = the static channel's umap_extract); umap and scot_static must be there. A SCOT package with the
#                                    name of a framework package is an error.
#   OV=<overlay workspace>           the overlay dir and its src/ are created when missing (build_overlay.sh runs `catkin init`).
# Links in $OV/src that are not (or no longer) part of the overlay are removed (build_overlay.sh then cleans their build products with
# `catkin clean --orphans`; overlay_stamp.sh refuses a dangling link). Both trees are mounted at their host paths in the container (arena_launch.sh).
# V11=... (the separate v1.1 overlay of the SCOT front end) was removed on 2026-12-03: exit 2.
set -euo pipefail
[[ -n "${V11:-}" ]] && { echo "link_overlay.sh: V11= (the separate SCOT overlay) was removed on 2026-12-03; the SCOT packages are linked into the one overlay from SCOT_TREE" >&2; exit 2; }
SF=${SF:?SF (the simulation_framework tree)}; SCOT_TREE=${SCOT_TREE:?SCOT_TREE (the SCOT tree)}; OV=${OV:?OV (the overlay workspace)}
# overlay package dir -> absolute path of the package
declare -A MAP=()
for k in asr_rapidxml catkin_simple DecompUtil guidance_planner mpc_nav mpc_planner roadmap ros_tools scot_bench frontend_msgs; do MAP[$k]=$SF/src/$k; done
# baselines (2026-12-01, one overlay for every front end): the live DODT / DODT-L / FAPP front ends (src/bf_baselines) and what they need. Linked when the
# third-party repos were fetched (harness/docker/fetch_third_party.sh); BASELINES=0 leaves them out. The paper's batch had them in copies of this overlay.
if [[ ${BASELINES:-1} == 1 && -d $SF/src/onboard_detector && -d $SF/src/FAPP/src/obj_state_msgs ]]; then
  MAP[bf_baselines]=$SF/src/bf_baselines; MAP[onboard_detector]=$SF/src/onboard_detector; MAP[obj_state_msgs]=$SF/src/FAPP/src/obj_state_msgs
  MAP[pointcloud_generator]=$SF/src/pointcloud_generator
fi
for k in "${!MAP[@]}"; do [[ -d ${MAP[$k]} ]] || { echo "missing in tree: ${MAP[$k]}" >&2; exit 1; }; done
# the SCOT tree: every package directly under src/
for p in umap scot_static; do [[ -f $SCOT_TREE/src/$p/package.xml ]] || { echo "missing in the SCOT tree: $SCOT_TREE/src/$p" >&2; exit 1; }; done
for d in "$SCOT_TREE"/src/*/; do
  d=${d%/}; [[ -f $d/package.xml ]] || continue; k=$(basename "$d")
  [[ -n "${MAP[$k]:-}" ]] && { echo "package dir $k is in both trees ($d, ${MAP[$k]})" >&2; exit 1; }
  MAP[$k]=$d
done
[[ "${1:-}" == --dry ]] && { for k in "${!MAP[@]}"; do echo "$OV/src/$k -> ${MAP[$k]}"; done | sort; exit 0; }
mkdir -p "$OV/src"
for l in "$OV"/src/*; do   # links of packages that are not in MAP (deleted packages, the v2 umap's pointcloud_generator path, ...)
  [[ -L $l ]] || continue; k=$(basename "$l")
  [[ -n "${MAP[$k]:-}" ]] || { echo "removing stale link $l -> $(readlink "$l")"; rm "$l"; }
done
for k in "${!MAP[@]}"; do
  if [[ -L $OV/src/$k ]]; then rm "$OV/src/$k"
  elif [[ -e $OV/src/$k ]]; then echo "$OV/src/$k is a real directory, not a link: remove it yourself" >&2; exit 1; fi
  ln -s "${MAP[$k]}" "$OV/src/$k"
done
ls -l "$OV/src"
