#!/usr/bin/env bash
# HOST script: make $OV/src/* symlinks into the simulation_framework git tree, so the overlay builds
# the checked-out snapshot (user rule 2026-11-06: cmd.txt `sf <sha>` must describe the code that ran). A real directory in the way is an error.
#   link_overlay.sh [--dry]
# Env (both required; build_overlays.sh sets them from scot.env):
#   SF=<simulation_framework tree> OV=<overlay workspace>   the overlay dir and its
#       src/ are created when missing (then `catkin init`-free: build_overlay.sh does it).
#   V11=<SCOT v1.1 DOA tree>   v1.1 overlay mode: links ONLY umap -> $V11/src/umap into OV (OV = the v1.1 overlay). The v1.1 `umap`
#       has the name of the v2 package, hence its own overlay (mounted at /v11_ws by arena_launch.sh OVERLAY_V11, built with OV=/v11_ws build_overlay.sh).
set -euo pipefail
SF=${SF:?SF (the simulation_framework tree)}; OV=${OV:?OV (the overlay workspace)}
if [[ -n "${V11:-}" ]]; then
  [[ -d $V11/src/umap ]] || { echo "missing: $V11/src/umap" >&2; exit 1; }
  [[ "${1:-}" == --dry ]] && { echo "$OV/src/umap -> $V11/src/umap"; exit 0; }
  mkdir -p "$OV/src"; ln -sfn "$V11/src/umap" "$OV/src/umap"; ls -l "$OV/src"; exit 0
fi
# overlay package dir -> path inside the tree
declare -A MAP=( [asr_rapidxml]=src/asr_rapidxml [catkin_simple]=src/catkin_simple [DecompUtil]=src/DecompUtil
  [guidance_planner]=src/guidance_planner [mpc_nav]=src/mpc_nav [mpc_planner]=src/mpc_planner [roadmap]=src/roadmap
  [ros_tools]=src/ros_tools [scot_bench]=src/scot_bench [umap]=src/DOA/src/umap )
# baselines (2026-12-01, one overlay for every front end): the live DODT / DODT-L / FAPP front ends (src/bf_baselines) and what they need. Linked when the
# third-party repos were fetched (harness/docker/fetch_third_party.sh); BASELINES=0 leaves them out. The paper's batch had them in copies of this overlay.
if [[ ${BASELINES:-1} == 1 && -d $SF/src/onboard_detector && -d $SF/src/FAPP/src/obj_state_msgs ]]; then
  MAP[bf_baselines]=src/bf_baselines; MAP[onboard_detector]=src/onboard_detector; MAP[obj_state_msgs]=src/FAPP/src/obj_state_msgs
  MAP[pointcloud_generator]=src/DOA/src/pointcloud_generator
fi
for k in "${!MAP[@]}"; do [[ -d $SF/${MAP[$k]} ]] || { echo "missing in tree: ${MAP[$k]}" >&2; exit 1; }; done
[[ "${1:-}" == --dry ]] && { for k in "${!MAP[@]}"; do echo "$OV/src/$k -> $SF/${MAP[$k]}"; done; exit 0; }
mkdir -p "$OV/src"
# a package the tree no longer has (e.g. scot_global_planner, deleted 2026-12-02) leaves its link behind: remove links into $SF that are not in MAP
# (build_overlay.sh then cleans their build products with `catkin clean --orphans`; overlay_stamp.sh refuses a dangling link)
for l in "$OV"/src/*; do
  [[ -L $l ]] || continue; k=$(basename "$l")
  [[ -n "${MAP[$k]:-}" ]] && continue
  [[ $(readlink "$l") == "$SF"/* ]] && { echo "removing stale link $l -> $(readlink "$l")"; rm "$l"; }
done
for k in "${!MAP[@]}"; do
  if [[ -L $OV/src/$k ]]; then rm "$OV/src/$k"
  elif [[ -e $OV/src/$k ]]; then echo "$OV/src/$k is a real directory, not a link: remove it yourself" >&2; exit 1; fi
  ln -s "$SF/${MAP[$k]}" "$OV/src/$k"
done
ls -l $OV/src
