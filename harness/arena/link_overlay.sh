#!/usr/bin/env bash
# HOST script (omen): make ~/SCOT/arena/scot_overlay_ws/src/* symlinks into the simulation_framework git tree, so the overlay builds
# the checked-out snapshot (user rule 2026-11-06: cmd.txt `sf <sha>` must describe the code that ran). The old rsync copies are moved to
# src_copies_<date>/ (outside src/, so catkin does not see them); delete only after the rebuild passed and the user agreed.
#   link_overlay.sh [--dry]
# Env (defaults = the main tree and overlay, unchanged):
#   SF=<simulation_framework tree> OV=<overlay workspace>   another tree / overlay (e.g. SF=~/SCOT/v11a_ws OV=~/SCOT/arena/scot_overlay_ws_v11a); the overlay dir and its
#       src/ are created when missing (then `catkin init`-free: build_overlay.sh does it). scot_global_planner is linked when the tree has it.
#   V11=<SCOT v1.1 DOA tree> (e.g. ~/SCOT/v11_ws/src/DOA)   v1.1 overlay mode: links ONLY umap -> $V11/src/umap into OV (use OV=~/SCOT/arena/scot_overlay_ws_v11). The v1.1 `umap`
#       has the name of the v2 package, hence its own overlay (mounted at /v11_ws by arena_launch.sh OVERLAY_V11, built with OV=/v11_ws build_overlay.sh).
set -euo pipefail
SF=${SF:-$HOME/SCOT/simulation_framework}; OV=${OV:-$HOME/SCOT/arena/scot_overlay_ws}; KEEP=$OV/src_copies_20261106
if [[ -n "${V11:-}" ]]; then
  [[ -d $V11/src/umap ]] || { echo "missing: $V11/src/umap" >&2; exit 1; }
  [[ "${1:-}" == --dry ]] && { echo "$OV/src/umap -> $V11/src/umap"; exit 0; }
  mkdir -p "$OV/src"; ln -sfn "$V11/src/umap" "$OV/src/umap"; ls -l "$OV/src"; exit 0
fi
# overlay package dir -> path inside the tree
declare -A MAP=( [asr_rapidxml]=src/asr_rapidxml [catkin_simple]=src/catkin_simple [DecompUtil]=src/DecompUtil
  [guidance_planner]=src/guidance_planner [mpc_nav]=src/mpc_nav [mpc_planner]=src/mpc_planner [roadmap]=src/roadmap
  [ros_tools]=src/ros_tools [scot_bench]=src/scot_bench [umap]=src/DOA/src/umap )
[[ -d $SF/src/scot_global_planner ]] && MAP[scot_global_planner]=src/scot_global_planner
# baselines (2026-12-01, one overlay for every front end): the live DODT / DODT-L / FAPP front ends (src/bf_baselines) and what they need. Linked when the
# third-party repos were fetched (harness/docker/fetch_third_party.sh); BASELINES=0 leaves them out. The paper's batch had them in copies of this overlay.
if [[ ${BASELINES:-1} == 1 && -d $SF/src/onboard_detector && -d $SF/src/FAPP/src/obj_state_msgs ]]; then
  MAP[bf_baselines]=src/bf_baselines; MAP[onboard_detector]=src/onboard_detector; MAP[obj_state_msgs]=src/FAPP/src/obj_state_msgs
  MAP[pointcloud_generator]=src/DOA/src/pointcloud_generator
fi
for k in "${!MAP[@]}"; do [[ -d $SF/${MAP[$k]} ]] || { echo "missing in tree: ${MAP[$k]}" >&2; exit 1; }; done
[[ "${1:-}" == --dry ]] && { for k in "${!MAP[@]}"; do echo "$OV/src/$k -> $SF/${MAP[$k]}"; done; exit 0; }
mkdir -p "$KEEP" "$OV/src"
for k in "${!MAP[@]}"; do
  if [[ -L $OV/src/$k ]]; then rm "$OV/src/$k"
  elif [[ -e $OV/src/$k ]]; then [[ -e $KEEP/$k ]] && { echo "$KEEP/$k exists" >&2; exit 1; }; mv "$OV/src/$k" "$KEEP/$k"; fi
  ln -s "$SF/${MAP[$k]}" "$OV/src/$k"
done
ls -l $OV/src
