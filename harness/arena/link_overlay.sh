#!/usr/bin/env bash
# HOST script (omen): make ~/SCOT/arena/scot_overlay_ws/src/* symlinks into the simulation_framework git tree, so the overlay builds
# the checked-out snapshot (user rule 2026-11-06: cmd.txt `sf <sha>` must describe the code that ran). The old rsync copies are moved to
# src_copies_<date>/ (outside src/, so catkin does not see them); delete only after the rebuild passed and the user agreed.
#   link_overlay.sh [--dry]
set -euo pipefail
SF=$HOME/SCOT/simulation_framework; OV=$HOME/SCOT/arena/scot_overlay_ws; KEEP=$OV/src_copies_20261106
# overlay package dir -> path inside the tree
declare -A MAP=( [asr_rapidxml]=src/asr_rapidxml [catkin_simple]=src/catkin_simple [DecompUtil]=src/DecompUtil
  [guidance_planner]=src/guidance_planner [mpc_nav]=src/mpc_nav [mpc_planner]=src/mpc_planner [roadmap]=src/roadmap
  [ros_tools]=src/ros_tools [scot_bench]=src/scot_bench [umap]=src/DOA/src/umap )
for k in "${!MAP[@]}"; do [[ -d $SF/${MAP[$k]} ]] || { echo "missing in tree: ${MAP[$k]}" >&2; exit 1; }; done
[[ "${1:-}" == --dry ]] && { for k in "${!MAP[@]}"; do echo "$OV/src/$k -> $SF/${MAP[$k]}"; done; exit 0; }
mkdir -p "$KEEP"
for k in "${!MAP[@]}"; do
  if [[ -L $OV/src/$k ]]; then rm "$OV/src/$k"
  elif [[ -e $OV/src/$k ]]; then [[ -e $KEEP/$k ]] && { echo "$KEEP/$k exists" >&2; exit 1; }; mv "$OV/src/$k" "$KEEP/$k"; fi
  ln -s "$SF/${MAP[$k]}" "$OV/src/$k"
done
ls -l $OV/src
