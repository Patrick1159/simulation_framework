#!/usr/bin/env bash
# build_overlays.sh: link and build the two overlay workspaces on top of the Arena workspace (both extend /ws/devel):
#   OVERLAY      planner (T-MPC, acados solver generated first), bridges, static channel (v2 umap), ground-truth front end, and the live
#                DODT / DODT-L / FAPP front ends (src/bf_baselines, onboard_detector, obj_state_msgs, pointcloud_generator)
#   OVERLAY_V11  the SCOT front end of the paper (its own `umap` package; same name as the v2 one, hence a separate overlay)
# Needs harness/scot.env (copy of scot.env.example), the trees of fetch_trees.sh and a built Arena workspace. Each step is one
# arena_launch.sh `job` in the foreground; its cmd.txt and run.log are in $RUNS_DIR/build-<step>-<time>/.
set -euo pipefail
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$H/scot.env}; [ -f "$CFG" ] || { echo "missing $CFG (cp $H/scot.env.example $H/scot.env and edit)" >&2; exit 2; }
. "$CFG"; export SF OVERLAY OVERLAY_V11 SCRIPTS RUNS_DIR ARENA_WS ARENA_ROOT IMG SCOT_ENV=$CFG
L=$H/arena/arena_launch.sh; T=$(date +%Y%m%d-%H%M%S); mkdir -p "$RUNS_DIR" "$OVERLAY" "$OVERLAY_V11"
[ -d "$SCOT_FE/src/umap" ] && [ -d "$SF/src/DOA/src/umap" ] && [ -d "$SF/src/onboard_detector" ] || { echo "run harness/fetch_trees.sh first" >&2; exit 2; }
SF=$SF OV=$OVERLAY bash "$H/arena/link_overlay.sh" >/dev/null
FG=1 bash "$L" job "build-solver-$T" "WS=$SF BUILD=0 bash /docker/select_planner.sh tmpc"
FG=1 bash "$L" job "build-main-$T" "cd /scot_ws && bash /scripts/build_overlay.sh"
V11=$SCOT_FE OV=$OVERLAY_V11 bash "$H/arena/link_overlay.sh" >/dev/null
FG=1 bash "$L" job "build-scotfe-$T" "OV=/v11_ws bash /scripts/build_overlay.sh"
echo "overlays built: $OVERLAY ($(sed -n 's/^stamp: //p' $OVERLAY/BUILT_FROM.txt)), $OVERLAY_V11 ($(sed -n 's/^stamp: //p' $OVERLAY_V11/BUILT_FROM.txt))"
