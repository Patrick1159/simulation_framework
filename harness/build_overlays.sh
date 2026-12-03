#!/usr/bin/env bash
# build_overlays.sh: link and build the ONE overlay workspace OVERLAY (mounted at /scot_ws, extends the Arena workspace /ws/devel):
#   framework packages ($SF): planner (T-MPC, acados solver generated first), bridges, adapter, ground-truth front end, frontend_msgs, and the live
#   DODT / DODT-L / FAPP front ends (src/bf_baselines, onboard_detector, obj_state_msgs, pointcloud_generator);
#   SCOT packages ($SCOT_TREE, the commit of harness/trees.lock): umap (the SCOT front end) and scot_static (the static channel's umap_extract).
# Needs harness/scot.env (copy of scot.env.example), the trees of fetch_trees.sh and a built Arena workspace. Each step is one
# arena_launch.sh `job` in the foreground; its cmd.txt and run.log are in $RUNS_DIR/build-<step>-<time>/.
# (Until 2026-12-03 there were two overlays, OVERLAY and OVERLAY_V11; OVERLAY_V11 / SCOT_FE still set = exit 2.)
set -euo pipefail
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$H/scot.env}; [ -f "$CFG" ] || { echo "missing $CFG (cp $H/scot.env.example $H/scot.env and edit)" >&2; exit 2; }

. "$CFG"
[ -n "${OVERLAY_V11:-}${SCOT_FE:-}" ] && { echo "OVERLAY_V11 / SCOT_FE were removed on 2026-12-03 (one overlay, one SCOT tree): delete them from $CFG and set SCOT_TREE (see harness/scot.env.example)" >&2; exit 2; }
SCOT_TREE=${SCOT_TREE:?SCOT_TREE (scot.env)}
export SF OVERLAY SCOT_TREE RUNS_DIR ARENA_WS ARENA_ROOT IMG SCOT_ENV=$CFG
L=$H/arena/arena_launch.sh; T=$(date +%Y%m%d-%H%M%S); mkdir -p "$RUNS_DIR" "$OVERLAY"
[ -d "$SCOT_TREE/src/umap" ] && [ -d "$SCOT_TREE/src/scot_static" ] && [ -d "$SF/src/onboard_detector" ] || { echo "run harness/fetch_trees.sh first (SCOT_TREE=$SCOT_TREE)" >&2; exit 2; }
SF=$SF SCOT_TREE=$SCOT_TREE OV=$OVERLAY bash "$H/arena/link_overlay.sh" >/dev/null
FG=1 bash "$L" job "build-solver-$T" "WS=$SF BUILD=0 bash /docker/select_planner.sh tmpc"
FG=1 bash "$L" job "build-overlay-$T" "cd /scot_ws && bash /scripts/build_overlay.sh"
echo "overlay built: $OVERLAY ($(sed -n 's/^stamp: //p' "$OVERLAY/BUILT_FROM.txt"); $(sed -n 's/^scot /scot /p' "$OVERLAY/BUILT_FROM.txt"))"
