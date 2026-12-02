#!/usr/bin/env bash
# mini_batch.sh: a few-minute version of the paper's closed-loop batch. Runs scenes of mini_scenes.txt with the five perception front
# ends (camera-limited ground truth, SCOT, DODT, DODT-L, FAPP), one episode at a time, computes the metrics and prints a table next to
# the values of the same episodes in the paper's batch (expected_mini.csv).
#   mini_batch.sh [--scenes N|all] [--fe gt,scot,dodt,dodtl,fapp] [--tag TAG] [--dry]
#     --scenes 1 (default) = the first scene of mini_scenes.txt; all = the three scenes (one per difficulty tertile)
#     --fe     front ends to run (default all five)
#     --tag    suffix of the run ids (default the current time); --dry prints the commands only
# Time: one episode takes about 100-115 s on the paper's machine (RTX 4070 laptop, RENDER=gpu; median of the batch, metrics included),
# so the default (1 scene x 5 front ends) takes about 10 minutes and `--fe gt,scot` about 4.
# Needs harness/scot.env, the built Arena workspace and both overlays (harness/build_overlays.sh), the assets (harness/fetch_assets.sh).
# Per episode: $RUNS_DIR/mini-<tag>-<scene>-<fe>/ with cmd.txt, run.log, data/... (bag + metrics) and episode/ (planning_metrics.json,
# tracking_metrics.json, coverage.json). Like the batch (retry_rule.sh): a failure before GO with `FATAL: scene spawn failed` or a ROS transport error is retried once, nothing else; one simulation at
# a time (flock on $RUNS_DIR/.gazebo_1up.lock), because parallel runs change the planner's solve time.
set -uo pipefail
B=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); H=$(cd "$B/../.." && pwd)
CFG=${SCOT_ENV:-$H/scot.env}; [ -f "$CFG" ] || { echo "missing $CFG (cp $H/scot.env.example $H/scot.env and edit)" >&2; exit 2; }
. "$CFG"; export SF OVERLAY OVERLAY_V11 SCRIPTS RUNS_DIR ARENA_WS ARENA_ROOT IMG RENDER SCOT_ENV=$CFG
NS=1; FES=gt,scot,dodt,dodtl,fapp; TAG=$(date +%Y%m%d%H%M); DRY=0
while [ $# -gt 0 ]; do case "$1" in --scenes) NS=$2; shift 2;; --fe) FES=$2; shift 2;; --tag) TAG=$2; shift 2;; --dry) DRY=1; shift;;
  *) sed -n '2,9p' "$0"; exit 2;; esac; done
. "$H/arena/retry_rule.sh"; SPAWN_FAIL=0; RETRIES=0
L=$H/arena/arena_launch.sh; P=$H/arena/post_queue.sh
V11="--v11-arg frontend:=segfirst --v11-arg dyntest_confirm_m:=1 --v11-arg dyntest_confirm_n:=1 --v11-arg legacy_dyntest:=true \
--v11-arg appearance_backbone:=dinov2_vits14 --v11-arg legacy_udepth_thresh:=false --v11-arg umap_visualize:=false --v11-arg masktrack_diag_dump:=false"
fe_args() { case $1 in gt) echo "--frontend gt --rec-rgb";; scot) echo "--frontend v11velrm $V11";; dodt|dodtl|fapp) echo "--frontend $1";;
  *) echo "unknown front end $1" >&2; return 1;; esac; }
mapfile -t SC < <(grep -v '^#' "$B/mini_scenes.txt" | grep .)
[ "$NS" = all ] && NS=${#SC[@]}
run1() {   # run1 <id> <args...>: one episode in the foreground, exit code on stdout
  FG=1 flock "$RUNS_DIR/.gazebo_1up.lock" bash "$L" scot "$@" >/dev/null 2>&1; echo $?; }
IDS=()
mkdir -p "$RUNS_DIR"
for ((i = 0; i < NS; i++)); do
  read -r stag args <<< "${SC[$i]}"
  for fe in ${FES//,/ }; do
    id=mini-$TAG-$stag-$fe; fa=$(fe_args $fe) || exit 2
    if [ $DRY = 1 ]; then echo "$L scot $id $args $fa --no-process"; continue; fi
    echo "[$(date +%T)] $id"
    ec=$(run1 $id $args $fa --no-process)
    [ "$ec" != 0 ] && spawn_failed "$RUNS_DIR/$id/run.log" && SPAWN_FAIL=$((SPAWN_FAIL + 1))
    if retry_rule "$RUNS_DIR/$id/run.log" "$ec"; then echo "  exit $ec (transient start-up failure), retry as ${id}r"; RETRIES=$((RETRIES + 1)); id=${id}r; ec=$(run1 $id $args $fa --no-process)
      [ "$ec" != 0 ] && spawn_failed "$RUNS_DIR/$id/run.log" && SPAWN_FAIL=$((SPAWN_FAIL + 1)); fi
    [ "$ec" = 0 ] || { echo "  FAILED: exit $ec, see $RUNS_DIR/$id/run.log"; IDS+=("$id"); continue; }
    POST_CPUSET=none bash "$P" --once "$id" >/dev/null 2>&1
    d=$(ls -d "$RUNS_DIR/$id"/data/*/*/run_* 2>/dev/null | head -1); E=$RUNS_DIR/$id/episode; mkdir -p "$E"
    for f in planning_metrics.json tracking_metrics.json; do [ -f "$d/$f" ] && cp "$d/$f" "$E/"; done
    rel=${d#$RUNS_DIR/}
    FG=1 bash "$L" job "post-cov-$id" "\$SCOT_PY /scripts/batch/coverage.py /runs/$rel /runs/$id/episode/coverage.json" >/dev/null 2>&1
    IDS+=("$id")
  done
done
[ $DRY = 1 ] && exit 0
trap 'echo "spawn_failures=$SPAWN_FAIL retries=$RETRIES" | tee -a "$RUNS_DIR/mini-$TAG-summary.txt"' EXIT
python3 "$B/mini_summary.py" "$RUNS_DIR" "$B/expected_mini.csv" "${IDS[@]}" | tee "$RUNS_DIR/mini-$TAG-summary.txt"
