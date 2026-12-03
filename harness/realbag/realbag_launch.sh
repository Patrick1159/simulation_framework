#!/usr/bin/env bash
# realbag_launch.sh <run-id> <realbag_run.sh args...>   -- the host entry of a real-bag run: one bag through one arm, scored.
#   e.g. realbag_launch.sh rb-scot-dev-20261204 --arm scot --bag multi_3_occlusion
#        realbag_launch.sh rb-dodt-dev-20261204 --arm dodt --bag multi_3_occlusion
# Starts `arena_launch.sh job <run-id> bash $SF/harness/realbag/realbag_run.sh <args>` (tmux window in $TMUX_SESSION, $RUNS_DIR/<run-id>/
# with cmd.txt + run.log, like every run; FG=1 = foreground, as realbag_sweep.sh uses it). The framework tree is mounted read-only
# (SF_MODE=ro unless set). The run waits for the 1-up lock $RUNS_DIR/.gazebo_1up.lock inside its container (realbag_run.sh).
# Host paths from harness/scot.env (or SCOT_ENV), as arena_launch.sh; REALBAG_DIR (required) holds <bag>.bag and gt/ (the GT files listed
# in harness/realbag/gt.sha256) and is mounted read-only at /bags by arena_launch.sh. Checks before starting: the bag and gt/ exist, and the
# overlay was built from the two trees as they are now (overlay_stamp.sh, the check arena_launch.sh does for `scot` runs).
# Run options: harness/realbag/realbag_run.sh header. Outputs and how to read them: harness/realbag/README.md.
set -euo pipefail
R=${1:?usage: realbag_launch.sh <run-id> <realbag_run.sh args...>}; shift
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
CFG=${SCOT_ENV:-$(dirname "$H")/scot.env}
[ -f "$CFG" ] || { echo "missing $CFG: copy harness/scot.env.example to harness/scot.env and edit (or set SCOT_ENV)" >&2; exit 2; }
. "$CFG"
SF=${SF:?SF (scot.env)}; OVERLAY=${OVERLAY:?OVERLAY (scot.env)}; REALBAG_DIR=${REALBAG_DIR:?REALBAG_DIR (scot.env): the dir with <bag>.bag and gt/}
LAUNCH=$SF/harness/arena/arena_launch.sh
grep -q REALBAG_DIR "$LAUNCH" || { echo "$LAUNCH does not mount REALBAG_DIR at /bags yet (harness/realbag/README.md, 'Bag mount')" >&2; exit 2; }
BAG=""; a=("$@"); for i in "${!a[@]}"; do [ "${a[$i]}" = --bag ] && BAG=${a[$((i + 1))]:-}; done
[ -n "$BAG" ] || { echo "--bag <name> is required" >&2; exit 2; }
[ -f "$REALBAG_DIR/$BAG.bag" ] || { echo "no bag $REALBAG_DIR/$BAG.bag" >&2; exit 2; }
[ -d "$REALBAG_DIR/gt" ] || { echo "no GT dir $REALBAG_DIR/gt (files of harness/realbag/gt.sha256)" >&2; exit 2; }
SF=$SF RUN_DIR=/runs/$R bash "$H/realbag_run.sh" --dry-run "$@" > /dev/null   # argument errors before a run dir and a container exist
CUR=$(SF=$SF bash "$SF/harness/arena/overlay_stamp.sh" "$OVERLAY") || { echo "overlay_stamp.sh failed for $OVERLAY" >&2; exit 2; }
BUILT="$(sed -n 's/^stamp: //p' "$OVERLAY/BUILT_FROM.txt" 2>/dev/null || true)"
[ "$CUR" = "$BUILT" ] || { echo "STALE_OVERLAY: build inputs of $OVERLAY are [$CUR], overlay was built from [$BUILT]; rebuild: bash $SF/harness/build_overlays.sh" >&2; exit 2; }
SF_MODE=${SF_MODE:-ro} exec bash "$LAUNCH" job "$R" bash "$SF/harness/realbag/realbag_run.sh" "$@"
