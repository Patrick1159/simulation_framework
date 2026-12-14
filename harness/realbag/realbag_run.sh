#!/usr/bin/env bash
# realbag_run.sh --arm scot|dodt|dodtl|fapp --bag <name> [options]  -- runs INSIDE scot-arena:noetic (started by realbag_launch.sh through
# `arena_launch.sh job`): replays one real-robot bag through one arm, converts its tracks to the scorer format and scores them.
#   --bag <name>          /bags/<name>.bag (REALBAG_DIR mounted at /bags); <name> is also the key of the GT files and of the static camera
#                         pose (src/bf_baselines/config/realbag_floor_calib.yaml): multi_3_occlusion (dev bag), multi_2, occlusion, pure_transverse_1
#   --rate <r>            rosbag play rate; default scot 0.04, baselines 0.25
# SCOT arm (scot_replay.sh; launch = the SCOT tree's realbag.launch with its defaults):
#   --params <yaml>       rosparam load before the launch (node private params, e.g. segfirst_node: {v_min: 2}); repeatable, loaded in order.
#                         The file must lie inside this repository (a relative path is relative to harness/realbag): only the trees have
#                         the same path on the host and in the container
#                         (the box-tracker ablation: segfirst_node: {tracker: box, box_vel: kf})
#   --scot-arg K:=V        extra argument of the SCOT tree's realbag.launch (EXTRA_LARGS); repeatable. roslaunch ignores a name the launch does not declare
# Baseline arms (bf_replay.sh, one pass = one arm; launch = src/bf_baselines/launch/{dodt,fapp}_realbag.launch):
#   --extra <yaml|none>   dodt/dodtl: the DODT override (BF_DODT_EXTRA), default config/dodt.yaml (dodt) or config/dodtl.yaml (dodtl);
#                         fapp: the mot_mapping override (BF_MAP_EXTRA), default config/fapp_map.yaml. It REPLACES the default:
#                         write a complete override; `none` = bf_extra_none.yaml (untuned base)
#   --pcgen-extra <yaml|none>  fapp: the point-cloud front-end override (BF_PCGEN_EXTRA), default config/fapp_pcgen.yaml
#   --yolo-conf <c>       dodtl: YOLO ~conf_thresh (BF_YOLO_CONF; default = the launch's 0.65)
#   --yolo-device cpu|cuda  dodtl: YOLO ~device (BF_YOLO_DEVICE; default = the launch's cpu)
#   --nofix               raw mocap camera pose instead of the static pose (BF_NOFIX=1)
# General:
#   --out <dir>           output dir (default $RUN_DIR/out); must not hold results
#   --dry-run             print the resolved settings and the commands, run nothing (no lock, no ROS)
# Relative yaml paths are relative to this directory (harness/realbag/).
# Env: RB_BAGS (default /bags), RB_GT (default $RB_BAGS/gt), RB_LOCK (default /runs/.gazebo_1up.lock = $RUNS_DIR/.gazebo_1up.lock on the
#   host, the 1-up lock of the Arena batches; empty = no lock), SF / SCOT_TREE (set by arena_launch.sh; SF defaults to this tree).
# Writes $RUN_DIR/realbag.txt (resolved settings), <out>/ (replay outputs, scorer/<arm>.csv), $RUN_DIR/score.json (all frames) and
# $RUN_DIR/score_manual.json (--manual windows; equal to score.json on bags without manual windows); prints `SCORE {json}`.
# Exit: the replay's status; 3 = replay ok but conversion or scoring failed.
set -uo pipefail
H=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
SF=${SF:-$(cd "$H/../.." && pwd)}
ARM=""; BAG=""; RATE_ARG=""; PARAMS=(); SARGS=(); EXTRA=""; PCGEN=""; YCONF=""; YDEV=""; NOFIX=0; OUT=""; DRY=0
die() { echo "realbag_run.sh: $*" >&2; exit 2; }
res() {   # resolve a yaml argument: none -> bf_extra_none.yaml; relative -> relative to harness/realbag
  case $1 in none) echo "$SF/src/bf_baselines/config/bf_extra_none.yaml";; /*) echo "$1";; *) echo "$H/$1";; esac; }
while [ $# -gt 0 ]; do
  case $1 in
    --arm) ARM=${2:?}; shift 2;;
    --bag) BAG=${2:?}; shift 2;;
    --rate) RATE_ARG=${2:?}; shift 2;;
    --params) PARAMS+=("$(res "${2:?}")"); shift 2;;
    --scot-arg) [[ ${2:-} == *:=* ]] || die "--scot-arg needs K:=V (got '${2:-}')"; SARGS+=("$2"); shift 2;;
    --extra) EXTRA=$(res "${2:?}"); shift 2;;
    --pcgen-extra) PCGEN=$(res "${2:?}"); shift 2;;
    --yolo-conf) YCONF=${2:?}; shift 2;;
    --yolo-device) YDEV=${2:?}; shift 2;;
    --nofix) NOFIX=1; shift;;
    --out) OUT=${2:?}; shift 2;;
    --dry-run) DRY=1; shift;;
    *) die "unknown argument '$1' (see the header)";;
  esac
done
case $ARM in scot|dodt|dodtl|fapp) ;; *) die "--arm scot|dodt|dodtl|fapp is required";; esac
[ -n "$BAG" ] || die "--bag <name> is required"
# arm-specific options only where they mean something (a silently ignored option would mislabel a run)
if [ "$ARM" = scot ]; then
  [ -z "$EXTRA$PCGEN$YCONF$YDEV" ] && [ $NOFIX = 0 ] || die "--extra/--pcgen-extra/--yolo-*/--nofix are baseline options"
else
  [ ${#PARAMS[@]} = 0 ] && [ ${#SARGS[@]} = 0 ] || die "--params/--scot-arg are SCOT options"
  [ "$ARM" = fapp ] || [ -z "$PCGEN" ] || die "--pcgen-extra is a fapp option"
  [ "$ARM" = dodtl ] || [ -z "$YCONF$YDEV" ] || die "--yolo-conf/--yolo-device are dodtl options"
fi
BAGS=${RB_BAGS:-/bags}; GT=${RB_GT:-$BAGS/gt}; BAGF=$BAGS/$BAG.bag
RUN_DIR=${RUN_DIR:-}; OUT=${OUT:-${RUN_DIR:+$RUN_DIR/out}}; [ -n "$OUT" ] || die "no --out and no RUN_DIR"
META=${RUN_DIR:-$OUT}
# baseline defaults = the tuned configs (config/*.yaml)
case $ARM in
  scot)  RATE=${RATE_ARG:-0.04}; FRAME=camera; CSV=scot.csv ;;
  dodt)  RATE=${RATE_ARG:-0.25}; FRAME=world; CSV=dodt.csv;  EXTRA=${EXTRA:-$H/config/dodt.yaml} ;;
  dodtl) RATE=${RATE_ARG:-0.25}; FRAME=world; CSV=dodtl.csv; EXTRA=${EXTRA:-$H/config/dodtl.yaml} ;;
  fapp)  RATE=${RATE_ARG:-0.25}; FRAME=world; CSV=fapp.csv;  EXTRA=${EXTRA:-$H/config/fapp_map.yaml}; PCGEN=${PCGEN:-$H/config/fapp_pcgen.yaml} ;;
esac
for f in "${PARAMS[@]}" $EXTRA $PCGEN; do [ -f "$f" ] || die "no such file: $f"; done
if [ "$ARM" = scot ]; then
  ENVS=(RATE="$RATE" EXTRA_LARGS="${SARGS[*]}")
  REPLAY=(bash "$H/scot_replay.sh" "$BAGF" "$OUT" "${PARAMS[@]}")
  CONV=(python3 "$H/scot_realbag_to_scorer.py" "$OUT")
else
  ENVS=(BF_PASSES="$ARM" BF_RATE="$RATE" BF_NOFIX="$NOFIX" BF_OVERLAY=/scot_ws)
  case $ARM in dodt|dodtl) ENVS+=(BF_DODT_EXTRA="$EXTRA");; fapp) ENVS+=(BF_MAP_EXTRA="$EXTRA" BF_PCGEN_EXTRA="$PCGEN");; esac
  [ -n "$YCONF" ] && ENVS+=(BF_YOLO_CONF="$YCONF"); [ -n "$YDEV" ] && ENVS+=(BF_YOLO_DEVICE="$YDEV")
  REPLAY=(bash "$H/bf_replay.sh" "$BAGF" "$OUT")
  CONV=(python3 "$H/bf_realbag_to_scorer.py" "$OUT")
fi
PY=${SCOT_PY:-python3}
SCORE=("$PY" "$H/rb_score.py" "$BAG" "$OUT/scorer/$CSV" "$FRAME" --gt-dir "$GT")
SETTINGS="arm=$ARM
bag=$BAG
bag_file=$BAGF
rate=$RATE
params=${PARAMS[*]}
scot_args=${SARGS[*]}
extra=$EXTRA
pcgen_extra=$PCGEN
yolo_conf=${YCONF:-launch default 0.65}
yolo_device=${YDEV:-launch default cpu}
nofix=$NOFIX
gt_dir=$GT
out=$OUT
frame=$FRAME
env=${ENVS[*]}
replay=${REPLAY[*]}
convert=${CONV[*]}
score=${SCORE[*]}"
if [ $DRY = 1 ]; then echo "$SETTINGS"; exit 0; fi
[ -f "$BAGF" ] || die "no bag $BAGF (REALBAG_DIR is mounted at /bags by arena_launch.sh)"
[ -d "$GT" ] || die "no GT dir $GT (REALBAG_DIR/gt, see harness/realbag/README.md)"
mkdir -p "$OUT" "$META"; [ -z "$(ls -A "$OUT")" ] || die "$OUT already has results; never reuse"
echo "$SETTINGS" > "$META/realbag.txt"
LOCK=${RB_LOCK-/runs/.gazebo_1up.lock}
if [ -n "$LOCK" ]; then
  exec 9>>"$LOCK"; echo "[rb $(date +%T)] waiting for the 1-up lock $LOCK"; flock 9; echo "[rb $(date +%T)] lock held"
fi
echo "[rb $(date +%T)] replay: ${ENVS[*]} ${REPLAY[*]}"
env "${ENVS[@]}" "${REPLAY[@]}"; X=$?
echo "[rb $(date +%T)] replay exit=$X"
[ -n "$LOCK" ] && flock -u 9   # scoring does not need the machine to itself
"${CONV[@]}" || { echo "[rb] conversion failed"; [ $X = 0 ] && X=3; exit $X; }
"${SCORE[@]}" > "$META/score.json" && "${SCORE[@]}" --manual > "$META/score_manual.json" || { echo "[rb] scoring failed"; [ $X = 0 ] && X=3; exit $X; }
echo "SCORE $(cat "$META/score.json")"
echo "SCORE_MANUAL $(cat "$META/score_manual.json")"
exit $X
