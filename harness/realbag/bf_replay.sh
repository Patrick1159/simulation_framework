#!/usr/bin/env bash
# bf_replay.sh <bag> <out_dir>  -- runs INSIDE scot-arena:noetic (started by realbag_run.sh --arm dodt|dodtl|fapp; Arena ws /ws, the ONE
# overlay at $BF_OVERLAY with the built dodt_logger / fapp_live / pointcloud_generator processor). Replays one REAL-ROBOT bag (D435 aligned
# depth + colour, mocap /camera/current_pose) through the NATIVE DODT and FAPP loggers with launch/{dodt,fapp}_realbag.launch of
# $SF/src/bf_baselines (by path).
# 2026-12-03: copy of the archived harness/arena/scot/analysis/baseline_failrate/bf_realbag_replay.sh (= omen dl_ws / rb2_ws copy used by
#   rbbl3_run.sh / rbdl3_run.sh); only the tree lines changed (TREE = $SF instead of 5 directories above this script). The frozen
#   override yamls (BF_*_EXTRA) are chosen by realbag_run.sh (config/), not here; unset = bf_extra_none.yaml as before.
# One roscore + one bag pass per system (as bf_replay.sh). Writes <out_dir>/{dodt,fapp}_native.csv (+ logger side files),
# config_dump/, versions.txt, bag_info.txt. Refuses an existing non-empty out_dir.
# env: BF_RATE (rosbag play rate, default 0.25 = the 30 Hz sensor at 7.5 Hz wall), BF_PASSES ("dodt fapp"), BF_OVERLAY (/scot_ws)
# 2026-11-30: both systems read the static camera pose of scripts/pose_fix.py (q_static, t_static of this bag from
#   config/realbag_floor_calib.yaml, written by realbag_floor_calib.py; BF_NOFIX=1 -> raw mocap pose); override yamls for dev-bag tuning:
#   BF_DODT_EXTRA, BF_PCGEN_EXTRA, BF_MAP_EXTRA (paths, loaded after the base configs; default none).
# 2026-11-30: pass "dodtl" = DODT-L (dodt_realbag.launch yolo:=true: DODT + its official YOLO learning module on /d400/color/image_raw;
#   same DODT params incl. BF_DODT_EXTRA), outputs dodtl_*; e.g. BF_PASSES=dodtl. BF_YOLO_CONF: YOLO ~conf_thresh (default 0.65; params patch).
set -uo pipefail
BAG=${1:?usage: bf_realbag_replay.sh <bag> <out_dir>}; OUT=${2:?out_dir}
PASSES=${BF_PASSES:-"dodt fapp"}; RATE=${BF_RATE:-0.25}; BF_OVERLAY=${BF_OVERLAY:-/scot_ws}
TREE=${SF:?SF (the simulation_framework tree, set by arena_launch.sh)}; PKG=$TREE/src/bf_baselines
[ -f "$BAG" ] || { echo "no $BAG"; exit 2; }
mkdir -p "$OUT/config_dump" || exit 2
[ -z "$(ls -A "$OUT" | grep -v -e '^cmd.txt$' -e '^run.log$' -e '^config_dump$')" ] || { echo "$OUT already has results; never reuse"; exit 2; }
set +u; source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source $BF_OVERLAY/devel/setup.bash; set -u
export ROS_HOME=$OUT/ros_home ROS_LOG_DIR=$OUT/roslog ROS_MASTER_URI=http://localhost:11311; mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
cp -r "$PKG/config" "$PKG/launch" "$PKG/scripts" "$OUT/config_dump/"
{
  echo "date $(date -Is)"; echo "bag $BAG"; echo "passes '$PASSES' rate $RATE overlay $BF_OVERLAY"
  echo "tree $TREE $(git -c safe.directory='*' -C "$TREE" rev-parse HEAD 2>/dev/null)"
  git -c safe.directory='*' -C "$TREE" status --porcelain 2>/dev/null | sed 's/^/tree: /'
  echo "binaries: $(rospack find bf_baselines) (overlay), processor $(ls -l $BF_OVERLAY/devel/lib/pointcloud_generator/processor 2>/dev/null)"
  rosversion -d; echo "nproc $(nproc)"; uname -r
} > "$OUT/versions.txt"
rosbag info "$BAG" > "$OUT/bag_info.txt" 2>&1
NONE=$PKG/config/bf_extra_none.yaml
DX=${BF_DODT_EXTRA:-$NONE}; PX=${BF_PCGEN_EXTRA:-$NONE}; MX=${BF_MAP_EXTRA:-$NONE}
BNAME=$(basename "$BAG" .bag)
if [ "${BF_NOFIX:-0}" = 1 ]; then PFA=""
else
  PFA=$(python3 -c "import yaml; c=yaml.safe_load(open('$PKG/config/realbag_floor_calib.yaml'))['$BNAME']; print('_q_static:=[%s] _t_static:=[%s]' % (','.join(map(str,c['q_static'])), ','.join(map(str,c['t_static']))))") || { echo "no static calib for $BNAME"; exit 2; }
fi
echo "static pose $BNAME: ${PFA:-raw mocap} (BF_NOFIX=${BF_NOFIX:-0}); extras dodt=$DX pcgen=$PX map=$MX" | tee -a "$OUT/versions.txt"
for f in "$DX" "$PX" "$MX"; do cp "$f" "$OUT/config_dump/extra_$(basename "$f")" 2>/dev/null; done
TOPICS="/d400/aligned_depth_to_color/image_raw /d400/color/image_raw /camera/current_pose"
DEPTH=/d400/aligned_depth_to_color/image_raw

run_pass() {   # $1 = dodt | dodtl | fapp
  local s=$1 i n
  echo "[bf $(date +%T)] pass $s rate $RATE"
  roscore > "$OUT/roscore_$s.log" 2>&1 & local RC=$!
  until rostopic list >/dev/null 2>&1; do sleep 0.5; done
  rosparam set use_sim_time true
  rosbag play --clock --pause -r "$RATE" "$BAG" --topics $TOPICS __name:=bf_player > "$OUT/player_$s.log" 2>&1 & local PL=$!
  for i in $(seq 1 60); do rostopic list 2>/dev/null | grep -q '^/clock$' && break; sleep 0.5; done
  local LP=()
  python3 "$PKG/scripts/pose_fix.py" $PFA > "$OUT/pose_fix_$s.log" 2>&1 & LP+=($!)
  local LF=$s
  if [ "$s" = dodt ]; then XA="dodt_extra:=$DX"; elif [ "$s" = dodtl ]; then LF=dodt; XA="dodt_extra:=$DX yolo:=true yolo_conf:=${BF_YOLO_CONF:-0.65} yolo_device:=${BF_YOLO_DEVICE:-cpu}"; else XA="pcgen_extra:=$PX map_extra:=$MX"; fi
  roslaunch "$PKG/launch/${LF}_realbag.launch" out_prefix:=$OUT/$s $XA > "$OUT/${s}_node.log" 2>&1 & LP=($! "${LP[@]}")
  local want=1; [ "$s" = fapp ] && want=1
  for i in $(seq 1 120); do
    n=$(rostopic info $DEPTH 2>/dev/null | sed -n '/Subscribers/,$p' | grep -c '^ \* /')
    p=$(rostopic info /bf_realbag/pose 2>/dev/null | sed -n '/Subscribers/,$p' | grep -c '^ \* /')
    [ "${n:-0}" -ge 1 ] && [ "${p:-0}" -ge 1 ] && break; sleep 0.5
  done
  sleep 3
  echo "[bf $(date +%T)] nodes ready (depth subs $n pose subs $p), unpausing"
  rosservice call /bf_player/pause_playback "data: false" > /dev/null
  wait $PL; local rc=$?
  echo "[bf $(date +%T)] player finished rc=$rc"
  sleep 4
  for i in "${LP[@]}"; do kill -INT $i 2>/dev/null; done
  for i in $(seq 1 30); do kill -0 ${LP[0]} 2>/dev/null || break; sleep 0.5; done
  rosparam dump "$OUT/config_dump/rosparam_$s.yaml" / 2>/dev/null
  kill -INT $RC 2>/dev/null; wait $RC 2>/dev/null
  return $rc
}
for p in $PASSES; do run_pass "$p" || echo "[bf] pass $p player rc!=0"; done
for s in dodt dodtl fapp; do for f in "$OUT/${s}_native.csv" "$OUT/${s}_diag.txt"; do [ -e "$f" ] && echo "$(wc -l < "$f") lines $f"; done; done
echo "[bf $(date +%T)] done $BAG"
