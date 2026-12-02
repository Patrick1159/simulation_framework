#!/usr/bin/env bash
# bf_live_replay.sh <run_dir>   -- runs INSIDE scot-arena:noetic (Arena ws /ws, bf overlay at $BF_OVERLAY, runs at /runs).
# Replays <run_dir>/raw.bag (depth image, camera_info, tf, odom; sim time, rate BF_RATE) through the LIVE front ends of bf_baselines
# (dodt_live.launch / fapp_live.launch) and records /frontend/tracks (track_dump.py).  Same replay mechanics as bf_replay.sh.
# Passes (env BF_LIVE_PASSES, default "dodt fapp_native fapp_rate"), each its own roscore + bag pass:
#   dodt        dodt_live.launch     csv_prefix -> L_dodt_native.csv ... (the logger CSV of the SAME process, for exact comparison)
#   fapp_native fapp_live.launch rate_correct:=false     L_fappN_*
#   fapp_rate   fapp_live.launch rate_correct:=true      L_fappR_*
# Output: <run_dir>/baselines_live/ (never reuse): tracks_<pass>.csv, L_*_..., versions.txt, config_dump/, *_node.log
# env: BF_RATE (0.5)  BF_DEPTH_SRC (depth topic in the bag)  BF_OUT  BF_OVERLAY (overlay workspace in the container, default /bf_ws)
set -uo pipefail
RUN=${1:?usage: bf_live_replay.sh <run_dir>}
BAG=$RUN/raw.bag
OUT=${BF_OUT:-$RUN/baselines_live}
PASSES=${BF_LIVE_PASSES:-"dodt fapp_native fapp_rate"}
RATE=${BF_RATE:-0.5}
DEPTH=/scot_disc/rgbd/depth/image_raw
DEPTH_SRC=${BF_DEPTH_SRC:-$DEPTH}
[ -f "$BAG" ] || { echo "no $BAG"; exit 2; }
mkdir -p "$OUT/config_dump" || exit 2
[ -z "$(ls -A "$OUT" | grep -v -e '^cmd.txt$' -e '^run.log$' -e '^config_dump$')" ] || { echo "$OUT already has results; never reuse"; exit 2; }
BF_OVERLAY=${BF_OVERLAY:-/bf_ws}
set +u; source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source $BF_OVERLAY/devel/setup.bash; set -u
export ROS_HOME=$OUT/ros_home; export ROS_LOG_DIR=$OUT/roslog; mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
export ROS_MASTER_URI=http://localhost:11311
PKG=$(rospack find bf_baselines)
cp -r "$PKG/config" "$PKG/launch" "$OUT/config_dump/"
{
  echo "date $(date -Is)"; echo "bag $BAG"; echo "passes '$PASSES' rate $RATE depth_src $DEPTH_SRC"
  echo "overlay $BF_OVERLAY"
  echo "FAPP_rate build record ($BF_OVERLAY/build/bf_baselines/fapp_rate_applied.txt):"; cat "$BF_OVERLAY/build/bf_baselines/fapp_rate_applied.txt" 2>/dev/null || echo "(not found)"
  for pk in onboard_detector FAPP; do echo "$pk $(git -c safe.directory='*' -C $(rospack find bf_baselines)/../$pk rev-parse HEAD 2>/dev/null)"; done
  echo "nproc $(nproc)"; uname -r
} > "$OUT/versions.txt"
rosbag info "$BAG" > "$OUT/bag_info.txt" 2>&1
FLOOR_Z=$(python3 - "$BAG" <<'PY'
import sys, rosbag, numpy as np
z = []
for _, m, _ in rosbag.Bag(sys.argv[1]).read_messages(topics=['/scot_disc/odom']):
    z.append(m.pose.pose.position.z)
    if len(z) >= 100: break
print("%.3f" % np.median(z))
PY
)
echo "floor_z $FLOOR_Z" | tee -a "$OUT/versions.txt"
BAGTOPICS="$DEPTH_SRC /scot_disc/rgbd/depth/camera_info /tf /tf_static /scot_disc/odom"
REMAP=""; [ "$DEPTH_SRC" != "$DEPTH" ] && REMAP="$DEPTH_SRC:=$DEPTH"

run_pass() {   # $1 = dodt | fapp_native | fapp_rate
  local p=$1 tag=$1 launch args
  case $p in
    dodt)        launch=dodt_live.launch; args="csv_prefix:=$OUT/L_dodt" ;;
    fapp_native) launch=fapp_live.launch; args="rate_correct:=false csv_prefix:=$OUT/L_fappN" ;;
    fapp_rate)   launch=fapp_live.launch; args="rate_correct:=true csv_prefix:=$OUT/L_fappR" ;;
    *) echo "unknown pass $p"; return 2 ;;
  esac
  echo "[bf-live $(date +%T)] pass $p rate $RATE"
  roscore > "$OUT/roscore_$tag.log" 2>&1 & local RC=$!
  until rostopic list >/dev/null 2>&1; do sleep 0.5; done
  rosparam set use_sim_time true
  rosbag play --clock --pause -r "$RATE" "$BAG" --topics $BAGTOPICS $REMAP __name:=bf_player > "$OUT/player_$tag.log" 2>&1 & local PL=$!
  local i; for i in $(seq 1 60); do rostopic list 2>/dev/null | grep -q '^/clock$' && break; sleep 0.5; done
  rosrun bf_baselines track_dump.py "$OUT/tracks_$p.csv" > "$OUT/dump_$tag.log" 2>&1 & local DP=$!
  roslaunch bf_baselines $launch floor_z:=$FLOOR_Z $args > "$OUT/${tag}_node.log" 2>&1 & local LP=$!
  for i in $(seq 1 120); do
    n=$(rostopic info $DEPTH 2>/dev/null | sed -n '/Subscribers/,$p' | grep -c '^ \* /')
    o=$(rostopic info /scot_disc/odom 2>/dev/null | sed -n '/Subscribers/,$p' | grep -c '^ \* /')
    [ "${n:-0}" -ge 1 ] && [ "${o:-0}" -ge 1 ] && break; sleep 0.5
  done
  sleep 3
  echo "[bf-live $(date +%T)] nodes ready (depth subs $n odom subs $o), unpausing"
  rosservice call /bf_player/pause_playback "data: false" > /dev/null
  wait $PL; local rc=$?
  echo "[bf-live $(date +%T)] player finished rc=$rc"
  sleep 4
  kill -INT $LP 2>/dev/null
  for i in $(seq 1 30); do kill -0 $LP 2>/dev/null || break; sleep 0.5; done
  rosparam dump "$OUT/config_dump/rosparam_$p.yaml" / 2>/dev/null
  kill -INT $DP 2>/dev/null; sleep 1
  kill -INT $RC 2>/dev/null; wait $RC 2>/dev/null
  return $rc
}

for p in $PASSES; do run_pass "$p" || echo "[bf-live] pass $p rc!=0"; done
wc -l "$OUT"/tracks_*.csv "$OUT"/L_*.csv 2>/dev/null
echo "[bf-live $(date +%T)] done $RUN"
