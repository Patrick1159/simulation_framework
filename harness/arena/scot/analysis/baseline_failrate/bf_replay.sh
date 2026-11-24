#!/usr/bin/env bash
# bf_replay.sh <run_dir>   -- runs INSIDE the scot:noetic container (workspace mounted at /ws, runs at /runs).
# Replays <run_dir>/raw.bag through the NATIVE DODT and/or FAPP loggers (bf_baselines) and writes
#   <run_dir>/baselines/{dodt,fapp}_native.csv (+ *_tracked.csv, *_frames.csv, *_states.csv, *_diag.txt), config_dump/, versions.txt
# Use the host driver bf_replay_list.sh (docker run + cmd.txt + run.log + EXIT=); this script refuses an existing output dir.
#
# env:  BF_PASSES   "dodt fapp" (default; one roscore + one bag pass per system, so one system's compute cannot perturb the
#                   other's timers) or "dodt+fapp" (both in one pass)
#       BF_RATE     rosbag play rate (default 0.5); BF_RATE_DODT / BF_RATE_FAPP override per system
#       BF_DEPTH_SRC  depth topic in the bag if not /scot_disc/rgbd/depth/image_raw (dev bags: /scot_arena/depth_15hz)
#       BF_OUT      output dir (default <run_dir>/baselines)
set -uo pipefail
RUN=${1:?usage: bf_replay.sh <run_dir>}
BAG=$RUN/raw.bag
OUT=${BF_OUT:-$RUN/baselines}
PASSES=${BF_PASSES:-"dodt fapp"}
RATE=${BF_RATE:-0.5}
DEPTH=/scot_disc/rgbd/depth/image_raw
DEPTH_SRC=${BF_DEPTH_SRC:-$DEPTH}
[ -f "$BAG" ] || { echo "no $BAG"; exit 2; }
mkdir -p "$OUT/config_dump" || exit 2
[ -z "$(ls -A "$OUT" | grep -v -e '^cmd.txt$' -e '^run.log$' -e '^config_dump$')" ] || { echo "$OUT already has results; never reuse"; exit 2; }
set +u; source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; set -u
export ROS_HOME=$OUT/ros_home; export ROS_LOG_DIR=$OUT/roslog; mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
export ROS_MASTER_URI=http://localhost:11311

PKG=$(rospack find bf_baselines)
cp -r "$PKG/config" "$PKG/launch" "$OUT/config_dump/"
{
  echo "date $(date -Is)"; echo "bag $BAG"; echo "passes '$PASSES' rate $RATE depth_src $DEPTH_SRC"
  echo "workspace_sf $(git -c safe.directory='*' -C /ws rev-parse HEAD 2>/dev/null)"
  echo "onboard_detector $(git -c safe.directory='*' -C /ws/src/onboard_detector rev-parse HEAD 2>/dev/null) (+ third_party_state/onboard_detector.patch)"
  echo "FAPP $(git -c safe.directory='*' -C /ws/src/FAPP rev-parse HEAD 2>/dev/null) (+ third_party_state/FAPP.patch)"
  git -c safe.directory='*' -C /ws/src/onboard_detector status --porcelain 2>/dev/null | sed 's/^/onboard_detector: /'
  git -c safe.directory='*' -C /ws/src/FAPP status --porcelain 2>/dev/null | sed 's/^/FAPP: /'
  rosversion -d; dpkg -l | awk '/ ros-noetic-(message-filters|pcl-ros|cv-bridge|tf2-ros) /{print $2,$3}'
  echo "nproc $(nproc)"; uname -r
} > "$OUT/versions.txt"
rosbag info "$BAG" > "$OUT/bag_info.txt" 2>&1
# floor height in the map frame (base_link is on the floor): median z of the first /scot_disc/odom messages (ARENA maps differ: corridor -0.25, hospital_small / map_empty 0.0)
FLOOR_Z=$(python3 - "$BAG" <<'PY'
import sys, rosbag, numpy as np
z = []
for _, m, _ in rosbag.Bag(sys.argv[1]).read_messages(topics=['/scot_disc/odom']):
    z.append(m.pose.pose.position.z)
    if len(z) >= 100: break
print("%.3f" % np.median(z))
PY
)
GROUND_HEIGHT=$(python3 -c "print('%.3f' % ($FLOOR_Z + 0.2))")   # DODT: v1 0.2 m above the floor
GROUND_Z_MAX=$(python3 -c "print('%.3f' % ($FLOOR_Z + 0.05))")  # FAPP front-end: v1 0.05 m above the floor
echo "floor_z $FLOOR_Z -> dodt ground_height $GROUND_HEIGHT, fapp static_ground_z_max $GROUND_Z_MAX" | tee -a "$OUT/versions.txt"
BAGTOPICS="$DEPTH_SRC /scot_disc/rgbd/depth/camera_info /tf /tf_static /scot_disc/odom"
REMAP=""; [ "$DEPTH_SRC" != "$DEPTH" ] && REMAP="$DEPTH_SRC:=$DEPTH"

run_pass() {   # $1 = dodt | fapp | dodt+fapp
  local p=$1 rate=$RATE tag=${1//+/_} s
  for s in ${p//+/ }; do local v="BF_RATE_${s^^}"; [ -n "${!v:-}" ] && rate=${!v}; done
  echo "[bf $(date +%T)] pass $p rate $rate"
  roscore > "$OUT/roscore_$tag.log" 2>&1 & local RC=$!
  until rostopic list >/dev/null 2>&1; do sleep 0.5; done
  rosparam set use_sim_time true
  # paused player: publishes /clock (bag start) and latched /tf_static, no data until un-paused
  rosbag play --clock --pause -r "$rate" "$BAG" --topics $BAGTOPICS $REMAP __name:=bf_player > "$OUT/player_$tag.log" 2>&1 & local PL=$!
  local i; for i in $(seq 1 60); do rostopic list 2>/dev/null | grep -q '^/clock$' && break; sleep 0.5; done
  local LP=()
  for s in ${p//+/ }; do
    roslaunch bf_baselines $s.launch out_prefix:=$OUT/$s ground_height:=$GROUND_HEIGHT ground_z_max:=$GROUND_Z_MAX > "$OUT/${s}_node.log" 2>&1 & LP+=($!)
  done
  # wait until the nodes subscribe to depth and odom
  for i in $(seq 1 120); do
    n=$(rostopic info $DEPTH 2>/dev/null | sed -n '/Subscribers/,$p' | grep -c '^ \* /')
    o=$(rostopic info /scot_disc/odom 2>/dev/null | sed -n '/Subscribers/,$p' | grep -c '^ \* /')
    [ "${n:-0}" -ge "${#LP[@]}" ] && [ "${o:-0}" -ge 1 ] && break; sleep 0.5
  done
  sleep 3
  echo "[bf $(date +%T)] nodes ready (depth subs $n odom subs $o), unpausing"
  rosservice call /bf_player/pause_playback "data: false" > /dev/null
  wait $PL; local rc=$?
  echo "[bf $(date +%T)] player finished rc=$rc"
  sleep 4   # let the timers/callbacks drain
  for s in "${LP[@]}"; do kill -INT $s 2>/dev/null; done
  for i in $(seq 1 30); do kill -0 ${LP[0]} 2>/dev/null || break; sleep 0.5; done
  for s in ${p//+/ }; do rosparam dump "$OUT/config_dump/rosparam_$s.yaml" / 2>/dev/null; done
  kill -INT $RC 2>/dev/null; wait $RC 2>/dev/null
  return $rc
}

for p in $PASSES; do run_pass "$p" || echo "[bf] pass $p player rc!=0"; done
for s in dodt fapp; do
  for f in "$OUT/${s}_native.csv" "$OUT/${s}_diag.txt"; do [ -e "$f" ] && echo "$(wc -l < "$f") lines $f"; done
done
echo "[bf $(date +%T)] done $RUN"
