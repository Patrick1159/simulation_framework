#!/usr/bin/env bash
# scot_realbag_replay.sh <bag> <out_dir>  -- runs INSIDE scot-arena:noetic: FROZEN SCOT (the Arena pilot's method) on one real-robot bag.
# Workspaces: Arena ws /ws, v1.1 overlay /v11_ws (binaries and python nodes of the frozen DOA tree, e.g. scot_overlay_ws_rm = rm_ws DOA ec537db);
# launch + config by path from THIS tree's DOA (src/DOA/src/umap/launch/pilot_v11_realbag_frozen.launch, config/rosbag_v11_frozen.yaml).
# Launch args = the pl27/pl29 v11velrm args (frontend segfirst, dyntest_confirm 1/1, legacy_dyntest, dinov2_vits14, legacy_udepth_thresh false,
# umap_visualize false, masktrack_diag_dump false, crop_mode maskfill_letterbox via the launch default) + the real-bag ones of the dev runs
# (legacy_velmeas true, udepth_ground_z_offset -0.73, masktrack_shed true). rosbag play --clock at RATE (default 0.04: zero sheds on the dev bag).
# Writes <out>/kf_log/*.csv.gz (fine_tracks = the published tracks), perc.log, rosparam_dump.yaml, bagplay.log, versions.txt.
set -uo pipefail
BAG=${1:?bag}; OUT=${2:?out}; RATE=${RATE:-0.04}
HERE=$(cd "$(dirname "$0")" && pwd); TREE=$(cd "$HERE/../../../../.." && pwd); LAUNCH=$TREE/src/DOA/src/umap/launch/pilot_v11_realbag_frozen.launch
[ -f "$BAG" ] && [ -f "$LAUNCH" ] || { echo "missing $BAG or $LAUNCH"; exit 2; }
mkdir -p "$OUT/kf_log"; [ -z "$(ls -A "$OUT/kf_log")" ] || { echo "$OUT has results; never reuse"; exit 2; }
set +u; source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /v11_ws/devel/setup.bash; set -u
export ROS_HOME=$OUT/ros_home ROS_LOG_DIR=$OUT/roslog PYTHONUNBUFFERED=1; mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
LARGS="frontend:=segfirst dyntest_confirm_m:=1 dyntest_confirm_n:=1 legacy_dyntest:=true appearance_backbone:=dinov2_vits14 legacy_udepth_thresh:=false umap_visualize:=false masktrack_diag_dump:=false legacy_velmeas:=true udepth_ground_z_offset:=-0.73 masktrack_shed:=true use_appearance:=true"
{ echo "date $(date -Is)"; echo "bag $BAG rate $RATE"; echo "launch $LAUNCH"; echo "args $LARGS"
  echo "tree $(git -c safe.directory='*' -C "$TREE" rev-parse HEAD 2>/dev/null) doa $(git -c safe.directory='*' -C "$TREE/src/DOA" rev-parse HEAD 2>/dev/null)"
  git -c safe.directory='*' -C "$TREE/src/DOA" status --porcelain 2>/dev/null | sed 's/^/doa: /'
  echo "v11 overlay umap -> $(readlink -f /v11_ws/src/umap)"; md5sum $(readlink -f /v11_ws/src/umap)/scripts/{segfirst_node.py,para_clipnode.py,para_aggregate.py} 2>/dev/null
  cp "$LAUNCH" "$TREE/src/DOA/src/umap/config/rosbag_v11_frozen.yaml" "$OUT/"; } > "$OUT/versions.txt"
roslaunch "$LAUNCH" kf_log_dir:=$OUT/kf_log $LARGS > "$OUT/perc.log" 2>&1 &
PID=$!
for i in $(seq 1 120); do grep -q "ParaClipNode node is running" "$OUT/perc.log" && break; kill -0 $PID 2>/dev/null || { echo "[ERROR] launch died"; tail -40 "$OUT/perc.log"; exit 1; }; sleep 2; done
for i in $(seq 1 90); do grep -qE "segfirst. node running" "$OUT/perc.log" && break; sleep 2; done
grep -qE "segfirst. node running" "$OUT/perc.log" && grep -q "ParaClipNode node is running" "$OUT/perc.log" || { echo "[ERROR] nodes not ready"; tail -40 "$OUT/perc.log"; kill -INT $PID; exit 1; }
sleep 8; rosparam dump "$OUT/rosparam_dump.yaml"; rosnode list > "$OUT/rosnode_list.txt"
echo "[$(date +%T)] nodes: $(tr '\n' ' ' < "$OUT/rosnode_list.txt")"
rosbag play --clock --rate "$RATE" "$BAG" > "$OUT/bagplay.log" 2>&1 & BP=$!
while kill -0 $BP 2>/dev/null; do sleep 30; echo "[$(date +%T)] $(tr '\r' '\n' < "$OUT/bagplay.log" | grep -o 'Duration: [0-9.]* / [0-9.]*' | tail -1)"; done
wait $BP; echo "[$(date +%T)] bag play exit=$?"
sleep 15; kill -INT $PID; for i in $(seq 1 40); do kill -0 $PID 2>/dev/null || break; sleep 1; done; kill -0 $PID 2>/dev/null && kill -KILL $PID
grep -c "shed" "$OUT/perc.log" | sed 's/^/perc.log lines with shed: /'
ls -la "$OUT/kf_log"; echo "[$(date +%T)] done"
