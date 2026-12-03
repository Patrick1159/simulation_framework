#!/usr/bin/env bash
# scot_replay.sh <bag> <out_dir> [params.yaml ...]  -- runs INSIDE scot-arena:noetic (started by realbag_run.sh --arm scot): SCOT on one
# real-robot bag. = omen ~/SCOT/scratch/tune_scot/inner.sh (roscore first, then `rosparam load` of each params file, so a node's private
# params can be overridden before the launch) + replay.sh (copy of the archived scot_realbag_replay.sh), 2026-12-03:
#   - one SCOT tree ($SCOT_TREE, mounted read-only by arena_launch.sh): launch src/umap/launch/pilot_v11_realbag_frozen.launch and
#     config/rosbag_v11_frozen.yaml by path, nodes from the ONE overlay /scot_ws (its umap links into the same tree). Before: launch from
#     rb_ws/src/DOA, nodes from the overlay /v11_ws of rm_ws/src/DOA.
#   - no launch-argument list: the 12 arguments the replay used to pass (LARGS: frontend segfirst, dyntest_confirm 1/1, legacy_dyntest,
#     dinov2_vits14, legacy_udepth_thresh false, umap_visualize false, masktrack_diag_dump false, legacy_velmeas true,
#     udepth_ground_z_offset -0.73, masktrack_shed true, use_appearance true) are the launch defaults of the SCOT tree (its
#     docs/params_before_after.md). EXTRA_LARGS (env, from realbag_run.sh --v11-arg K:=V) is appended as before.
#   - params files: any number, loaded in order (before: one cfg/<cfg>.yaml); override_applied.txt = `rosparam get /<ns>` for every
#     top-level key of every file (before: /segfirst_node only).
# rosbag play --clock at RATE (env, default 0.04: zero sheds on the dev bag). Writes <out>/kf_log/*.csv.gz (fine_tracks = the published
# tracks), perc.log, rosparam_dump.yaml, rosnode_list.txt, bagplay.log, versions.txt, roscore.log, override_applied.txt, params_<n>_<file>.
set -uo pipefail
BAG=${1:?bag}; OUT=${2:?out}; shift 2; RATE=${RATE:-0.04}
SCOT_TREE=${SCOT_TREE:?SCOT_TREE (set by arena_launch.sh)}; LAUNCH=$SCOT_TREE/src/umap/launch/pilot_v11_realbag_frozen.launch
CONF=$SCOT_TREE/src/umap/config/rosbag_v11_frozen.yaml
[ -f "$BAG" ] && [ -f "$LAUNCH" ] || { echo "missing $BAG or $LAUNCH"; exit 2; }
mkdir -p "$OUT/kf_log"; [ -z "$(ls -A "$OUT/kf_log")" ] || { echo "$OUT has results; never reuse"; exit 2; }
set +u; source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /scot_ws/devel/setup.bash; set -u
export ROS_HOME=$OUT/ros_home ROS_LOG_DIR=$OUT/roslog PYTHONUNBUFFERED=1; mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
# inner.sh: roscore first, then the overrides (rosparam load), then the launch
roscore > "$OUT/roscore.log" 2>&1 & RC=$!
trap 'kill -INT $RC 2>/dev/null; sleep 2' EXIT
for i in $(seq 1 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done
: > "$OUT/override_applied.txt"; k=0
for p in "$@"; do
  k=$((k + 1)); cp "$p" "$OUT/params_${k}_$(basename "$p")"
  [ -s "$p" ] || continue
  rosparam load "$p" || { echo "[ERROR] rosparam load $p failed"; exit 2; }
  for ns in $(python3 -c "import sys, yaml; d = yaml.safe_load(open(sys.argv[1])) or {}; print(' '.join(map(str, d)))" "$p"); do
    { echo "--- /$ns (from $p)"; rosparam get "/$ns" 2>/dev/null; } >> "$OUT/override_applied.txt"
  done
done
[ -s "$OUT/override_applied.txt" ] || echo "none" > "$OUT/override_applied.txt"
LARGS="${EXTRA_LARGS:-}"
{ echo "date $(date -Is)"; echo "bag $BAG rate $RATE"; echo "launch $LAUNCH"; echo "args (on top of the launch defaults) $LARGS"; echo "params $*"
  echo "scot_tree $SCOT_TREE $(git -c safe.directory='*' -C "$SCOT_TREE" rev-parse HEAD 2>/dev/null)"
  git -c safe.directory='*' -C "$SCOT_TREE" status --porcelain 2>/dev/null | sed 's/^/scot: /'
  echo "overlay umap -> $(readlink -f /scot_ws/src/umap)"; md5sum $(readlink -f /scot_ws/src/umap)/scripts/{segfirst_node.py,segtrack.py,para_clipnode.py,para_aggregate.py} 2>/dev/null
  cp "$LAUNCH" "$CONF" "$OUT/"; } > "$OUT/versions.txt"
roslaunch "$LAUNCH" kf_log_dir:=$OUT/kf_log $LARGS > "$OUT/perc.log" 2>&1 &
PID=$!
for i in $(seq 1 120); do grep -q "ParaClipNode node is running" "$OUT/perc.log" && break; kill -0 $PID 2>/dev/null || { echo "[ERROR] launch died"; tail -40 "$OUT/perc.log"; exit 1; }; sleep 2; done
for i in $(seq 1 90); do grep -qE "segfirst. node running" "$OUT/perc.log" && break; sleep 2; done
grep -qE "segfirst. node running" "$OUT/perc.log" && grep -q "ParaClipNode node is running" "$OUT/perc.log" || { echo "[ERROR] nodes not ready"; tail -40 "$OUT/perc.log"; kill -INT $PID; exit 1; }
sleep 8; rosparam dump "$OUT/rosparam_dump.yaml"; rosnode list > "$OUT/rosnode_list.txt"
echo "[$(date +%T)] nodes: $(tr '\n' ' ' < "$OUT/rosnode_list.txt")"
rosbag play --clock --rate "$RATE" "$BAG" > "$OUT/bagplay.log" 2>&1 & BP=$!
while kill -0 $BP 2>/dev/null; do sleep 30; echo "[$(date +%T)] $(tr '\r' '\n' < "$OUT/bagplay.log" | grep -o 'Duration: [0-9.]* / [0-9.]*' | tail -1)"; done
wait $BP; X=$?; echo "[$(date +%T)] bag play exit=$X"
sleep 15; kill -INT $PID; for i in $(seq 1 40); do kill -0 $PID 2>/dev/null || break; sleep 1; done; kill -0 $PID 2>/dev/null && kill -KILL $PID
grep -c "shed" "$OUT/perc.log" | sed 's/^/perc.log lines with shed: /'
ls -la "$OUT/kf_log"; echo "[$(date +%T)] done"
exit $X
