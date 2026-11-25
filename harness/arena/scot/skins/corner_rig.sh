#!/usr/bin/env bash
# corner_rig.sh (derived from skin_probe.sh, 2026-11-25): same Arena bring-up, but for the high-contrast skin corner test: it does NOT call install_skins.sh (no symlinks are written into the
# shared Arena checkout; the skin models of /assets/skins are linked into the container-local ~/.gazebo/models and the SDFs are read from /scripts/skins) and runs tools/corner_rig.py
# (walking pedestrians approach / recede along the camera axis, RGB + depth + boxes saved per frame). Output <out-root>/corner_rig_<map>_<lighting>/.
# --- original header of skin_probe.sh: bring up Arena (map_empty by default, scot_disc RGB-D, no SCOT stack), install the SCOT skins and run tools/skin_probe.py (omen checks of the skin set: spawn, pose error,
# foot height / body height, luma, rendered CIEDE2000 of the similar pairs). Derived from arena_world_probe.sh. Inside the scot-arena container under xvfb or host X:
#   arena_launch.sh xjob <run-id> bash /scripts/skins/skin_probe.sh --scene S.yaml [--map M] [--lighting lit] --out-root /runs/<run-id>/data [--skins id,id]
# Output: <out-root>/skinprobe_<map>_<lighting>/{probe_skins.json, montage_*.png, crops/, static_b*.png, walk_b*.png, pair_*.png, ...}
set -uo pipefail
SD=/scripts; SCENE=""; MAP=""; WORLD=""; LIGHTING=arena_default; OUT_ROOT=""; PHASE=10; RAW=; SKINS=; PARGS=
while [[ $# -gt 0 ]]; do case "$1" in --scene) SCENE="$2"; shift 2;; --map) MAP="$2"; shift 2;; --world) WORLD="$2"; shift 2;; --lighting) LIGHTING="$2"; shift 2;;
  --out-root) OUT_ROOT="$2"; shift 2;; --skins) SKINS="$2"; shift 2;; --probe-args) PARGS="$2"; shift 2;; --phase-secs) PHASE="$2"; shift 2;; --save-raw) RAW=--save-raw; shift;; *) echo "unknown arg $1" >&2; exit 2;; esac; done
[[ -f "$SCENE" && -n "$OUT_ROOT" ]] || { echo "need --scene and --out-root" >&2; exit 2; }
log() { printf '[probe %s] %s\n' "$(date +%T)" "$*" >&2; }
PY=/opt/arena_venv/bin/python3; export PYTHONUNBUFFERED=1
source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
ARENA_WS=/ws/src/arena/simulation-setup/worlds
mkdir -p ~/.gazebo/models; for d in /ws/src/arena/simulation-setup/entities/obstacles/static/*/; do ln -sfn "${d%/}" ~/.gazebo/models/$(basename "$d"); done
[[ -n "$MAP" ]] || MAP=$($PY -c "import yaml;a=yaml.safe_load(open('$SCENE')).get('arena',{}) or {};print(a.get('map') or a.get('world') or 'map_empty')")
[[ -n "$WORLD" ]] || WORLD=$MAP
OUT="$OUT_ROOT/corner_rig_${MAP}_${LIGHTING}"; [[ -e "$OUT" ]] && { echo "exists: $OUT" >&2; exit 2; }
mkdir -p "$OUT"; for m in /assets/skins/models/*/; do ln -sfn "${m%/}" ~/.gazebo/models/$(basename "$m"); done; ls /assets/skins/models > "$OUT/models.txt"; md5sum /assets/skins/MANIFEST.md5 > "$OUT/assets_manifest.md5"; export ROS_LOG_DIR="$OUT/roslog"; mkdir -p "$ROS_LOG_DIR"
$PY $SD/make_world_variant.py --world "$WORLD" --lighting "$LIGHTING" --root $ARENA_WS --map "$MAP" > "$OUT/world_info.json" || exit 2
WORLD_FILE=$($PY -c "import json;print(json.load(open('$OUT/world_info.json'))['world_file'])")
read -r SX SY SYAW DGX DGY < <($PY - <<PYEOF
import yaml
d=yaml.safe_load(open("$SCENE")); o=d.get("arena",{}).get("offset",[0,0]); r=d["robot"]; dg=d.get("arena",{}).get("dummy_goal",[0.2,0.2])
print(r["start"][0]+o[0], r["start"][1]+o[1], r["start"][2], dg[0], dg[1])
PYEOF
)
log "map=$MAP world_file=$WORLD_FILE lighting=$LIGHTING start ($SX,$SY,$SYAW)"
SCEN_DIR=$ARENA_WS/$MAP/scenarios; JSON=scot_probe_$(hostname)_$$.json
echo "{\"robots\":[{\"start\":[$SX,$SY,$SYAW],\"goal\":[$DGX,$DGY,0.0]}],\"obstacles\":{\"static\":[],\"dynamic\":[]}}" > "$SCEN_DIR/$JSON"
cleanup() { rm -f "$SCEN_DIR/$JSON"; [[ -n "${ARENA_PID:-}" ]] && { kill -INT "$ARENA_PID" 2>/dev/null; wait "$ARENA_PID" 2>/dev/null; }; }
trap cleanup EXIT
( source /opt/arena_venv/bin/activate; bash /scripts/install_robot.sh || exit 3
  exec roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=scot_disc local_planner:=teb \
    map_file:=$MAP world_file:=$WORLD_FILE tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false timeout:=-1 ) > "$OUT/roslaunch_arena.log" 2>&1 &
ARENA_PID=$!
SET=0
for i in $(seq 1 120); do sleep 1
  kill -0 $ARENA_PID 2>/dev/null || { log "ARENA DIED"; break; }
  if rosnode list 2>/dev/null | grep -q "^/task_generator_server$" && rosservice list 2>/dev/null | grep -q "^/task_generator_server/set_parameters$"; then
    rosnode kill /task_generator_filewatcher >/dev/null 2>&1; sleep 2
    for k in 1 2 3; do timeout 20 rosrun dynamic_reconfigure dynparam set /task_generator_server SCENARIO_file "$JSON" > "$OUT/dynparam_set.log" 2>&1; sleep 2
      [[ "$(rosparam get /task_generator_server/SCENARIO_file 2>/dev/null)" == "$JSON" ]] && { SET=1; break; }; done
    break
  fi
done
[[ $SET == 1 ]] || { log "FATAL: scenario not set"; echo "EXIT_REASON=scenario_not_set" > "$OUT/status.txt"; exit 3; }
OK=0
for i in $(seq 1 360); do sleep 1
  kill -0 $ARENA_PID 2>/dev/null || { log "ARENA DIED"; break; }
  rosnode list 2>/dev/null | grep -q "^/scot_disc/move_base_flex$" && rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay >> "$OUT/kill_mbf.log" 2>&1
  (( i % 4 == 0 )) || continue
  if rosparam get /task_generator_setup_finished 2>/dev/null | grep -qi true && rostopic list 2>/dev/null | grep -q "^/scot_disc/rgbd/depth/image_raw$"; then OK=1; echo "arena_up_after_s=$i" > "$OUT/status.txt"; break; fi
done
[[ $OK == 1 ]] || { log "FATAL: Arena did not come up"; echo "EXIT_REASON=arena_not_up" > "$OUT/status.txt"; exit 3; }
sleep 3; rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay > "$OUT/kill_mbf.log" 2>&1; sleep 2
timeout 10 rostopic echo -n1 /scot_disc/odom > "$OUT/odom_at_ready.txt" 2>&1
log "probing"
$PY $SD/skins/tools/corner_rig.py --out "$OUT" --table ${TABLE:-$SD/skins/skin_table.yaml} ${SKINS:+--skins $SKINS} $PARGS 2>&1 | tee "$OUT/probe.log" >&2
echo "PROBE_EXIT=${PIPESTATUS[0]}" >> "$OUT/status.txt"
log "done $OUT"
