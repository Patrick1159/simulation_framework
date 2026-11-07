#!/usr/bin/env bash
# arena_scot_run.sh: SCOT v2 closed loop in Arena-Rosnav (Gazebo + Jackal RGB-D) with a scripted mirrored crossing scene.
# Runs INSIDE the scot-arena:noetic container (workspaces /ws = Arena, /scot_ws = SCOT overlay, scripts /scripts), under
# xvfb (see arena_launch.sh `scot` mode). Analogue of run_avoidance_exp.sh.
#
#   arena_scot_run.sh --scene /scripts/scenes/arena_cross_off0.6_A.yaml --method scot_v2 --export-level 0a \
#       --duration 40 --seed 1 [--record-debug] [--sigma-a 0.15] [--vref 1.2] [--no-appearance] [--no-process] --out-root /runs/<id>/data
# --vref V: per-run planner reference velocity (private ROS param ~reference_velocity of the planner node, no yaml edit);
#   default: none = weights.reference_velocity of the checked-out settings.yaml. Written to vref.txt and planning_metrics.json.
# --selection topk_nearest|risk: adapter rule when the tracks need more than max_obstacles planner slots (default topk_nearest);
#   written to selection.txt, adapter_settings.txt and planning_metrics.json.
#
# --map NAME       Arena map (worlds/<map>/map/map.yaml: task generator, free-space checks, scenarios dir). Default: scene yaml arena.map,
#                  else arena.world, else map_empty. The scene's coordinates are LOCAL, world = local + scene arena.offset (per map).
# --world NAME|PATH  Gazebo world: an Arena world name, an Arena-style world dir, or a .world file (default: the map name). Must be the same
#                  building as --map (map and world are NOT checked against each other beyond the free-space check of the route).
# --lighting P     arena_default (default, world as shipped) | dark | lit | lit_shadows: a copied world dir `scot_<world>__<P>` made by
#                  make_world_variant.py (the pinned Arena dirs are never edited) and passed to Arena as world_file:=.
# --scenario-json PATH  Arena scenario JSON (world frame, robots[0].start/goal + obstacles) used INSTEAD of the minimal generated one
#                  (hook for per-seed scene sampling). Its robots[0].start overrides the scene yaml start (spawn + reference path);
#                  the T-MPC goal and the scripted pedestrians still come from the scene yaml.
# --robot-radius R / --no-map-check: free-space check of start, goal and the straight route before launch (map_check.py, robot disc radius
#                  [m], default 0.3 = Jackal; swap here for the disc robot); written to map_check.json, fatal when violated.
# Recorded in the run dir: world_info.json (map, world, lighting, ambient/shadows, md5s), map_check.json, and planning_metrics.json keys
#   `map`, `world_file`, `lighting`, `world_info`.
#
# --no-appearance: do not start the CLIP appearance worker (default: started, and GO waits for /scot/appearance_ready).
# The run ends (sim time, arena_wait.py) SETTLE s after the robot first came within GOAL_TOL of the goal, or after --duration.
#
# Output: <out-root>/<scene_id>/scot_v2/run_<seed>/{raw.bag, planning_metrics.json, tracking_metrics.json,
#   scene_check.json, csv/, roslaunch_*.log, events.txt, scene.yaml, export_level.txt, planner.txt, ...}
# --seed: only labels the run dir (the scripted scene is deterministic, the sim is not bit-exact); --duration = sim seconds
# after the goal/script start; the run ends earlier when the robot has stayed at the goal for 3 s.
set -uo pipefail
SD=/scripts
SCENE=""; METHOD=scot_v2; EXPORT=0a; DURATION=40; SEED=1; DEBUG=0; SIGMA_A=0.15; OUT_ROOT=""; PROCESS=1; MAP=; WORLD=; LIGHTING=arena_default; SCEN_JSON_IN=; ROBOT_R=0.3; MAP_CHECK=1; VREF=""; APPEARANCE=1; SELECTION=topk_nearest
GOAL_TOL=0.6; GOAL_SETTLE=1   # success = min distance to goal <= GOAL_TOL at any time; run ends GOAL_SETTLE s (sim) after the first entry
READY_TIMEOUT=180             # [s wall] /scot/perception_ok + /scot/appearance_ready (CLIP load + warm-up ~10-30 s)
while [[ $# -gt 0 ]]; do case "$1" in
  --scene) SCENE="$2"; shift 2;; --method) METHOD="$2"; shift 2;; --export-level) EXPORT="$2"; shift 2;;
  --duration) DURATION="$2"; shift 2;; --seed) SEED="$2"; shift 2;; --record-debug) DEBUG=1; shift;;
  --sigma-a) SIGMA_A="$2"; shift 2;; --out-root) OUT_ROOT="$2"; shift 2;; --no-process) PROCESS=0; shift;;
  --vref) VREF="$2"; shift 2;; --selection) SELECTION="$2"; shift 2;; --no-appearance) APPEARANCE=0; shift;; --world) WORLD="$2"; shift 2;; --map) MAP="$2"; shift 2;; --lighting) LIGHTING="$2"; shift 2;;
  --scenario-json) SCEN_JSON_IN="$2"; shift 2;; --robot-radius) ROBOT_R="$2"; shift 2;; --no-map-check) MAP_CHECK=0; shift;;
  --gui|--use-rviz) shift 2;;   # accepted for run_queue_par.sh compatibility
  *) echo "unknown arg $1" >&2; exit 2;; esac; done
[[ "$SELECTION" == topk_nearest || "$SELECTION" == risk ]] || { echo "--selection must be topk_nearest|risk" >&2; exit 2; }
[[ -f "$SCENE" && -n "$OUT_ROOT" ]] || { echo "need --scene and --out-root" >&2; exit 2; }
[[ "$METHOD" == scot_v2 ]] || { echo "only --method scot_v2 is wired in the Arena harness" >&2; exit 2; }
log() { printf '[arena_scot %s] %s\n' "$(date +%T)" "$*" >&2; }
PY=/opt/arena_venv/bin/python3   # numpy+scipy+rospy+rosbag (system python3 has no scipy)
export PYTHONUNBUFFERED=1        # rospy logs to stderr; redirected to a file it is block-buffered and the harness greps it

source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
# Arena's gazebo.launch overrides GAZEBO_MODEL_PATH (worlds/<world>/models), so model://<name>/sdf/meshes/... of the static library does not resolve and
# mesh models (pallet2, pallet_jack_3, warehouse_shelf, ...) spawn but render invisible. Gazebo also searches ~/.gazebo/models: link the library there
# (inside the container, not persistent, no change to the Arena checkout).
mkdir -p ~/.gazebo/models; for d in /ws/src/arena/simulation-setup/entities/obstacles/static/*/; do ln -sfn "${d%/}" ~/.gazebo/models/$(basename "$d"); done
SCEN_ID=$($PY -c "import yaml;print(yaml.safe_load(open('$SCENE'))['scenario_id'])")
# map: --map > scene arena.map > scene arena.world > map_empty; world: --world > map. NOTE the lighting preset is part of the run id (a different
# lighting must not collide with / be mistaken for another run): non-default lighting appends `__<preset>` to the scene id directory.
[[ -n "$MAP" ]] || MAP=$($PY -c "import yaml;a=yaml.safe_load(open('$SCENE')).get('arena',{}) or {};print(a.get('map') or a.get('world') or 'map_empty')")
[[ -n "$WORLD" ]] || WORLD=$MAP
ARENA_WS=/ws/src/arena/simulation-setup/worlds
[[ -f "$ARENA_WS/$MAP/map/map.yaml" ]] || { echo "unknown map $MAP (no $ARENA_WS/$MAP/map/map.yaml)" >&2; exit 2; }
[[ -z "$SCEN_JSON_IN" || -f "$SCEN_JSON_IN" ]] || { echo "--scenario-json $SCEN_JSON_IN not found" >&2; exit 2; }
SCEN_TAG=$SCEN_ID; [[ "$LIGHTING" == arena_default ]] || SCEN_TAG="${SCEN_ID}__${LIGHTING}"
RUN_DIR="$OUT_ROOT/$SCEN_TAG/$METHOD/run_$SEED"
[[ -e "$RUN_DIR" ]] && { echo "run dir exists: $RUN_DIR" >&2; exit 2; }
mkdir -p "$RUN_DIR"; export ROS_LOG_DIR="$RUN_DIR/roslog"; mkdir -p "$ROS_LOG_DIR"
cp "$SCENE" "$RUN_DIR/scene.yaml"; echo "$EXPORT" > "$RUN_DIR/export_level.txt"
# what ran: the overlay is built from the simulation_framework tree mounted at $SF (symlinks), record both
SF=${SF:?SF not set (start via arena_launch.sh)}
cat $SF/.planner_config > "$RUN_DIR/planner.txt" 2>/dev/null || echo unknown > "$RUN_DIR/planner.txt"
cp /scot_ws/BUILT_FROM.txt "$RUN_DIR/overlay_built_from.txt" 2>/dev/null || echo MISSING > "$RUN_DIR/overlay_built_from.txt"
{ echo "sf $(git -C $SF rev-parse HEAD) doa $(git -C $SF/src/DOA rev-parse HEAD)"; echo "porcelain:"; git -C $SF status --porcelain; git -C $SF/src/DOA status --porcelain; } > "$RUN_DIR/tree_state.txt" 2>&1
YAML_VREF=$(sed -n 's/^  reference_velocity: *\([0-9.]*\).*/\1/p' $SF/src/mpc_planner/mpc_planner_jackalsimulator/config/settings.yaml | head -1)
if [[ -n "$VREF" ]]; then echo "$VREF" > "$RUN_DIR/vref.txt"; echo "override $VREF (yaml $YAML_VREF)" >> "$RUN_DIR/vref.txt"; else echo "$YAML_VREF" > "$RUN_DIR/vref.txt"; echo "yaml $YAML_VREF" >> "$RUN_DIR/vref.txt"; fi
# planner settings the adapter mirrors (the planner reads CONFIG from settings.yaml, the adapter reads ROS params): take them from the same tree
SETTINGS=$SF/src/mpc_planner/mpc_planner_jackalsimulator/config/settings.yaml
RISK=$(sed -n '/^probabilistic:/,/^[a-z]/ s/^  risk: *\([0-9.]*\).*/\1/p' $SETTINGS | head -1)
MAXOBS=$(sed -n 's/^max_obstacles: *\([0-9]*\).*/\1/p' $SETTINGS | head -1)
VMAX=$($PY - <<PYEOF
import re
s = open("$SF/src/mpc_planner/solver_generator/solver_model.py").read()
b = s[s.index("class ContouringSecondOrderUnicycleModel("):]
m = re.search(r"self\.upper_bound = \[([^\]]*)\]", b)
print(m.group(1).split(",")[5].strip())     # [a, w, x, y, psi, v, spline]
PYEOF
)
[[ -n "$RISK" && -n "$MAXOBS" && -n "$VMAX" ]] || { echo "cannot read risk/max_obstacles/v_max from the planner config" >&2; exit 2; }
echo "$SELECTION" > "$RUN_DIR/selection.txt"
echo "risk=$RISK max_obstacles=$MAXOBS selection=$SELECTION v_max=$VMAX appearance=$APPEARANCE goal_tol=$GOAL_TOL goal_settle=$GOAL_SETTLE" > "$RUN_DIR/adapter_settings.txt"
cp /scripts/arena_perception.yaml /scripts/arena_scot_tracker.yaml /scot_ws/src/umap/config/scot_tracker.yaml "$RUN_DIR/" 2>/dev/null
cp /scripts/scot_arena.launch "$RUN_DIR/" 2>/dev/null
cp /scripts/jackal_rgbd.urdf "$RUN_DIR/"
[[ -n "$SCEN_JSON_IN" ]] && cp "$SCEN_JSON_IN" "$RUN_DIR/scenario_json_in.json"

# ---- world (Gazebo) + lighting: a copied world dir when the preset changes the world; map_file stays the original map
$PY $SD/make_world_variant.py --world "$WORLD" --lighting "$LIGHTING" --root $ARENA_WS --map "$MAP" > "$RUN_DIR/world_info.json" 2> "$RUN_DIR/world_variant.log" \
  || { cat "$RUN_DIR/world_variant.log" >&2; echo "FATAL: cannot prepare world $WORLD / lighting $LIGHTING" >&2; exit 2; }
WORLD_FILE=$($PY -c "import json;print(json.load(open('$RUN_DIR/world_info.json'))['world_file'])")
$PY - <<PYEOF
import json
d = json.load(open("$RUN_DIR/world_info.json")); d.update(map="$MAP", world_arg="$WORLD", lighting="$LIGHTING", scene_id="$SCEN_ID", robot_radius=$ROBOT_R)
json.dump(d, open("$RUN_DIR/world_info.json", "w"), indent=1)
PYEOF
echo "$MAP $WORLD_FILE $LIGHTING" > "$RUN_DIR/map_world_lighting.txt"

# ---- scene numbers (world frame = local + arena.offset)
read -r SX SY SYAW GX GY DGX DGY < <($PY - <<PYEOF
import yaml
d=yaml.safe_load(open("$SCENE")); o=d.get("arena",{}).get("offset",[0,0]); r=d["robot"]; dg=d.get("arena",{}).get("dummy_goal",[0.2,0.2])
print(r["start"][0]+o[0], r["start"][1]+o[1], r["start"][2], r["goal"][0]+o[0], r["goal"][1]+o[1], dg[0], dg[1])
PYEOF
)
if [[ -n "$SCEN_JSON_IN" ]]; then   # the per-seed Arena json is authoritative for the spawn pose (world frame)
  read -r JX JY JYAW < <($PY -c "import json;r=json.load(open('$SCEN_JSON_IN'))['robots'][0]['start'];print(r[0],r[1],r[2] if len(r)>2 else 0.0)")
  log "scenario json $SCEN_JSON_IN overrides the start: scene ($SX,$SY,$SYAW) -> ($JX,$JY,$JYAW)"
  SX=$JX; SY=$JY; SYAW=$JYAW
fi
log "world: map=$MAP world_file=$WORLD_FILE lighting=$LIGHTING"
log "scene $SCEN_ID start ($SX,$SY,$SYAW) goal ($GX,$GY) arena dummy goal ($DGX,$DGY) export=$EXPORT duration=${DURATION}s run_dir=$RUN_DIR"

# ---- free-space check (map yaml/png in the world frame): start, goal, straight route for the robot disc, crossers' paths for a pedestrian
if [[ $MAP_CHECK == 1 ]]; then
  $PY $SD/map_check.py check --map "$MAP" --scene "$SCENE" --robot-radius "$ROBOT_R" ${SCEN_JSON_IN:+--start-world $SX $SY} --out "$RUN_DIR/map_check.json" > "$RUN_DIR/map_check.log" 2>&1
  MC=$?
  log "map_check: $(tr -d ' \n' < "$RUN_DIR/map_check.json" | grep -o '"start_clearance":[0-9.e-]*\|"route_min_clearance":[0-9.e-]*\|"ok":[a-z]*' | tr '\n' ' ')"
  if [[ $MC != 0 ]]; then log "FATAL: map_check failed (start/goal/route/crossers not free for the robot, see map_check.json); --no-map-check overrides"; echo "EXIT_REASON=map_check_failed" > "$RUN_DIR/events.txt"; exit 3; fi
fi

# ---- Arena scenario JSON: robot start + a dummy goal OFF the route (Arena's task generator must never see the goal
#      reached, else it resets the world; it lies INSIDE the map wall so MBF finds no plan even before it is killed), no Arena obstacles (scripted crossers + boxes are spawned by arena_scene_node)
SCEN_DIR=$ARENA_WS/$MAP/scenarios; JSON=scot_${SCEN_ID}_s${SEED}_$$.json
if [[ -n "$SCEN_JSON_IN" ]]; then cp "$SCEN_JSON_IN" "$SCEN_DIR/$JSON"; else
cat > "$SCEN_DIR/$JSON" <<J
{"robots":[{"start":[$SX,$SY,$SYAW],"goal":[$DGX,$DGY,0.0]}],"obstacles":{"static":[],"dynamic":[]}}
J
fi
cp "$SCEN_DIR/$JSON" "$RUN_DIR/arena_scenario.json"
PIDS=()
cleanup() {
  log "cleanup"
  for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill -INT "$p" 2>/dev/null; done
  sleep 2
  for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill -TERM "$p" 2>/dev/null; done
  [[ -n "${ARENA_PID:-}" ]] && { kill -INT "$ARENA_PID" 2>/dev/null; wait "$ARENA_PID" 2>/dev/null; }
  rm -f "$SCEN_DIR/$JSON"
}
trap cleanup EXIT

# ---- 1. Arena (venv python for its nodes). The scenario is selected through dynamic_reconfigure (SCENARIO_file) as soon as
#      the task generator server is up and BEFORE its first reset (~10 s sim later); task_generator.yaml is never edited
#      (a config change after the first reset makes the task generator respawn the default scenario's obstacles and
#      teleport the robot; shared-file patching would also break parallel runs). The episode timeout is disabled
#      (timeout:=-1): otherwise Arena resets the world every 60 s.
( source /opt/arena_venv/bin/activate; export JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf
  exec roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=jackal local_planner:=teb \
    map_file:=$MAP world_file:=$WORLD_FILE tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false timeout:=-1 ) > "$RUN_DIR/roslaunch_arena.log" 2>&1 &
ARENA_PID=$!
log "arena launched (pid $ARENA_PID), selecting scenario $JSON via dynamic_reconfigure"
SET=0
for i in $(seq 1 120); do sleep 1
  kill -0 $ARENA_PID 2>/dev/null || { log "ARENA DIED"; break; }
  if rosnode list 2>/dev/null | grep -q "^/task_generator_server$" && rosservice list 2>/dev/null | grep -q "^/task_generator_server/set_parameters$"; then
    rosnode kill /task_generator_filewatcher >/dev/null 2>&1; sleep 2   # its initial push of task_generator.yaml must not override us
    for k in 1 2 3; do
      timeout 20 rosrun dynamic_reconfigure dynparam set /task_generator_server SCENARIO_file "$JSON" > "$RUN_DIR/dynparam_set.log" 2>&1
      sleep 2; [[ "$(rosparam get /task_generator_server/SCENARIO_file 2>/dev/null)" == "$JSON" ]] && { SET=1; break; }
    done
    break
  fi
done
[[ $SET == 1 ]] || { log "FATAL: could not select the scenario"; echo "EXIT_REASON=scenario_not_set" > "$RUN_DIR/events.txt"; exit 3; }
log "scenario selected ($(rosparam get /task_generator_server/SCENARIO_file)), waiting for task_generator_setup_finished"
OK=0
for i in $(seq 1 360); do sleep 1
  kill -0 $ARENA_PID 2>/dev/null || { log "ARENA DIED"; break; }
  # Arena's MBF must never drive: kill it the moment it exists (the dummy goal also lies inside the map wall => no plan)
  rosnode list 2>/dev/null | grep -q "^/jackal/move_base_flex$" && rosnode kill /jackal/move_base_flex /jackal/mbf_cmd_vel_relay /jackal/move_base_legacy_relay >> "$RUN_DIR/kill_mbf.log" 2>&1
  (( i % 4 == 0 )) || continue
  if rosparam get /task_generator_setup_finished 2>/dev/null | grep -qi true && rostopic list 2>/dev/null | grep -q "^/jackal/rgbd/depth/image_raw$"; then OK=1; break; fi
done
[[ $OK == 1 ]] || { log "FATAL: Arena did not come up"; echo "EXIT_REASON=arena_not_up" > "$RUN_DIR/events.txt"; exit 3; }
sleep 3
# ---- 2. disable Arena's own driving: MBF (+ its cmd_vel relay) must not compete with T-MPC
rosnode kill /jackal/move_base_flex /jackal/mbf_cmd_vel_relay /jackal/move_base_legacy_relay > "$RUN_DIR/kill_mbf.log" 2>&1
sleep 2
PUBS=$(rostopic info /jackal/cmd_vel 2>/dev/null | sed -n '/Publishers:/,/Subscribers:/p' | grep -c '^ \*')
log "publishers on /jackal/cmd_vel after killing MBF: $PUBS"
echo "cmd_vel_publishers_after_mbf_kill=$PUBS" >> "$RUN_DIR/events.txt"
timeout 10 rostopic echo -n1 /jackal/odom > "$RUN_DIR/odom_at_ready.txt" 2>&1
read -r OX OY < <(grep -A3 "position:" "$RUN_DIR/odom_at_ready.txt" | awk '/ x:/{x=$2} / y:/{y=$2} END{print x, y}')
log "robot at ready: ($OX, $OY), scenario start ($SX, $SY)"
$PY -c "import sys,math; sys.exit(0 if math.hypot($OX-$SX,$OY-$SY)<0.6 else 1)" || { log "FATAL: robot is not at the scenario start (wrong Arena scenario / unexpected reset)"; echo "EXIT_REASON=robot_not_at_start" >> "$RUN_DIR/events.txt"; exit 3; }
# ---- 3. scripted scene (crossers + boxes)
$PY $SD/arena_scene_node.py _scenario:=$SCENE > "$RUN_DIR/roslaunch_scene.log" 2>&1 &
PIDS+=($!)
for i in $(seq 1 120); do sleep 2; grep -q "spawned .* pedestrians" "$RUN_DIR/roslaunch_scene.log" && break; done
grep -q "spawned .* pedestrians" "$RUN_DIR/roslaunch_scene.log" || { log "FATAL: scene spawn failed"; tail -5 "$RUN_DIR/roslaunch_scene.log" >&2; exit 3; }
# ---- 4. SCOT stack (reference path + goal + pedestrian clock are published together at GO by arena_trigger.py)
APP_BOOL=true; [[ $APPEARANCE == 1 ]] || APP_BOOL=false
roslaunch $SD/scot_arena.launch sx:=$SX sy:=$SY gx:=$GX gy:=$GY export_level:=$EXPORT sigma_a:=$SIGMA_A vref:="$VREF" \
  appearance:=$APP_BOOL risk:=$RISK max_obstacles:=$MAXOBS selection:=$SELECTION v_max:=$VMAX > "$RUN_DIR/roslaunch_scot.log" 2>&1 &
SCOT_PID=$!; PIDS+=($SCOT_PID)
# ---- readiness gate: tracker + adapter alive (/scot/perception_ok True) AND the appearance worker warmed up (/scot/appearance_ready True,
#      latched). No dummy messages: the worker publishes the flag itself after loading CLIP and warming every batch size.
WAIT_ARGS=(--ready --timeout $READY_TIMEOUT); [[ $APPEARANCE == 1 ]] && WAIT_ARGS+=(--appearance)
log "SCOT stack launched, waiting for /scot/perception_ok$([[ $APPEARANCE == 1 ]] && echo ' + /scot/appearance_ready') (timeout ${READY_TIMEOUT} s)"
$PY $SD/arena_wait.py "${WAIT_ARGS[@]}" 2>&1 | tee "$RUN_DIR/perception_ready.txt" >&2
if [[ ${PIPESTATUS[0]} != 0 ]]; then
  log "FATAL: perception not ready ($(tail -1 "$RUN_DIR/perception_ready.txt"))"
  echo "EXIT_REASON=perception_not_ready" >> "$RUN_DIR/events.txt"; exit 3
fi
timeout 10 rostopic echo -n1 /jackal/rgbd/depth/camera_info > "$RUN_DIR/camera_info.txt" 2>&1
timeout 10 rostopic echo -n1 /jackal/rgbd/depth/image_raw/header > "$RUN_DIR/depth_header.txt" 2>&1
rostopic list > "$RUN_DIR/topics_all.txt" 2>&1; rosnode list > "$RUN_DIR/nodes.txt" 2>&1
# ---- 5. recording
TOPICS="/tf /tf_static /clock /jackal/odom /jackal/cmd_vel /mpc/cmd_vel_raw /mpc/status /scot_arena/goal /scot_arena/go \
 /pedsim_simulator/simulated_agents /scot_arena/model_states_20hz /scot/tracks /scot/perception_ok /scot/safety_stop /scot/tracker_ms \
 /scot/tracker_details /doa_obstacles_tmpc /scot/export_dropped /scot/appearance_request /scot/appearance_result /scot/appearance_ready \
 /appearance_worker/stats /umap/3D_bounding_boxes /umap/2D_bounding_boxes /jackal/rgbd/depth/camera_info /jackal/rgbd/rgb/camera_info"  # 2D boxes: image-border truncation (bag_to_csv box columns)
if [[ $DEBUG == 1 ]]; then
  TOPICS="$TOPICS /jackal/rgbd/rgb/image_raw/compressed /jackal/rgbd/depth/cdepth/compressedDepth \
 /mpc_planner_jackalsimulator/markers"
  rosrun image_transport republish raw compressedDepth in:=/jackal/rgbd/depth/image_raw out:=/jackal/rgbd/depth/cdepth > "$RUN_DIR/roslaunch_republish.log" 2>&1 &
  PIDS+=($!)
  # planner / guidance visual markers (names depend on ros_tools VISUALS; recorded by regex below)
fi
rosrun topic_tools throttle messages /gazebo/model_states 20 /scot_arena/model_states_20hz > "$RUN_DIR/roslaunch_throttle.log" 2>&1 &
PIDS+=($!)
sleep 2
REGEX_ARGS=()
[[ $DEBUG == 1 ]] && REGEX_ARGS=(-e "/mpc_planner.*" -e "/guidance.*" -e "/visualization_marker.*")
rosbag record -O "$RUN_DIR/raw.bag" --lz4 $TOPICS "${REGEX_ARGS[@]}" > "$RUN_DIR/roslaunch_bag.log" 2>&1 &
BAG_PID=$!
for i in $(seq 1 20); do [[ -e "$RUN_DIR/raw.bag.active" || -e "$RUN_DIR/raw.bag" ]] && break; sleep 0.5; done
sleep 2
# ---- 6. go: goal for T-MPC + start of the pedestrian script, same sim stamp
$PY $SD/arena_trigger.py $GX $GY $SX $SY > "$RUN_DIR/roslaunch_trigger.log" 2>&1 &
PIDS+=($!)
timeout 15 rostopic echo -n1 /scot_arena/goal > /dev/null 2>&1 || log "WARNING: goal not observed"
log "GO (goal + scripted crossers started)"
WALL_GO=$(date +%s.%N)
$PY $SD/arena_wait.py $DURATION $GX $GY $GOAL_TOL $GOAL_SETTLE | tee -a "$RUN_DIR/events.txt" >&2
WALL_END=$(date +%s.%N)
# ---- 7. stop
log "stopping recording"
kill -INT $BAG_PID 2>/dev/null; wait $BAG_PID 2>/dev/null
[[ -e "$RUN_DIR/raw.bag.active" ]] && { rosbag reindex "$RUN_DIR/raw.bag.active" >/dev/null 2>&1; mv "$RUN_DIR/raw.bag.active" "$RUN_DIR/raw.bag"; }
nodes_alive=$(rosnode list 2>/dev/null | tr '\n' ' '); echo "nodes_at_end=$nodes_alive" >> "$RUN_DIR/events.txt"
kill -INT $SCOT_PID 2>/dev/null; wait $SCOT_PID 2>/dev/null
kill -INT $ARENA_PID 2>/dev/null; wait $ARENA_PID 2>/dev/null; ARENA_PID=""
# real-time factor of the closed-loop phase: sim seconds (arena_wait.py sim_elapsed) / wall seconds between GO and the end of the wait
SIM_EL=$(sed -n 's/.*sim_elapsed=\([0-9.]*\).*/\1/p' "$RUN_DIR/events.txt" | tail -1)
$PY - <<PYEOF
import json
w = $WALL_END - $WALL_GO; s = float("${SIM_EL:-0}" or 0)
json.dump({"wall_s": w, "sim_s": s, "rtf": (s / w) if w > 0 else None}, open("$RUN_DIR/rtf.json", "w"))
PYEOF
log "RTF $(cat "$RUN_DIR/rtf.json")"
# ---- 8. metrics
if [[ $PROCESS == 1 ]]; then
  log "computing metrics"
  # tf2_ros.Buffer (bag_to_csv) needs a master even offline: Arena's is gone, start a throw-away roscore
  rostopic list >/dev/null 2>&1 || { roscore -p 11311 > "$RUN_DIR/roscore_metrics.log" 2>&1 & ROSCORE_PID=$!; sleep 5; }
  $PY $SD/arena_metrics.py --run-dir "$RUN_DIR" --scene "$SCENE" --sigma-a $SIGMA_A --export-level $EXPORT --goal-tol $GOAL_TOL --goal-settle $GOAL_SETTLE --vref "$(head -1 "$RUN_DIR/vref.txt")" --vref-source "$(sed -n 2p "$RUN_DIR/vref.txt" | cut -d' ' -f1)" 2>&1 | tee "$RUN_DIR/metrics.log" >&2
fi
[[ $PROCESS == 1 && -f "$RUN_DIR/raw.bag" ]] && $PY $SD/map_check.py bagtraj --map "$MAP" --bag "$RUN_DIR/raw.bag" --robot-radius "$ROBOT_R" > "$RUN_DIR/map_traj_clearance.json" 2> "$RUN_DIR/map_traj_clearance.log"
if [[ $PROCESS == 1 && -f "$RUN_DIR/planning_metrics.json" ]]; then   # stamp map / world / lighting into planning_metrics.json (arena_metrics.py does not know them)
  $PY - <<PYEOF
import json
p = "$RUN_DIR/planning_metrics.json"; pm = json.load(open(p)); wi = json.load(open("$RUN_DIR/world_info.json"))
try: pm["rtf"] = json.load(open("$RUN_DIR/rtf.json"))
except Exception: pass
pm.update(map=wi["map"], world_file=wi["world_file"], lighting=wi["lighting"],
          world_info={k: wi.get(k) for k in ("map", "world_arg", "world_file", "variant", "lighting", "scene", "source_scene", "source_world", "world_md5", "robot_radius")})
try: pm["map_check"] = json.load(open("$RUN_DIR/map_check.json"))
except Exception: pass
try: pm["map_traj_clearance"] = json.load(open("$RUN_DIR/map_traj_clearance.json"))
except Exception: pass
json.dump(pm, open(p, "w"), indent=1)
PYEOF
fi
[[ -n "${ROSCORE_PID:-}" ]] && kill -INT $ROSCORE_PID 2>/dev/null
log "done $RUN_DIR"
