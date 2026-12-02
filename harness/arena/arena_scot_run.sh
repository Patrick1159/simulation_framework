#!/usr/bin/env bash
# arena_scot_run.sh: one closed-loop episode in Arena-Rosnav (Gazebo + scot_disc RGB-D, harness/arena/scot/robots/scot_disc) with a scripted scene:
# perception front end -> scot_to_tmpc adapter -> T-MPC -> safety gate. Runs INSIDE the scot-arena:noetic container (workspaces /ws = Arena,
# /scot_ws = SCOT overlay, /v11_ws = SCOT front-end overlay, scripts /scripts), under xvfb (arena_launch.sh `scot` mode, which appends --out-root).
#
#   arena_scot_run.sh --frontend FE --scene /scripts/scenes/fb/<...>.yaml --map NAME --floor-z Z --duration S --seed N --start-mode progress \
#       [--export-level det] [--ref-path astar] [--vref V] [--lighting lit] [--v11-arg K:=V ...] [--inject SPEC] [--videos] [--rec-depth] [--rec-rgb] \
#       [--no-process] [--dry-run] --out-root /runs/<id>/data
# Any other argument is fatal ("unknown arg", exit 2).
#
# --frontend gt|dodt|dodtl|fapp|v11velrm|v11velgeo (required): perception front end (scot_arena.launch frontend:=, frontends/frontend_<name>.launch).
#   gt = camera-limited ground truth (gt_frontend.py); dodt / dodtl (DODT with its official YOLO learning module) / fapp = live baselines (src/bf_baselines);
#   v11velrm = SCOT (umap/config/arena_v11_rematch.yaml + crop_mode:=maskfill_letterbox), v11velgeo = SCOT without re-match (arena_v11_geo.yaml).
#   Every front end publishes umap/ScotTrackArray on /frontend/tracks (recorded); the adapter exports with export_level det.
#   v11velrm / v11velgeo are the launch front end `v11`: frontend_v11.launch holds only the bridge v11_to_scotarray.py (/v11/rematch/tracker_details ->
#   /frontend/tracks); the SCOT nodes (umap/launch/arena_v11.launch of the overlay /v11_ws, namespace /v11; its `umap` package has the same name as the
#   v2 one of /scot_ws) run in a separate roslaunch in a subshell that sources /v11_ws on top, started as soon as /clock exists, stopped with SIGINT
#   before the teardown so the K6 logs (<run dir>/kf_log/) flush. Readiness: /scot/perception_ok AND the CLIP node's "ParaClipNode node is running"
#   line in roslaunch_v11.log. Extra recorded topics: /v11/rematch/tracker_details, /v11/umap/3D_bounding_boxes.
#   Written to frontend.txt (the --frontend value), frontend_variant.txt (gt | dodt | dodt_l | fapp | scot_v11velrm | scot_v11velgeo), planning_metrics.json.
# --v11-arg K:=V (repeatable): one extra roslaunch argument for arena_v11.launch; recorded in v11_config.txt.
# --export-level det: accepted for the queue files; det is the only level.
# --ref-path astar: accepted for the queue files; A* is the only reference path: A* on the KNOWN static map (Arena occupancy map + the footprints of
#   the scene's spawned static clutter; robot radius inflation + clearance cost, scot/arena_astar_path.py), computed ONCE before Arena is launched,
#   identical for every front end, no replanning; arena_trigger.py publishes the stored path at GO. Run dir: ref_path_dense.csv, ref_path_points.csv
#   (what T-MPC gets), ref_path_astar.json. No path = EXIT_REASON=astar_failed. Written to ref_path.txt.
# --map NAME: Arena map (worlds/<map>/map/map.yaml); also the Gazebo world. Default: scene yaml arena.map, else arena.world, else map_empty. The
#   scene's coordinates are LOCAL, world = local + scene arena.offset. Free-space check of start, goal and route before launch (map_check.py, robot
#   disc radius = settings.yaml robot_radius, the ONE robot radius: planner, adapter, static channel, map check, metrics): map_check.json, fatal when violated.
# --lighting P: arena_default (default, world as shipped) | dark | lit | lit_shadows: a copied world dir `scot_<world>__<P>` made by make_world_variant.py
#   (the pinned Arena dirs are never edited), passed to Arena as world_file:=. A non-default preset appends `__<P>` to the scene-id directory.
#   Recorded in world_info.json and planning_metrics.json (`map`, `world_file`, `lighting`, `world_info`).
# --floor-z Z: z of the floor in odom for the dodt / fapp ground removal (launch arg floor_z; default: the z of /scot_disc/odom at the start).
#   Written to floor_z.txt.
# --vref V: planner reference velocity (private param ~reference_velocity of the planner node); default: weights.reference_velocity of settings.yaml.
#   Written to vref.txt and planning_metrics.json.
# --start-mode time|progress: time = the scripted agents' clocks start at GO; progress = each sync group starts when the robot's route progress reaches
#   the group's trigger point. Default: the scene's `study.start_mode`, else time. Written to start_mode.txt (mode, source=flag|scene|default).
# --inject SPEC (error-injection study; only with --frontend gt): "passthrough" | "p=SIGMA_P,v=SIGMA_V,c=VISIBLE_FRACTION" (missing keys 0 / 0 / 1):
#   scot/perturb_tracks.py sits between the oracle (remapped to /frontend/tracks_raw, env GT_OUTPUT_TOPIC) and /frontend/tracks: per-track OU position /
#   velocity errors (tau 1 s) and Markov dropout (mean gap 0.5 s), common random numbers per (seed, scene, track, error type). Run dir: inject.json,
#   inject_stats.json, roslaunch_perturb.log; the bag also gets /frontend/tracks_raw.
# --videos: overview video (fixed oblique Gazebo camera `overview_cam`, scot/overview_cams.yaml, one pose per map) and robot-camera video, H.264 mp4 at
#   10 Hz of sim time (arena_video_rec.py), from just before GO to the end, into /videos/<launch id>/{overview,robot}.mp4 (+ .csv frame times); the
#   run dir gets videos.txt, videos.json and overview_cam.json.
# --rec-depth / --rec-rgb: record the raw depth (32FC1) / raw RGB image of every frame in the bag (offline replays of the front ends).
# --no-process: leave the metrics to process_run.sh / post_queue.sh (marker post_pending.txt); default: process_run.sh runs at the end.
# --dry-run: parse the arguments, install the study worlds, check the map, create the run dir with scene.yaml, start_mode.txt and scene_node_args.txt,
#   then exit 0 before anything is launched.
# --duration S: sim seconds after GO; the run ends GOAL_SETTLE s after the robot first came within GOAL_TOL of the goal. --seed: labels the run dir
#   (the scripted scene is deterministic, the sim is not bit-exact).
#
# Planner settings: scot/planner_params.py reads robot_radius, obstacle_radius, risk, max_obstacles, integrator_step (settings.yaml), v_max (T-MPC solver
# model), the largest scripted pedestrian speed (scene generator) and the scene's smallest pedestrian radius, and derives the adapter's margin delta;
# it fails when a value cannot be found. They are passed to scot_arena.launch, which has no defaults for them.
# Static channel (every front end): v2 umap_extract non-ground/ground clouds -> costmap_2d -> DecompUtil half-spaces in the planner. Robot: Arena entity
# `scot_disc` (disc R 0.25 m, RGB-D at x 0.18 m / z 0.55 m), installed by install_robot.sh. Arena's task generator is the patched event-driven one
# (install_tg_patch.sh, SCOT_TG_EVENT_START=1; tg_start.txt records the mode). Teardown: close the bag (SIGINT, wait), then SIGKILL the process tree.
# Timing: phase_times.json (epoch seconds per phase) and metrics_args.txt (the arena_metrics.py arguments, for process_run.sh / post_queue.sh).
#
# Output: <out-root>/<scene_id>/scot_v2/run_<seed>/{raw.bag, planning_metrics.json, tracking_metrics.json, scene_check.json, csv/, roslaunch_*.log,
#   events.txt, scene.yaml, export_level.txt, planner.txt, ...}. The `scot_v2` level is a constant (scripts find runs by data/*/*/run_*).
set -uo pipefail
SD=/scripts
LAUNCH_ID=$(basename "${RUN_DIR:-}")   # arena_launch.sh sets RUN_DIR=/runs/<launch id> in the container env (before the script's own RUN_DIR below)
METHOD=scot_v2   # constant level of the run-dir path (scripts find runs by data/*/*/run_*)
SCENE=""; FRONTEND=""; EXPORT=det; REF_PATH=astar; DURATION=40; SEED=1; OUT_ROOT=""; PROCESS=1; MAP=; LIGHTING=arena_default; VREF=""; REC_DEPTH=0; REC_RGB=0; VIDEOS=0; V11_LARGS=""; FLOOR_Z=""; START_MODE=""; START_MODE_SRC=default; DRY_RUN=0; INJECT=
GOAL_TOL=0.6; GOAL_SETTLE=1   # success = min distance to goal <= GOAL_TOL at any time; run ends GOAL_SETTLE s (sim) after the first entry
READY_TIMEOUT=180             # [s wall] /scot/perception_ok (+ the v1.1 CLIP node for v11velrm / v11velgeo)
while [[ $# -gt 0 ]]; do case "$1" in
  --scene) SCENE="$2"; shift 2;; --frontend) FRONTEND="$2"; shift 2;; --map) MAP="$2"; shift 2;; --floor-z) FLOOR_Z="$2"; shift 2;; --lighting) LIGHTING="$2"; shift 2;;
  --duration) DURATION="$2"; shift 2;; --seed) SEED="$2"; shift 2;; --vref) VREF="$2"; shift 2;; --start-mode) START_MODE="$2"; START_MODE_SRC=flag; shift 2;;
  --export-level) [[ "$2" == det ]] || { echo "--export-level must be det (got $2)" >&2; exit 2; }; shift 2;;
  --ref-path) [[ "$2" == astar ]] || { echo "--ref-path must be astar (got $2)" >&2; exit 2; }; shift 2;;
  --v11-arg) V11_LARGS="$V11_LARGS $2"; shift 2;; --inject) INJECT="$2"; shift 2;; --videos) VIDEOS=1; shift;; --rec-depth) REC_DEPTH=1; shift;; --rec-rgb) REC_RGB=1; shift;;
  --out-root) OUT_ROOT="$2"; shift 2;; --no-process) PROCESS=0; shift;; --dry-run) DRY_RUN=1; shift;;
  *) echo "unknown arg $1" >&2; exit 2;; esac; done
case "$FRONTEND" in gt|dodt|dodtl|fapp|v11velrm|v11velgeo) ;; "") echo "--frontend is required (gt|dodt|dodtl|fapp|v11velrm|v11velgeo)" >&2; exit 2;;
  *) echo "--frontend must be gt|dodt|dodtl|fapp|v11velrm|v11velgeo (got $FRONTEND)" >&2; exit 2;; esac
FRONTEND_NAME=$FRONTEND
case "$FRONTEND" in v11velgeo) FRONTEND=v11; V11_CONFIG=arena_v11_geo.yaml;; v11velrm) FRONTEND=v11; V11_CONFIG=arena_v11_rematch.yaml; V11_LARGS="$V11_LARGS crop_mode:=maskfill_letterbox";; esac   # FRONTEND = the launch front end (frontends/frontend_<name>.launch); FRONTEND_NAME = what the user asked for
case "$FRONTEND" in gt) FE_VARIANT=gt;; dodt) FE_VARIANT=dodt;; dodtl) FE_VARIANT=dodt_l;; fapp) FE_VARIANT=fapp;; v11) FE_VARIANT=scot_$FRONTEND_NAME;; esac   # scot_v11velrm | scot_v11velgeo
[[ -z "$INJECT" || "$FRONTEND" == gt ]] || { echo "--inject needs --frontend gt (got $FRONTEND_NAME)" >&2; exit 2; }
[[ -n "$INJECT" ]] && export GT_OUTPUT_TOPIC=/frontend/tracks_raw   # --inject: the oracle publishes on /frontend/tracks_raw, perturb_tracks.py on /frontend/tracks
[[ -z "$START_MODE" || "$START_MODE" == time || "$START_MODE" == progress ]] || { echo "--start-mode must be time|progress" >&2; exit 2; }
[[ -f "$SCENE" && -n "$OUT_ROOT" ]] || { echo "need --scene and --out-root" >&2; exit 2; }
log() { printf '[arena_scot %s] %s\n' "$(date +%T)" "$*" >&2; }
T_START=$(date +%s.%N)
mark() { [[ -n "${RUN_DIR:-}" && -d "$RUN_DIR" ]] && echo "$1 $(date +%s.%N)" >> "$RUN_DIR/phase_times.tsv"; true; }   # wall-clock epoch seconds, phase_times.json at exit
descendants() { local c; for c in $(pgrep -P "$1" 2>/dev/null); do echo "$c"; descendants "$c"; done; }
hard_kill() { local pids; pids=$(descendants $$); [[ -n "$pids" ]] && kill -KILL $pids 2>/dev/null; true; }   # the container is --rm: nothing persists, no graceful escalation
write_phase_json() {
  [[ -f "$RUN_DIR/phase_times.tsv" ]] && awk 'BEGIN{printf "{"} {printf "%s\"%s\": %s", (NR>1?", ":""), $1, $2} END{print "}"}' "$RUN_DIR/phase_times.tsv" > "$RUN_DIR/phase_times.json"
}
PY=/opt/arena_venv/bin/python3   # numpy+scipy+rospy+rosbag (system python3 has no scipy)
export PYTHONUNBUFFERED=1        # rospy logs to stderr; redirected to a file it is block-buffered and the harness greps it

source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
# Arena's gazebo.launch overrides GAZEBO_MODEL_PATH (worlds/<world>/models), so model://<name>/sdf/meshes/... of the static library does not resolve and
# mesh models (pallet2, pallet_jack_3, warehouse_shelf, ...) spawn but render invisible. Gazebo also searches ~/.gazebo/models: link the library there
# (inside the container, not persistent, no change to the Arena checkout).
mkdir -p ~/.gazebo/models; for d in /ws/src/arena/simulation-setup/entities/obstacles/static/*/; do ln -sfn "${d%/}" ~/.gazebo/models/$(basename "$d"); done
SCEN_ID=$($PY -c "import yaml;print(yaml.safe_load(open('$SCENE'))['scenario_id'])")
# map: --map > scene arena.map > scene arena.world > map_empty; the Gazebo world is the map's. NOTE the lighting preset is part of the run id (a different
# lighting must not collide with / be mistaken for another run): non-default lighting appends `__<preset>` to the scene id directory.
[[ -n "$MAP" ]] || MAP=$($PY -c "import yaml;a=yaml.safe_load(open('$SCENE')).get('arena',{}) or {};print(a.get('map') or a.get('world') or 'map_empty')")
WORLD=$MAP
ARENA_WS=/ws/src/arena/simulation-setup/worlds
# study worlds scot_m1..m4: made visible to Arena BEFORE the existence check (the check below is the first reader). Failure is not fatal here: for a
# study map the check below then reports the missing map, for every other map nothing changes.
INSTALL_WORLDS_OUT=$(SCRIPTS=$SD ARENA_WORLDS=$ARENA_WS bash $SD/install_worlds.sh 2>&1) || log "WARNING: install_worlds.sh failed: $INSTALL_WORLDS_OUT"
[[ -f "$ARENA_WS/$MAP/map/map.yaml" ]] || { echo "unknown map $MAP (no $ARENA_WS/$MAP/map/map.yaml)" >&2; exit 2; }
SCEN_TAG=$SCEN_ID; [[ "$LIGHTING" == arena_default ]] || SCEN_TAG="${SCEN_ID}__${LIGHTING}"
RUN_DIR="$OUT_ROOT/$SCEN_TAG/$METHOD/run_$SEED"
[[ -e "$RUN_DIR" ]] && { echo "run dir exists: $RUN_DIR" >&2; exit 2; }
mkdir -p "$RUN_DIR"; export ROS_LOG_DIR="$RUN_DIR/roslog"; mkdir -p "$ROS_LOG_DIR"
dump_affinity() {   # <label>: affinity of every process (all threads of a process share it unless a library pinned them: `taskset -a` lists per thread, uniq'd per process here)
  [[ -n "${RUN_DIR:-}" ]] || return 0
  { echo "== $1 $(date +%s.%N)"; for pid in $(ps -eo pid=); do
      [[ -r /proc/$pid/comm ]] || continue
      echo "$pid $(cat /proc/$pid/comm) | $(taskset -a -pc $pid 2>/dev/null | sed 's/.*: //' | sort | uniq -c | tr '\n' ';') | $(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null | cut -c1-110)"
    done; } >> "$RUN_DIR/affinity.txt" 2>/dev/null; true
}
{ [[ -f "$(dirname "$OUT_ROOT")/t_launch.txt" ]] && echo "docker_launch $(cat "$(dirname "$OUT_ROOT")/t_launch.txt")"; echo "container_start $T_START"; } > "$RUN_DIR/phase_times.tsv"
echo "$FRONTEND_NAME" > "$RUN_DIR/frontend.txt"; echo "$FE_VARIANT" > "$RUN_DIR/frontend_variant.txt"; echo "$REF_PATH" > "$RUN_DIR/ref_path.txt"
SCENE_KEY=$(basename "$SCENE" .yaml)
if [[ -n "$INJECT" ]]; then   # --inject SPEC: levels + seeds of the error injection (perturb_tracks.py --describe validates SPEC)
  $PY $SD/perturb_tracks.py --describe "$INJECT" "$SEED" "$SCENE_KEY" > "$RUN_DIR/inject.json" || { echo "bad --inject $INJECT" >&2; exit 2; }
fi
cp "$SCENE" "$RUN_DIR/scene.yaml"; echo "$EXPORT" > "$RUN_DIR/export_level.txt"
# run -> pilot variant mapping (scene.yaml `pilot:` block, written by make_pilot_scenes.py; empty fields for non-pilot scenes)
$PY - <<PYEOF
import csv, yaml
d = yaml.safe_load(open("$RUN_DIR/scene.yaml")); pl = d.get("pilot") or {}; st = d.get("study") or {}
with open("$RUN_DIR/variant.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["launch_id", "scenario_id", "variant", "skin_mode", "seed", "seed_role", "cell_base", "frontend", "frontend_variant", "ref_path", "videos"])
    w.writerow(["${LAUNCH_ID}", d.get("scenario_id"), pl.get("variant", ""), pl.get("skin_mode", ""), pl.get("seed", ""), pl.get("seed_role", ""), pl.get("cell_base", st.get("cell", "")), "$FRONTEND_NAME", "$FE_VARIANT", "$REF_PATH", $VIDEOS])
PYEOF
[[ -n "$INSTALL_WORLDS_OUT" ]] && echo "$INSTALL_WORLDS_OUT" > "$RUN_DIR/install_worlds.log"
# SCOT pedestrian skins (skins/install_skins.sh, LICENSES_ASSETS.md): entity symlinks + ~/.gazebo/models mesh links. A scene that uses an arena_scot_* skin whose entity or
# meshes are missing is fatal (the node would silently fall back to actor1 and the appearance dose would be void).
if [[ -f $SD/install_skins.sh ]]; then
  SCRIPTS=$SD bash $SD/install_skins.sh > "$RUN_DIR/install_skins.log" 2>&1 || log "WARNING: install_skins.sh failed (see install_skins.log)"
  bash $SD/install_skins.sh --check "$SCENE" >> "$RUN_DIR/install_skins.log" 2>&1 || { cat "$RUN_DIR/install_skins.log" >&2; echo "EXIT_REASON=skin_missing" > "$RUN_DIR/events.txt"; exit 4; }
fi
# start mode: --start-mode > scene `study.start_mode` > time; the node gets it as ~start_mode (a node that does not know the parameter ignores it)
if [[ -z "$START_MODE" ]]; then
  START_MODE=$($PY -c "import yaml;print(((yaml.safe_load(open('$SCENE')) or {}).get('study') or {}).get('start_mode') or '')")
  if [[ -n "$START_MODE" ]]; then START_MODE_SRC=scene; else START_MODE=time; START_MODE_SRC=default; fi
fi
[[ "$START_MODE" == time || "$START_MODE" == progress ]] || { echo "start mode must be time|progress (got '$START_MODE', from $START_MODE_SRC)" >&2; exit 2; }
printf '%s\nsource=%s\n' "$START_MODE" "$START_MODE_SRC" > "$RUN_DIR/start_mode.txt"
SCENE_NODE_ARGS=(_scenario:=$SCENE _start_mode:=$START_MODE)
printf '%s\n' "${SCENE_NODE_ARGS[@]}" > "$RUN_DIR/scene_node_args.txt"
log "start mode: $START_MODE ($START_MODE_SRC)"
if [[ $DRY_RUN == 1 ]]; then log "dry run: $RUN_DIR (map $MAP, world $WORLD, start mode $START_MODE); nothing launched"; exit 0; fi
# what ran: the overlay is built from the simulation_framework tree mounted at $SF (symlinks), record both
SF=${SF:?SF not set (start via arena_launch.sh)}
cat $SF/.planner_config > "$RUN_DIR/planner.txt" 2>/dev/null || echo unknown > "$RUN_DIR/planner.txt"
cp /scot_ws/BUILT_FROM.txt "$RUN_DIR/overlay_built_from.txt" 2>/dev/null || echo MISSING > "$RUN_DIR/overlay_built_from.txt"
{ echo "sf $(git -C $SF rev-parse HEAD) doa $(git -C $SF/src/DOA rev-parse HEAD)"; echo "porcelain:"; git -C $SF status --porcelain; git -C $SF/src/DOA status --porcelain; } > "$RUN_DIR/tree_state.txt" 2>&1
# planner settings the adapter mirrors (the planner reads CONFIG from settings.yaml, the adapter reads ROS params), from the same tree: scot/planner_params.py
# (fails when a value cannot be found). Margin delta [m] (scot_bridge.chord_margin, added by scot_to_tmpc.py to every exported obstacle radius):
# R = robot_radius + smallest pedestrian radius of the scene, v_c = v_max + largest scripted pedestrian speed, dt = integrator_step. The adapter derives the
# same number from the same launch args (r_ped, v_ped_max, dt); it is computed here only to record it (adapter_settings.txt, planning_metrics.json).
PP=$($PY $SD/planner_params.py --sf "$SF" --scene "$SCENE") || { echo "$PP" >&2; echo "cannot derive the planner parameters (scot/planner_params.py)" >&2; exit 2; }
eval "$PP"   # YAML_VREF RISK MAXOBS VMAX ROBOT_R OBS_R DT V_PED_MAX R_PED MARGIN_DELTA
echo "$PP" > "$RUN_DIR/planner_params.txt"
if [[ -n "$VREF" ]]; then echo "$VREF" > "$RUN_DIR/vref.txt"; echo "override $VREF (yaml $YAML_VREF)" >> "$RUN_DIR/vref.txt"; else echo "$YAML_VREF" > "$RUN_DIR/vref.txt"; echo "yaml $YAML_VREF" >> "$RUN_DIR/vref.txt"; fi
echo "robot_radius=$ROBOT_R obstacle_radius_planner=$OBS_R (settings.yaml, used only for an exported obstacle without its own radius) margin_delta=$MARGIN_DELTA (added by scot_to_tmpc.py to every exported obstacle radius); metrics: robot_radius from here, GT pedestrian radius from the scene yaml" > "$RUN_DIR/radii.txt"
echo "frontend=$FRONTEND risk=$RISK max_obstacles=$MAXOBS v_max=$VMAX r_robot=$ROBOT_R r_obstacle=$OBS_R margin_delta=$MARGIN_DELTA (r_ped=$R_PED v_ped_max=$V_PED_MAX dt=$DT) goal_tol=$GOAL_TOL goal_settle=$GOAL_SETTLE" > "$RUN_DIR/adapter_settings.txt"
cp /scripts/arena_perception.yaml "$RUN_DIR/" 2>/dev/null
if [[ $FRONTEND == v11 ]]; then   # the v1.1 overlay (OVERLAY_V11 of arena_launch.sh, mounted at /v11_ws, built from the v1.1 DOA tree)
  [[ -f /v11_ws/devel/setup.bash ]] || { echo "--frontend v11 needs the v1.1 overlay at /v11_ws (arena_launch.sh with OVERLAY_V11=<overlay>, built with OV=/v11_ws build_overlay.sh)" >&2; exit 2; }
  cp /v11_ws/BUILT_FROM.txt "$RUN_DIR/v11_overlay_built_from.txt" 2>/dev/null || echo MISSING > "$RUN_DIR/v11_overlay_built_from.txt"
  V11_UMAP=$(readlink -f /v11_ws/src/umap)
  { echo "v11 umap $V11_UMAP"; git -C "$V11_UMAP" rev-parse HEAD 2>&1; git -C "$V11_UMAP" status --porcelain 2>&1; } > "$RUN_DIR/v11_tree_state.txt"
  cp "$V11_UMAP/config/$V11_CONFIG" "$V11_UMAP/launch/arena_v11.launch" "$RUN_DIR/" 2>/dev/null
  cp /scot_ws/src/mpc_nav/scripts/v11_to_scotarray.py "$RUN_DIR/" 2>/dev/null
  mkdir -p "$RUN_DIR/kf_log"
  echo "v11 config $V11_CONFIG frontend $FRONTEND_NAME extra_launch_args=$V11_LARGS" > "$RUN_DIR/v11_config.txt"
fi
cp /scripts/scot_arena.launch "$RUN_DIR/" 2>/dev/null; cp -r /scripts/frontends "$RUN_DIR/frontends" 2>/dev/null; cp /scot_ws/src/mpc_nav/scripts/gt_frontend.py "$RUN_DIR/" 2>/dev/null
cp -r /scripts/robots/scot_disc "$RUN_DIR/robot_entity"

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
log "world: map=$MAP world_file=$WORLD_FILE lighting=$LIGHTING"
log "scene $SCEN_ID start ($SX,$SY,$SYAW) goal ($GX,$GY) arena dummy goal ($DGX,$DGY) export=$EXPORT duration=${DURATION}s run_dir=$RUN_DIR"

# ---- pre-launch chores (2026-11-25 harness speed): free-space check (map yaml/png in the world frame: start, goal, straight route for the robot disc, crossers' paths for a pedestrian),
#      static world as small files (static_map/, static_map.json, clutter.csv: Part D input, known static map of the planner grid) and the reference path A* (--ref-path astar: known static map +
#      scene clutter, once, ROS-free, ~1 s) run in the BACKGROUND, in parallel with Arena's bring-up; join_chores (after the scenario is selected, before the scene is spawned) waits for them
#      and keeps the old fatal exits and EXIT_REASONs. None of them reads anything Arena produces.
$PY $SD/map_check.py check --map "$MAP" --scene "$SCENE" --robot-radius "$ROBOT_R" --out "$RUN_DIR/map_check.json" > "$RUN_DIR/map_check.log" 2>&1 &
MC_PID=$!
$PY $SD/export_static_map.py --map "$MAP" --scene "$SCENE" --out-dir "$RUN_DIR" > "$RUN_DIR/export_static_map.log" 2>&1 &
EX_PID=$!
$PY $SD/arena_astar_path.py --map "$MAP" --scene "$SCENE" --start $SX $SY --goal $GX $GY --robot-radius "$ROBOT_R" --out-dir "$RUN_DIR" > "$RUN_DIR/ref_path_astar.log" 2>&1 &
AS_PID=$!
join_chores() {
  wait $MC_PID; MC=$?
  log "map_check: $(tr -d ' \n' < "$RUN_DIR/map_check.json" | grep -o '"start_clearance":[0-9.e-]*\|"route_min_clearance":[0-9.e-]*\|"ok":[a-z]*' | tr '\n' ' ')"
  if [[ $MC != 0 ]]; then log "FATAL: map_check failed (start/goal/route/crossers not free for the robot, see map_check.json)"; echo "EXIT_REASON=map_check_failed" > "$RUN_DIR/events.txt"; exit 3; fi
  wait $EX_PID || { log "FATAL: static map export failed: $(tail -1 "$RUN_DIR/export_static_map.log")"; echo "EXIT_REASON=static_map_export_failed" > "$RUN_DIR/events.txt"; exit 3; }
  wait $AS_PID || { log "FATAL: A* reference path failed: $(tail -1 "$RUN_DIR/ref_path_astar.log")"; echo "EXIT_REASON=astar_failed" > "$RUN_DIR/events.txt"; exit 3; }
  log "$(tail -1 "$RUN_DIR/ref_path_astar.log")"
  mark chores_done
}
# ---- Arena scenario JSON: robot start + a dummy goal OFF the route (Arena's task generator must never see the goal
#      reached, else it resets the world; it lies INSIDE the map wall so MBF finds no plan even before it is killed), no Arena obstacles (scripted crossers + boxes are spawned by arena_scene_node)
SCEN_DIR=$ARENA_WS/$MAP/scenarios; JSON=scot_${SCEN_ID}_s${SEED}_$(hostname)_$$.json   # hostname = container id: parallel containers share this dir and have equal PIDs
cat > "$SCEN_DIR/$JSON" <<J
{"robots":[{"start":[$SX,$SY,$SYAW],"goal":[$DGX,$DGY,0.0]}],"obstacles":{"static":[],"dynamic":[]}}
J
cp "$SCEN_DIR/$JSON" "$RUN_DIR/arena_scenario.json"
{ echo "DISPLAY=${DISPLAY:-}"; echo "SCOT_RENDER=${SCOT_RENDER:-cpu}"; glxinfo -B 2>/dev/null | grep -i "OpenGL renderer\|OpenGL vendor\|direct rendering"; } > "$RUN_DIR/render.txt" 2>&1   # which GL stack rendered the cameras
PIDS=(); BAG_PID=""; V11_PID=""
close_bag() {   # SIGINT, wait for the recorder to finish writing, reindex if it was cut short
  [[ -n "$BAG_PID" ]] || return 0
  kill -INT $BAG_PID 2>/dev/null; wait $BAG_PID 2>/dev/null; BAG_PID=""
  [[ -e "$RUN_DIR/raw.bag.active" ]] && { rosbag reindex "$RUN_DIR/raw.bag.active" >/dev/null 2>&1; mv "$RUN_DIR/raw.bag.active" "$RUN_DIR/raw.bag"; }
  true
}
cleanup() {
  log "cleanup"
  close_bag
  stop_videos
  stop_v11
  hard_kill
  rm -f "$SCEN_DIR/$JSON"
  mark exit; write_phase_json
}
trap cleanup EXIT
STACK_ARGS=(vref:="$VREF" risk:=$RISK max_obstacles:=$MAXOBS v_max:=$VMAX r_robot:=$ROBOT_R r_obstacle:=$OBS_R dt:=$DT r_ped:=$R_PED v_ped_max:=$V_PED_MAX
  scene:=$RUN_DIR/scene.yaml static_map_dir:=$RUN_DIR/static_map clutter_csv:=$RUN_DIR/clutter.csv)
# SCOT v1.1 nodes (frontend v11): own roslaunch, in a subshell that puts the v1.1 overlay (its `umap` shadows the v2 one) in front. Started as soon as /clock exists (the
# CLIP worker is the slow loader), in parallel with Arena's bring-up. K6 logs -> $RUN_DIR/kf_log (gzip CSV, written at the node's shutdown).
maybe_start_v11() {
  [[ $FRONTEND == v11 && -z "$V11_PID" ]] || return 0
  rostopic list 2>/dev/null | grep -q '^/clock$' || return 0
  ( set +u; source /v11_ws/devel/setup.bash
    export PYTHONUNBUFFERED=1
    exec roslaunch umap arena_v11.launch config:=$V11_CONFIG depth_topic:=/scot_disc/rgbd/depth/image_raw rgb_topic:=/scot_disc/rgbd/rgb/image_raw kf_log_dir:=$RUN_DIR/kf_log use_appearance:=true legacy_velmeas:=true masktrack_fixed_frame:=odom $V11_LARGS ) > "$RUN_DIR/roslaunch_v11.log" 2>&1 &
  V11_PID=$!; PIDS+=($V11_PID); mark v11_launched; log "SCOT v1.1 nodes launched (pid $V11_PID, namespace /v11), parallel to Arena's bring-up"
}
VID_PIDS=()
stop_videos() {   # SIGINT lets arena_video_rec.py finalise the mp4 (moov atom); at most 20 s; videos.txt = what was written
  [[ ${#VID_PIDS[@]} -gt 0 ]] || return 0
  for p in "${VID_PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  for w in $(seq 1 80); do alive=0; for p in "${VID_PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done; [[ $alive == 0 ]] && break; sleep 0.25; done
  VID_PIDS=()
  $PY - <<PYEOF
import csv, json, os
d = "$VIDEO_DIR"; host = os.environ.get("VIDEOS_HOST_ROOT", "/data/scot_pilot/videos") + "/" + os.path.basename(d.rstrip("/")); out = {}; lines = []
for name, tname in (("overview", "overview_times.csv"), ("robot", "robot_cam_times.csv")):
    p = os.path.join(d, name + ".mp4")
    if not os.path.exists(p): continue
    rows = list(csv.DictReader(open(p + ".csv")))
    t_go = next((float(r["sim_t"]) - float(r["t_go"]) for r in rows if r["t_go"] != ""), None)
    out[name] = {"path_host": host + "/" + name + ".mp4", "bytes": os.path.getsize(p), "fps": 10.0, "n_frames": len(rows), "t0_sim_s": float(rows[0]["sim_t"]) if rows else None,
                 "t_last_sim_s": float(rows[-1]["sim_t"]) if rows else None, "t_go_sim_s": t_go, "frame_times_csv": host + "/" + name + ".mp4.csv", "size": "640x480",
                 "note": "frame k was written at sim time sim_t[k] (>= 0.1 s apart); playback at 10 fps is NOT sim real time when frames were dropped: use the csv. Frame k shows sim time sim_t[k]."}
    with open(os.path.join("$RUN_DIR", tname), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["t"]); [w.writerow([r["sim_t"]]) for r in rows]
    lines.append("%s %d bytes, %d frames, t0_sim %s, fps 10, t_go_sim %s" % (out[name]["path_host"], out[name]["bytes"], len(rows), out[name]["t0_sim_s"], t_go))
json.dump(out, open("$RUN_DIR/videos.json", "w"), indent=1); open("$RUN_DIR/videos.txt", "w").write("\n".join(lines) + "\n")
PYEOF
  mark videos_closed
}
stop_v11() {   # SIGINT lets the v1.1 nodes close their gzip logs (the hard kill of the teardown would truncate them); at most 25 s
  [[ -n "$V11_PID" ]] || return 0
  kill -INT $V11_PID 2>/dev/null
  for w in $(seq 1 100); do kill -0 $V11_PID 2>/dev/null || break; sleep 0.25; done
  V11_PID=""; mark v11_stopped
}

# ---- 1. Arena (venv python for its nodes). The scenario is selected through dynamic_reconfigure (SCENARIO_file) as soon as
#      the task generator server is up and BEFORE its first reset (~10 s sim later); task_generator.yaml is never edited
#      (a config change after the first reset makes the task generator respawn the default scenario's obstacles and
#      teleport the robot; shared-file patching would also break parallel runs). The episode timeout is disabled
#      (timeout:=-1): otherwise Arena resets the world every 60 s.
bash $SD/install_robot.sh > "$RUN_DIR/install_robot.log" 2>&1 || { cat "$RUN_DIR/install_robot.log" >&2; echo "EXIT_REASON=robot_entity_missing" > "$RUN_DIR/events.txt"; exit 3; }
TG_MODE=fixed; TG_NOTE=""
# env-gated patch of the task generator (atomic, idempotent; see install_tg_patch.sh); no patch = Arena as shipped
if bash $SD/install_tg_patch.sh > "$RUN_DIR/install_tg_patch.log" 2>&1; then TG_MODE=event; TG_NOTE="patched task generator, SCOT_TG_EVENT_START=1"
else TG_NOTE="install_tg_patch.sh failed (see install_tg_patch.log): fixed sleeps"; log "WARNING: $TG_NOTE"; fi
printf '%s\n%s\n' "$TG_MODE" "$TG_NOTE" > "$RUN_DIR/tg_start.txt"
( source /opt/arena_venv/bin/activate
  [[ $TG_MODE == event ]] && export SCOT_TG_EVENT_START=1
  exec roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=scot_disc local_planner:=teb \
    map_file:=$MAP world_file:=$WORLD_FILE tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false timeout:=-1 ) > "$RUN_DIR/roslaunch_arena.log" 2>&1 &
ARENA_PID=$!
mark arena_launched
log "arena launched (pid $ARENA_PID), selecting scenario $JSON via dynamic_reconfigure"
SET=0
for i in $(seq 1 240); do sleep 0.5
  kill -0 $ARENA_PID 2>/dev/null || { log "ARENA DIED"; break; }
  maybe_start_v11
  if rosnode list 2>/dev/null | grep -q "^/task_generator_server$" && rosservice list 2>/dev/null | grep -q "^/task_generator_server/set_parameters$"; then
    rosnode kill /task_generator_filewatcher >/dev/null 2>&1   # its initial push of task_generator.yaml must not override us
    for w in $(seq 1 10); do rosnode list 2>/dev/null | grep -q "^/task_generator_filewatcher$" || break; sleep 0.2; done   # (was: sleep 2) wait until it is gone
    for k in 1 2 3; do
      timeout 20 rosrun dynamic_reconfigure dynparam set /task_generator_server SCENARIO_file "$JSON" > "$RUN_DIR/dynparam_set.log" 2>&1
      for w in $(seq 1 10); do [[ "$(rosparam get /task_generator_server/SCENARIO_file 2>/dev/null)" == "$JSON" ]] && { SET=1; break; }; sleep 0.2; done   # (was: sleep 2, then check)
      [[ $SET == 1 ]] && break
    done
    break
  fi
done
mark scenario_set
[[ $SET == 1 ]] || { log "FATAL: could not select the scenario"; echo "EXIT_REASON=scenario_not_set" > "$RUN_DIR/events.txt"; exit 3; }
rosparam set /scot/scenario_selected true   # the patched task generator (SCOT_TG_EVENT_START=1) starts its first reset_task when this is true and the robot publishes odometry; ignored by an unpatched one
mark scenario_flag_set
join_chores
# ---- the SCOT stack + its throttles + the armed trigger (2026-11-25: launched at the scene gate = Arena's first reset_task is over and the robot stands at the start, in parallel with the scene
#      spawn; was: after arena_ready + the odom check). Reference path + goal + pedestrian clock are published together at GO by arena_trigger.py, started here ARMED: python start-up,
#      publisher registration and the path file are done, it waits for $RUN_DIR/go_fire (created at GO) and then runs the unchanged sequence (preroll, pre_go, goal + path + go).
STACK_LAUNCHED=0; TRIG_PID=""
launch_stack() {
  [[ $STACK_LAUNCHED == 0 ]] || return 0
  STACK_LAUNCHED=1
  echo "static_channel=true planner=$(cat "$RUN_DIR/planner.txt")" > "$RUN_DIR/static_channel.txt"
  cp /scripts/arena_static_costmap.yaml "$RUN_DIR/" 2>/dev/null
  [[ -n "$FLOOR_Z" ]] || FLOOR_Z=$(grep -A3 "position:" "$RUN_DIR/odom_at_ready.txt" | awk '/ z:/{z=$2} END{print (z==""?"0.0":z)}')
  echo "$FLOOR_Z" > "$RUN_DIR/floor_z.txt"
  if [[ -n "$INJECT" ]]; then   # error injection between the oracle and the bridge (before the front end, so no oracle message is missed)
    $PY $SD/perturb_tracks.py _spec:="$INJECT" _seed:=$SEED _scene_key:="$SCENE_KEY" _stats_file:=$RUN_DIR/inject_stats.json > "$RUN_DIR/roslaunch_perturb.log" 2>&1 &
    PIDS+=($!)
  fi
  roslaunch $SD/scot_arena.launch frontend:=$FRONTEND floor_z:=$FLOOR_Z "${STACK_ARGS[@]}" > "$RUN_DIR/roslaunch_scot.log" 2>&1 &
  SCOT_PID=$!; PIDS+=($SCOT_PID); mark stack_launched
  # pre-GO metadata + throttles (item 3): the static costmap wait runs in the background from here (same command and file; its timeout now also covers the perception warm-up that precedes the join), the
  # throttles start as soon as the stack is launched (topic_tools throttle subscribes lazily; their source topics exist or appear within seconds)
  timeout $((READY_TIMEOUT + 40)) rostopic echo -n1 /static_costmap/costmap_node/costmap/costmap/info > "$RUN_DIR/static_costmap_info.txt" 2> "$RUN_DIR/static_costmap_info.err" &   # (stderr apart: the "does not appear to be published yet" warning of a not-yet-advertised topic must not enter the file)
  COSTMAP_PID=$!
  rosrun topic_tools throttle messages /gazebo/model_states 20 /scot_arena/model_states_20hz > "$RUN_DIR/roslaunch_throttle.log" 2>&1 &
  PIDS+=($!)
  # the grid T-MPC reads (decayed perceived grid + known static map, static_decay_gate.py) at 3 Hz; the perceived-only grid below keeps the meaning of the perception metrics
  rosrun topic_tools throttle messages /static_costmap/planner_costmap 3 /scot_arena/static_costmap_planner_3hz > "$RUN_DIR/roslaunch_throttle_planner_costmap.log" 2>&1 &
  PIDS+=($!)
  # costmap grid at 3 Hz for debugging / the renderer (the full 15 Hz grid is 1.2 MB/s)
  rosrun topic_tools throttle messages /static_costmap/costmap_node/costmap/costmap 3 /scot_arena/static_costmap_3hz > "$RUN_DIR/roslaunch_throttle_costmap.log" 2>&1 &
  PIDS+=($!)

  TRIG_EXTRA=(_path_file:=$RUN_DIR/ref_path_points.csv)   # the stored A* path, published once at GO
  $PY $SD/arena_trigger.py $GX $GY $SX $SY "${TRIG_EXTRA[@]}" _fire_file:=$RUN_DIR/go_fire > "$RUN_DIR/roslaunch_trigger.log" 2>&1 &
  TRIG_PID=$!; PIDS+=($TRIG_PID); mark trigger_armed
}
# ---- scripted scene, started EARLY (2026-11-25 harness speed): as soon as Arena's first reset_task is over (latched /scenario_reset) and the robot model stands at the scenario start,
#      i.e. in parallel with the rospy.sleep(5) Arena does before it sets task_generator_setup_finished. reset_task only deletes / moves the obstacles it spawned itself (its _known_obstacles),
#      and moves the robot; our `ped*` / `clutter_*` models are not touched (notes of the speed spec). The scene node itself is unchanged.
( $PY $SD/arena_wait_reset.py --x $SX --y $SY --tol 0.6 --timeout 150 > "$RUN_DIR/scene_gate.log" 2>&1 \
    && { mark scene_node_started; : > "$RUN_DIR/scene_gate_open"; exec $PY $SD/arena_scene_node.py "${SCENE_NODE_ARGS[@]}" > "$RUN_DIR/roslaunch_scene.log" 2>&1; } ) &
SCENE_PID=$!; PIDS+=($SCENE_PID)
log "scenario selected ($(rosparam get /task_generator_server/SCENARIO_file)), waiting for task_generator_setup_finished"
OK=0
for i in $(seq 1 720); do sleep 0.25
  kill -0 $ARENA_PID 2>/dev/null || { log "ARENA DIED"; break; }
  maybe_start_v11
  [[ -e "$RUN_DIR/scene_gate_open" && -n "$FLOOR_Z" ]] && launch_stack   # (no --floor-z: the stack waits for the odom check below)
  # Arena's MBF must never drive: kill it the moment it exists (the dummy goal also lies inside the map wall => no plan)
  rosnode list 2>/dev/null | grep -q "^/scot_disc/move_base_flex$" && rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay >> "$RUN_DIR/kill_mbf.log" 2>&1
  (( i % 2 == 0 )) || continue   # (was: every 4 s) check every second
  if rosparam get /task_generator_setup_finished 2>/dev/null | grep -qi true && rostopic list 2>/dev/null | grep -q "^/scot_disc/rgbd/depth/image_raw$"; then OK=1; break; fi
done
[[ $OK == 1 ]] || { log "FATAL: Arena did not come up"; echo "EXIT_REASON=arena_not_up" > "$RUN_DIR/events.txt"; exit 3; }
mark arena_ready
# ---- 2. disable Arena's own driving: MBF (+ its cmd_vel relay) must not compete with T-MPC. (was: sleep 3 + kill + sleep 2) wait until MBF has
#      appeared (killed in the loop above or here), kill it, wait until it is gone; at most 3 s each
# one check (2026-11-25): the polling loop above kills MBF the moment it exists, so normally it is already gone (kill_mbf.log); only if it is still listed: kill it and wait until it is gone.
# (the old "wait until MBF appears" loop always ran out its 3 s + rosnode list time: arena_ready -> odom_at_ready was 8.9-9.6 s)
if rosnode list 2>/dev/null | grep -q "^/scot_disc/move_base_flex$"; then
  rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay >> "$RUN_DIR/kill_mbf.log" 2>&1
  for w in $(seq 1 15); do rosnode list 2>/dev/null | grep -q "^/scot_disc/move_base_flex$" || break; sleep 0.2; done
fi
# (2026-11-25: counts only Arena's MBF publishers; the SCOT stack, launched earlier now, has its own /safety_gate publisher on this topic)
PUBS=$(rostopic info /scot_disc/cmd_vel 2>/dev/null | sed -n '/Publishers:/,/Subscribers:/p' | grep '^ \*' | awk '{print $2}' | grep -c 'move_base_flex\|mbf_cmd_vel_relay\|move_base_legacy_relay')
log "Arena MBF publishers on /scot_disc/cmd_vel after killing MBF: $PUBS"
echo "cmd_vel_publishers_after_mbf_kill=$PUBS" >> "$RUN_DIR/events.txt"
# pre-GO metadata (item 3): camera_info and the depth header exist as soon as arena is ready: captured in the background, same commands and files as before
timeout 10 rostopic echo -n1 /scot_disc/rgbd/depth/camera_info > "$RUN_DIR/camera_info.txt" 2>&1 &
META_PIDS=($!)
timeout 10 rostopic echo -n1 /scot_disc/rgbd/depth/image_raw/header > "$RUN_DIR/depth_header.txt" 2>&1 &
META_PIDS+=($!)
timeout 10 rostopic echo -n1 /scot_disc/odom > "$RUN_DIR/odom_at_ready.txt" 2>&1
read -r OX OY < <(grep -A3 "position:" "$RUN_DIR/odom_at_ready.txt" | awk '/ x:/{x=$2} / y:/{y=$2} END{print x, y}')
log "robot at ready: ($OX, $OY), scenario start ($SX, $SY)"
$PY -c "import sys,math; sys.exit(0 if math.hypot($OX-$SX,$OY-$SY)<0.6 else 1)" || { log "FATAL: robot is not at the scenario start (wrong Arena scenario / unexpected reset)"; echo "EXIT_REASON=robot_not_at_start" >> "$RUN_DIR/events.txt"; exit 3; }
# ---- 4. SCOT stack: launched at the scene gate (launch_stack, called from the wait loop above) or, when the gate did not open or --floor-z is not given, here after the odom check
launch_stack
# ---- 3. scripted scene (crossers + boxes): the node was started by the early gate above; wait for its spawn line
for i in $(seq 1 480); do sleep 0.25; grep -qE "spawned [0-9]+ (pedestrians|scripted agents)" "$RUN_DIR/roslaunch_scene.log" 2>/dev/null && break; kill -0 $SCENE_PID 2>/dev/null || break; done
grep -qE "spawned [0-9]+ (pedestrians|scripted agents)" "$RUN_DIR/roslaunch_scene.log" 2>/dev/null || { log "FATAL: scene spawn failed"; tail -5 "$RUN_DIR/scene_gate.log" "$RUN_DIR/roslaunch_scene.log" >&2; exit 3; }
mark scene_spawned
# skin per pedestrian actually spawned (H5/H7): the scene yaml's skin, the sdf the scene node resolved it to (roslaunch_scene.log "pedN skin S -> sdf"; actor1 default sdf = fallback), kind, radius,
# and height_m = the standing height of that skin's mesh as rendered (skins/skin_table.yaml rendered_lit.height_m, measured by the skins probe; non-persons: empty)
$PY - <<PYEOF || { log "FATAL: skins.csv not written (see the traceback above)"; echo "EXIT_REASON=skins_csv_failed" >> "$RUN_DIR/events.txt"; exit 4; }
import csv, os, re, sys, yaml
d = yaml.safe_load(open("$RUN_DIR/scene.yaml"))
log = open("$RUN_DIR/roslaunch_scene.log").read()
sdf = {int(m.group(1)): (m.group(2), m.group(3)) for m in re.finditer(r"ped(\d+) skin (\S*) -> (\S+)", log)}
tab = {}
if os.path.isfile("$SD/skins/skin_table.yaml"):   # skin heights; a missing table leaves height_m empty (warned), a broken one is fatal
    tab = {s["skin_id"]: (s.get("rendered_lit") or {}).get("height_m") for s in yaml.safe_load(open("$SD/skins/skin_table.yaml"))["skins"]}
else:
    print("WARNING: $SD/skins/skin_table.yaml missing: skins.csv height_m empty", file=sys.stderr)
st = d.get("study") or {}
with open("$RUN_DIR/skins.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["ped_id", "kind", "skin_scene", "sdf_used", "radius_m", "height_m", "skin_mode", "variant"])
    for p in d["pedestrians"]:
        i = int(p["id"]); person = "kind" not in p
        w.writerow([i, p.get("kind", "person"), p.get("skin", ""), sdf.get(i, ("", ""))[1], p.get("radius", ""), (tab.get(p.get("skin", "")) if person else None) if (tab.get(p.get("skin", "")) is not None and person) else "", st.get("skin_mode", ""), (d.get("pilot") or {}).get("variant", st.get("variant", ""))])
PYEOF
if [[ $VIDEOS == 1 ]]; then   # overview camera (spawned now so that its first frames are rendered before GO)
  VIDEO_DIR=/videos/${LAUNCH_ID:-$(basename "$(dirname "$OUT_ROOT")")}; mkdir -p "$VIDEO_DIR" || { log "FATAL: cannot create $VIDEO_DIR (is /data/scot_pilot_videos mounted at /videos?)"; exit 3; }
  $PY $SD/arena_overview_cam.py --map "$MAP" --out "$RUN_DIR/overview_cam.json" > "$RUN_DIR/roslaunch_overview_cam.log" 2>&1 || { log "FATAL: overview camera spawn failed"; tail -3 "$RUN_DIR/roslaunch_overview_cam.log" >&2; echo "EXIT_REASON=overview_cam_failed" > "$RUN_DIR/events.txt"; exit 3; }
  echo "$VIDEO_DIR" > "$RUN_DIR/videos_dir.txt"
fi
# ---- readiness gate: front end + adapter alive (/scot/perception_ok True); v11: also the CLIP node of the v1.1 roslaunch (below)
WAIT_ARGS=(--ready --timeout $READY_TIMEOUT)
log "SCOT stack launched (frontend $FRONTEND), waiting for /scot/perception_ok (timeout ${READY_TIMEOUT} s)"
$PY $SD/arena_wait.py "${WAIT_ARGS[@]}" 2>&1 | tee "$RUN_DIR/perception_ready.txt" >&2
READY_RC=${PIPESTATUS[0]}
if [[ $READY_RC == 0 && $FRONTEND == v11 ]]; then   # /scot/perception_ok is satisfied by the bridge's empty frames alone: also wait for the v1.1 CLIP node (the slow loader)
  maybe_start_v11   # (normally started during Arena's bring-up)
  V11_OK=0
  for w in $(seq 1 $((READY_TIMEOUT * 2))); do
    grep -q "ParaClipNode node is running" "$RUN_DIR/roslaunch_v11.log" && { V11_OK=1; break; }
    kill -0 $V11_PID 2>/dev/null || break; sleep 0.5
  done
  if [[ $V11_OK == 1 ]]; then echo "v11 clip node ready" | tee -a "$RUN_DIR/perception_ready.txt" >&2; else READY_RC=1; echo "v11 clip node NOT ready (see roslaunch_v11.log)" | tee -a "$RUN_DIR/perception_ready.txt" >&2; fi
fi
[[ $READY_RC == 0 ]] && mark perception_ready
if [[ $READY_RC != 0 ]]; then
  log "FATAL: perception not ready ($(tail -1 "$RUN_DIR/perception_ready.txt"))"
  echo "EXIT_REASON=perception_not_ready" >> "$RUN_DIR/events.txt"; exit 3
fi
# pre-GO metadata (item 3): topic and node lists of the running stack in the background (the throttles above may already be in them; they were not before 2026-11-25)
( rostopic list > "$RUN_DIR/topics_all.txt" 2>&1; rosnode list > "$RUN_DIR/nodes.txt" 2>&1 ) &
META_PIDS+=($!)
# join the background metadata jobs (item 3). The planner does not solve without a costmap: it must exist before GO (the wait started at the stack launch)
wait $COSTMAP_PID \
  && log "static costmap up: $(tr -d '\n ' < "$RUN_DIR/static_costmap_info.txt" | cut -c1-120)" \
  || { log "FATAL: static costmap not publishing"; echo "EXIT_REASON=static_costmap_not_ready" >> "$RUN_DIR/events.txt"; exit 3; }
wait "${META_PIDS[@]}" 2>/dev/null
log "pre-go: camera_info/header/topic lists captured"
# ---- 5. recording
TOPICS="/tf /tf_static /clock /scot_disc/odom /scot_disc/cmd_vel /mpc/cmd_vel_raw /mpc/status /scot_arena/goal /scot_arena/go \
 /pedsim_simulator/simulated_agents /scot_arena/model_states_20hz /frontend/tracks /scot/perception_ok /scot/safety_stop \
 /doa_obstacles_tmpc /scot/export_dropped /umap/3D_bounding_boxes /umap/2D_bounding_boxes /scot_disc/rgbd/depth/camera_info /scot_disc/rgbd/rgb/camera_info \
 /scot/static_filter_stats /mpc/decomp_stats /mpc/costmap_stats /scot_arena/static_costmap_3hz /scot_arena/triggers"  # 2D boxes: image-border truncation (bag_to_csv box columns)
TOPICS="$TOPICS /scot_arena/static_costmap_planner_3hz /scot/static_decay_stats"   # the grid T-MPC reads (perceived + decay + known static map), the decay gate's counters
[[ -n "$INJECT" ]] && TOPICS="$TOPICS /frontend/tracks_raw"   # --inject: the oracle's unperturbed output (the input of perturb_tracks.py)
[[ $FRONTEND == v11 ]] && TOPICS="$TOPICS /v11/rematch/tracker_details /v11/umap/3D_bounding_boxes"   # v1.1 fine-tracker output (small), the input of the bridge; the detector's 3D boxes (small, debugging)
TOPICS="$TOPICS /input/reference_path"   # the path T-MPC received (also in ref_path_points.csv)
# (throttles are started right after the stack launch, see above)
if [[ $REC_DEPTH == 1 ]]; then   # --rec-depth: raw depth (32FC1, every frame, ~15 Hz) for offline replays (scot/analysis/extract_depth.py, baseline
  # DODT/FAPP replays): ~60-100 MB per 30 s run with lz4 (Gazebo depth compresses to ~5 %). Until 2026-11-17 this went through
  # topic_tools throttle 15 -> /scot_arena/depth_15hz, which dropped ~30 % of the frames (370 of ~530 in q-imm-20261107-corridor-A).
  TOPICS="$TOPICS /scot_disc/rgbd/depth/image_raw"
  echo "rec_depth=/scot_disc/rgbd/depth/image_raw (raw, unthrottled)" > "$RUN_DIR/rec_depth.txt"
fi
if [[ $REC_RGB == 1 ]]; then   # --rec-rgb (2026-11-26, open-loop replay of the v1.1 tracker): raw RGB (rgb8, every frame), the exact image the v1.1 nodes receive; use with --rec-depth
  TOPICS="$TOPICS /scot_disc/rgbd/rgb/image_raw"
  echo "rec_rgb=/scot_disc/rgbd/rgb/image_raw (raw, unthrottled)" > "$RUN_DIR/rec_rgb.txt"
fi
# (was: sleep 2) wait until the throttled topics are advertised so that the recorder subscribes to them from the start; at most 3 s
for w in $(seq 1 15); do T=$(rostopic list 2>/dev/null); grep -q '^/scot_arena/model_states_20hz$' <<< "$T" && { grep -q '^/scot_arena/static_costmap_3hz$' <<< "$T"; } && break; sleep 0.2; done
log "pre-go: throttle topics advertised"
if [[ $VIDEOS == 1 ]]; then   # recorders: the overview topic must exist (a camera that does not publish = fatal, the pilot needs the videos)
  for w in $(seq 1 40); do rostopic list 2>/dev/null | grep -q '^/overview_cam/image_raw$' && break; sleep 0.25; done
  rostopic list 2>/dev/null | grep -q '^/overview_cam/image_raw$' || { log "FATAL: /overview_cam/image_raw not advertised"; echo "EXIT_REASON=overview_cam_no_topic" >> "$RUN_DIR/events.txt"; exit 3; }
  $PY $SD/arena_video_rec.py _topic:=/overview_cam/image_raw _out:=$VIDEO_DIR/overview.mp4 _label:=overview > "$RUN_DIR/roslaunch_video_overview.log" 2>&1 &
  VID_PIDS+=($!)
  $PY $SD/arena_video_rec.py _topic:=/scot_disc/rgbd/rgb/image_raw _out:=$VIDEO_DIR/robot.mp4 _label:=robot > "$RUN_DIR/roslaunch_video_robot.log" 2>&1 &
  VID_PIDS+=($!)
  mark videos_started
fi
# scene-identity record (harness_speed spec 2026-11-25): /gazebo/model_states + odom just before the trigger (robot at start, clutter placed, pedestrians held at their pre-GO poses), started before
# the recorder (runs alongside its start-up). It also repeats the clutter pose check of the scene node (every `arena.clutter` entry within 0.02 m, every scripted agent present): fatal as there.
$PY $SD/arena_go_dump.py --out "$RUN_DIR/go_model_states.json" --scene "$SCENE" --check-clutter > "$RUN_DIR/go_dump.log" 2>&1 &
DUMP_PID=$!
rosbag record -O "$RUN_DIR/raw.bag" --lz4 $TOPICS > "$RUN_DIR/roslaunch_bag.log" 2>&1 &
BAG_PID=$!
for i in $(seq 1 40); do [[ -e "$RUN_DIR/raw.bag.active" || -e "$RUN_DIR/raw.bag" ]] && break; sleep 0.25; done
# (was: sleep 2) wait until the recorder node has subscribed to the always-present topics; at most 4 s
REC=""
for w in $(seq 1 16); do
  [[ -n "$REC" ]] || REC=$(rosnode list 2>/dev/null | grep '^/record' | head -1)
  if [[ -n "$REC" ]]; then RI=$(rosnode info "$REC" 2>/dev/null); grep -q ' /tf \| /tf$' <<< "$RI" && grep -q '/scot_disc/odom' <<< "$RI" && grep -q '/pedsim_simulator/simulated_agents' <<< "$RI" && break; fi
  sleep 0.25
done
log "pre-go: recorder subscribed"
# ---- 6. go: goal for T-MPC + start of the pedestrian script, same sim stamp
wait $DUMP_PID || { log "FATAL: scene not as designed just before GO: $(tail -1 "$RUN_DIR/go_dump.log")"; echo "EXIT_REASON=scene_not_as_designed_at_go" >> "$RUN_DIR/events.txt"; exit 3; }
log "pre-go: $(tail -1 "$RUN_DIR/go_dump.log")"
# MBF must still not be alive just before GO (the first check was at arena_ready, 15-30 s earlier). Publishers on /scot_disc/cmd_vel are listed with their node names (the SCOT stack's own relay / gate are
# among them now); the Arena ones (move_base_flex, mbf_cmd_vel_relay, move_base_legacy_relay) must be 0: killed again and logged if not.
PUBINFO=$(rostopic info /scot_disc/cmd_vel 2>/dev/null | sed -n '/Publishers:/,/Subscribers:/p' | grep '^ \*' | awk '{print $2}' | tr '\n' ',')
PUBS_GO=$(grep -o ',' <<< "$PUBINFO" | wc -l); PUBS_MBF=$(tr ',' '\n' <<< "$PUBINFO" | grep -c 'move_base_flex\|mbf_cmd_vel_relay\|move_base_legacy_relay')
if [[ $PUBS_MBF != 0 ]]; then rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay >> "$RUN_DIR/kill_mbf.log" 2>&1; log "WARNING: Arena MBF publishers on /scot_disc/cmd_vel just before GO: $PUBINFO (killed again)"; fi
log "publishers on /scot_disc/cmd_vel just before GO: total $PUBS_GO, Arena MBF $PUBS_MBF ($PUBINFO)"
echo "cmd_vel_publishers_before_go=$PUBS_GO mbf_publishers_before_go=$PUBS_MBF nodes=$PUBINFO" >> "$RUN_DIR/events.txt"
kill -0 $TRIG_PID 2>/dev/null || log "WARNING: the armed trigger is not running (see roslaunch_trigger.log)"
: > "$RUN_DIR/go_fire"   # fire the armed trigger (arena_trigger.py ~fire_file)
mark go_fired
# the goal is published by the trigger together with the path and `go`: its own log line confirms it (polled; was `rostopic echo -n1 /scot_arena/goal`, ~1.1 s of CLI start-up on the critical path)
for w in $(seq 1 750); do grep -q "trigger: goal" "$RUN_DIR/roslaunch_trigger.log" 2>/dev/null && break; sleep 0.02; done
grep -q "trigger: goal" "$RUN_DIR/roslaunch_trigger.log" 2>/dev/null || log "WARNING: goal not observed"
log "GO (goal + scripted crossers started)"
WALL_GO=$(date +%s.%N); mark go
( dump_affinity at_go ) &   # background: the ps/taskset sweep must not delay the episode
$PY $SD/arena_wait.py $DURATION $GX $GY $GOAL_TOL $GOAL_SETTLE | tee -a "$RUN_DIR/events.txt" >&2
WALL_END=$(date +%s.%N); mark episode_end
dump_affinity at_episode_end
# ---- 7. stop (2026-11-25: the video recorders and the v1.1 nodes (stop_v11 ~1.8 s: SIGINT, flush of the kf logs) are closed in parallel with the bag; all three are joined before the teardown)
log "stopping recording"
stop_videos & SV_PID=$!
stop_v11 & SV11_PID=$!
close_bag; mark bag_closed
wait $SV_PID $SV11_PID; VID_PIDS=(); V11_PID=""
nodes_alive=$(rosnode list 2>/dev/null | tr '\n' ' '); echo "nodes_at_end=$nodes_alive" >> "$RUN_DIR/events.txt"
hard_kill; ARENA_PID=""   # bag is closed; the container is --rm, nothing else persists: no roslaunch SIGINT escalation (~15-20 s)
mark torn_down
# real-time factor of the closed-loop phase: sim seconds (arena_wait.py sim_elapsed) / wall seconds between GO and the end of the wait
SIM_EL=$(sed -n 's/.*sim_elapsed=\([0-9.]*\).*/\1/p' "$RUN_DIR/events.txt" | tail -1)
$PY - <<PYEOF
import json
w = $WALL_END - $WALL_GO; s = float("${SIM_EL:-0}" or 0)
json.dump({"wall_s": w, "sim_s": s, "rtf": (s / w) if w > 0 else None}, open("$RUN_DIR/rtf.json", "w"))
PYEOF
log "RTF $(cat "$RUN_DIR/rtf.json")"
# ---- 8. metrics. The arena_metrics.py arguments go to metrics_args.txt, process_run.sh (inline here, or later by post_queue.sh after --no-process) runs them
#      and stamps map / world / lighting / rtf / frontend into planning_metrics.json
printf '%q ' --run-dir "$RUN_DIR" --scene "$SCENE" --export-level $EXPORT --goal-tol $GOAL_TOL --goal-settle $GOAL_SETTLE --map "$MAP" --robot-radius "$ROBOT_R" \
  --planner-obstacle-radius "$OBS_R" --planner-margin-delta "$MARGIN_DELTA" --vref "$(head -1 "$RUN_DIR/vref.txt")" --vref-source "$(sed -n 2p "$RUN_DIR/vref.txt" | cut -d' ' -f1)" --frontend "$FRONTEND_NAME" > "$RUN_DIR/metrics_args.txt"
if [[ $PROCESS == 1 ]]; then
  log "computing metrics"
  bash $SD/process_run.sh "$RUN_DIR" >&2   # (writes metrics.log itself)
else
  echo "post_pending $(date +%s.%N)" > "$RUN_DIR/post_pending.txt"   # marker: the metrics step (process_run.sh) has not run; Gazebo-free, ROS-master-free (own roscore), GPU-free
  log "metrics left to process_run.sh / post_queue.sh (--no-process): $RUN_DIR"
fi
log "done $RUN_DIR"
