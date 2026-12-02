#!/usr/bin/env bash
# arena_scot_run.sh: SCOT v2 closed loop in Arena-Rosnav (Gazebo + scot_disc RGB-D, harness/arena/scot/robots/scot_disc) with a scripted mirrored crossing scene.
# Runs INSIDE the scot-arena:noetic container (workspaces /ws = Arena, /scot_ws = SCOT overlay, scripts /scripts), under
# xvfb (see arena_launch.sh `scot` mode). Analogue of run_avoidance_exp.sh.
#
#   arena_scot_run.sh --scene /scripts/scenes/arena_cross_off0.6_A.yaml --method scot_v2 --export-level 0a \
#       --duration 40 --seed 1 [--record-debug] [--rec-depth] [--rec-rgb] [--rec-points] [--export-variant existence|confirmed] [--sigma-a 0.15] [--vref 1.2] [--no-appearance] [--no-process] --out-root /runs/<id>/data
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
# --no-map-check:  skip the free-space check of start, goal and the straight route before launch (map_check.py, robot disc radius = settings.yaml
#                  robot_radius, the ONE robot radius: planner, adapter, static channel, map check, metrics); written to map_check.json, fatal when violated.
# Robot: Arena entity `scot_disc` (TurtleBot3-Burger type disc, R 0.25 m, 1.5 m/s, RGB-D at x 0.18 m / z 0.55 m), installed by install_robot.sh;
#   topics /scot_disc/{odom,cmd_vel,rgbd/...}, frames scot_disc/{odom,base_link,rgbd_camera_optical_frame}. Radii (robot_radius, obstacle_radius) are read
#   from the planner's settings.yaml and recorded in radii.txt.
# Recorded in the run dir: world_info.json (map, world, lighting, ambient/shadows, md5s), map_check.json, and planning_metrics.json keys
#   `map`, `world_file`, `lighting`, `world_info`.
#
# --no-static-channel: do not start the static channel (cloud filter + costmap_2d); only meaningful with a solver built WITHOUT the decomp
#   module (`select_planner.sh tmpc_nostatic`), a `tmpc` solver does not solve without a costmap. Recorded in static_channel.txt.
#   Default: the static channel (perception-only costmap -> DecompUtil half-spaces, see scot_arena.launch) runs.
# --no-appearance: do not start the CLIP appearance worker (default: started, and GO waits for /scot/appearance_ready).
# The run ends (sim time, arena_wait.py) SETTLE s after the robot first came within GOAL_TOL of the goal, or after --duration.
# --frontend scot|gt|dodt|dodtl|fapp|v11vel|v11velgeo (default scot; dodtl = DODT with its official YOLO learning module, 2026-11-30): perception front end (scot_arena.launch frontend:=, frontends/frontend_<name>.launch). Non-SCOT front
#   ends publish umap/ScotTrackArray on /frontend/tracks (recorded), the adapter runs with export_level det (forced; --export-level must be det or
#   absent), no appearance worker, and GO waits for /scot/perception_ok only. Written to frontend.txt and planning_metrics.json (`frontend`).
# --frontend v11vel | v11velgeo (2026-11-24; replace the old v11 / v11geo, which were the v1.1 KF + LLR association): SCOT base + switch 1 = v1 detector + coarse + CLIP worker + masktrack_node
#   (FastSAM + KLT tracked-point velocity) + fine tracker with v1's cost and the velocity measurement, namespace /v11, umap/launch/arena_v11.launch with config/arena_v11.yaml (v11vel) or
#   config/arena_v11_geo.yaml (v11velgeo = the same with v1's appearance similarity off: SIMILARITY_WEIGHT 0, SIMILARITY_THRESHOLD -2). Internally both are the launch frontend `v11` (the bridge). Needs TWO overlays (arena_launch.sh): the harness overlay at /scot_ws
#   (v2 umap + mpc_nav with the bridge v11_to_scotarray.py + planner) and the v1.1 overlay at /v11_ws (env OVERLAY_V11; its `umap` is the v1.1 package, same name as v2's, so the
#   v1.1 nodes are started by a separate roslaunch in a subshell that sources /v11_ws/devel/setup.bash on top of /scot_ws). Like gt / dodt / fapp: adapter export_level det, no v2
#   appearance worker, tracks on /frontend/tracks (the bridge turns /v11/rematch/tracker_details into umap/ScotTrackArray), the shared v2 umap_extract still runs for the static
#   channel. Readiness: /scot/perception_ok AND the v1.1 CLIP node's "ParaClipNode node is running" line in roslaunch_v11.log. K6 logs (gzip CSV, plan 2026-11-23-kf-llr) go to
#   <run dir>/kf_log/. No LLR cost (legacy/cost), no appearance calibration file. The v1.1 roslaunch is stopped with SIGINT before the teardown so the logs flush.
#   Extra recorded topics: /v11/rematch/tracker_details, /v11/umap/3D_bounding_boxes. v1.1 overlay build: see arena_launch.sh / build_overlay.sh.
# --floor-z Z: z of the floor in odom for the dodt / fapp ground removal (launch arg floor_z; default: the z of /scot_disc/odom at the start,
#   i.e. the robot standing on the floor). Written to floor_z.txt.
# --ref-path astar|global|straight (default astar since 2026-11-24, the pilot): where T-MPC's /input/reference_path comes from.
#   astar = A* on the KNOWN static map (Arena occupancy map = walls, racks, + the footprints of the scene's spawned static clutter; robot radius inflation + clearance cost, see
#   scot/arena_astar_path.py), computed ONCE before the episode (before Arena is launched), identical for every front end, no replanning, no perceived layer, no pedestrians;
#   arena_trigger.py publishes the stored path at GO. Run dir: ref_path_dense.csv (x,y,s), ref_path_points.csv (what T-MPC gets), ref_path_astar.json (inflation, length, clearance,
#   clutter list). No path = EXIT_REASON=astar_failed, no straight fallback.
#   straight = the old straight start -> goal line
#   (arena_trigger.py publishes it at GO). global (the 2026-11-21 replanning variant, kept for the earlier runs) = an off-the-shelf ROS global planner (src/scot_global_planner node = global_planner's `planner` + a clear service, with its own costmap:
#   static layer = Arena /map, obstacle layer = the same perception clouds as the static channel, inflation 0.65 m; arena_global_path.launch +
#   arena_global_costmap.yaml) is asked every second for a path robot -> goal; arena_global_path.py publishes it (held unless it changed by > 0.2 m).
#   Before every plan the planner's obstacle layer is emptied (scot_global_planner node, service clear_obstacle_layers) and re-marked from the next
#   cloud: the path sees the prior map + the CURRENT perception only; per-plan bend/side-flip lines go to global_path_events.jsonl.
#   The trigger then publishes goal + go only. Written to ref_path.txt and planning_metrics.json (`ref_path`, `global_path_*`); the bag gets
#   /input/reference_path, /scot_arena/global_path_stats and the global costmap grid (1 Hz).
# --videos: record an overview video and a robot-camera video (H6). A fixed oblique Gazebo camera `overview_cam` (scot/overview_cams.yaml, one pose per map, 640x480, 10 Hz,
#   spawned by arena_overview_cam.py after the scene) and the robot RGB camera are written straight to H.264 mp4 at 10 Hz of sim time by arena_video_rec.py (no frames on disk), from
#   just before GO to the end of the episode, into /videos/<launch id>/{overview,robot}.mp4 (+ .csv with frame, sim time, time since GO). /videos = host /data/scot_pilot_videos
#   (arena_launch.sh mounts it); the run dir gets videos.txt (paths, frame counts) and overview_cam.json (pose + intrinsics). The recorders are stopped with SIGINT so the mp4 is finalised.
# --diag-gtfilter (2026-11-24, DIAGNOSTIC, never a method arm): scot_to_tmpc removes every exported planner slot that is not within 1 m of a ground-truth pedestrian (pedsim `ped<N>`) at the output stamp,
#   before the slot budget (scot_bridge.gt_filter_specs). Default off. Front end and static channel are untouched. The run is labelled `<frontend>+diag_gtfilter` in frontend.txt and
#   `<variant>+diag_gtfilter` in frontend_variant.txt, planning_metrics.json (`frontend`, `frontend_variant`, `diag_gtfilter: true`), and diag_gtfilter.txt; adapter_settings.txt carries diag_gtfilter=true;
#   /scot/diag_gtfilter is recorded. The flag is part of the docker command in cmd.txt.
# --gt-max-depth M (2026-11-24): only with --frontend gt (the oracle): max axial depth in m of its visibility test (default 7.0, unchanged when absent); recorded in oracle_params.json (max_depth_m) and in cmd.txt.
# --inject SPEC (2026-12-02, error-injection study): only with --frontend gt. "passthrough" | "p=SIGMA_P,v=SIGMA_V,c=VISIBLE_FRACTION" (missing keys 0 / 0 / 1):
#   scot/perturb_tracks.py sits between the oracle (remapped to /frontend/tracks_raw, env GT_OUTPUT_TOPIC) and /frontend/tracks: per-track OU position / velocity errors
#   (tau 1 s) and Markov dropout (mean gap 0.5 s), common random numbers per (seed, scene, track, error type). Run dir: inject.json (levels, seeds), inject_stats.json
#   (counts), roslaunch_perturb.log; the bag also gets /frontend/tracks_raw. Default: off (no node, the oracle publishes /frontend/tracks itself).
# --v11-arg K:=V (repeatable): one extra roslaunch argument for arena_v11.launch (e.g. masktrack_diag_static:=true, masktrack_erode_it:=1, masktrack_seed_quality:=0.001); recorded in v11_config.txt.
# --v11-dump: with --frontend v11vel|v11velgeo: the CLIP node also dumps the features of clip_vitb32, dinov2_vits14, dinov3_vits16, resnet50 on its own crops to <run dir>/dump (launch args
#   dump_backbones / dump_dir; calibration runs). Needs the container mounts arena_launch.sh adds when OVERLAY_V11 is set (PYTHONPATH=/pylib, /models/dinov3_vits16, venv /venvs). Off by default.
#   Every run writes frontend_variant.txt (gt | scot_v2 | scot_v11vel | scot_v11velgeo | dodt | fapp) and planning_metrics.json `frontend_variant`; `frontend.txt` keeps the raw --frontend value.
# --no-early-stack: start the whole stack after the scene is up (old order). Default: the CLIP worker (the slow loader) starts as soon as Arena is
#   launched and /clock exists, in parallel with Arena's bring-up (scot_arena.launch stage:=early); the readiness gate is unchanged.
# --cpu-pin [--cpu-sets P_LIST:E_LIST] [--omp-threads N] (default off; perf fast lane 2026-11-25): split the container's CPUs by core type (hybrid CPU). Front-end processes
#   (the v1.1 roslaunch: umap_extract, coarse, masktrack, clip, aggregate, fine; for the other front ends the nodes of FE_PIN_RE) on the P-cores = logical CPUs whose core has
#   >1 hardware thread; everything else (Gazebo, Arena, planner + bridge, static channel, recorders, scene/trigger nodes) on the E-cores. Auto-detected from `lscpu -p=CPU,CORE`
#   unless --cpu-sets gives "P_LIST:E_LIST" (e.g. 0-15:16-23). The front-end roslaunch also gets OMP_NUM_THREADS = MKL_NUM_THREADS = OPENBLAS_NUM_THREADS = N (default 4; torch / numpy
#   intra-op pools); nothing in a node is edited. The effective affinity of every process is written to <run dir>/affinity.txt (at GO and at the end of the episode) and the sets to cpu_pin.txt.
#   Not combinable with a docker --cpuset-cpus that excludes the lists. The v2 umap_extract of scot_arena.launch (static channel, the same for every front end) stays with the planner on E.
# --tg-fixed-sleep: Arena's own start-up as shipped (task_generator_node.py: rospy.sleep(10), reset_task, rospy.sleep(5)). Default (2026-11-25): the patched task generator
#   (patches/arena_tg_event_start.patch, install_tg_patch.sh) waits for events instead: scenario selected (rosparam /scot/scenario_selected, set here) + robot odometry, then robot settled
#   after the reset (SCOT_TG_EVENT_START=1 for the Arena launch). tg_start.txt in the run dir records the mode.
# --graceful-teardown: old teardown (roslaunch SIGINT escalation, ~15-20 s). Default: close the bag (SIGINT, wait), then SIGKILL the rest of the process
#   tree (the container is --rm, nothing else persists).
# --start-mode time|progress: how the scripted agents' clocks start (scene_build_plan.md 4.4). time = open-loop clock from GO (today's behaviour);
#   progress = each sync group starts when the robot's route progress reaches the group's trigger point. Passed to the scene node as ~start_mode.
#   Default: the scene's `study.start_mode`, else `time`. Written to start_mode.txt (line 1 = the mode, line 2 = source=flag|scene|default) and
#   stamped into planning_metrics.json (`start_mode`) by process_run.sh; the scene node's arguments are recorded in scene_node_args.txt.
# --fs-mode off|shadow|on (default off): free-space evidence in the SCOT tracker (launch param freespace/mode via env SCOT_FS_MODE, exported before both
#   roslaunch calls). off = SCOT-v2 unchanged; shadow = computed and logged, decisions unchanged; on = used for the mover decision. Written to fs_mode.txt;
#   != off also records /scot/tracks_debug and /scot/freespace_stats. Only with --frontend scot (exit 2 otherwise).
# --variant none|v1|v2|v3 (default none): tracker parameter variant of the free-space follow-up (2026-11-22): scot/variants/<name>.yaml is loaded over the tracker yaml
#   (v1 birth_suppress_gamma 0; v2 range_edge_censor; v3 = both) via env SCOT_VARIANT (frontend_scot.launch). none = SCOT-v2 unchanged. Written to variant.txt; only with --frontend scot.
# --debug-tracks: publish and record /scot/tracks_debug also with --fs-mode off (logging only; env SCOT_DEBUG_TRACKS). Written to debug_tracks.txt.
# --dry-run: parse the arguments, install the study worlds, check the map, create the run dir with scene.yaml, start_mode.txt and
#   scene_node_args.txt, then exit 0 before anything is launched (laptop test of the flag handling).
# Study worlds: install_worlds.sh (before the map check) links harness worlds/scot_m* into Arena's worlds dir (see install_worlds.sh).
# Timing (2026-11-25 harness speed: chores in the background, MBF single check, scene node started at Arena's first reset, SCOT stack right after arena_ready, parallel teardown; extra phases chores_done, scene_node_started; go_model_states.json = scene-identity record just before GO): phase_times.json (epoch seconds: docker_launch, container_start, arena_launched, scenario_set, arena_ready, early_stack_launched, scene_spawned,
#   stack_launched, perception_ready, go, episode_end, bag_closed, torn_down, metrics_done, exit) and metrics_args.txt (the arena_metrics.py arguments, for
#   process_run.sh / post_queue.sh). --no-process leaves the metrics to process_run.sh.
#
# Output: <out-root>/<scene_id>/scot_v2/run_<seed>/{raw.bag, planning_metrics.json, tracking_metrics.json,
#   scene_check.json, csv/, roslaunch_*.log, events.txt, scene.yaml, export_level.txt, planner.txt, ...}
# --seed: only labels the run dir (the scripted scene is deterministic, the sim is not bit-exact); --duration = sim seconds
# after the goal/script start; the run ends earlier when the robot has stayed at the goal for 3 s.
set -uo pipefail
SD=/scripts
LAUNCH_ID=$(basename "${RUN_DIR:-}")   # arena_launch.sh sets RUN_DIR=/runs/<launch id> in the container env (before the script's own RUN_DIR below)
SCENE=""; METHOD=scot_v2; EXPORT=0a; DURATION=40; SEED=1; DEBUG=0; SIGMA_A=0.15; OUT_ROOT=""; PROCESS=1; CPU_PIN=0; CPU_SETS=""; OMP_THREADS=4; MAP=; WORLD=; LIGHTING=arena_default; SCEN_JSON_IN=; MAP_CHECK=1; VREF=""; APPEARANCE=1; SELECTION=topk_nearest; STATIC_CHANNEL=1; REC_DEPTH=0; REC_RGB=0; EXPORT_VARIANT=existence; FRONTEND=scot; VIDEOS=0; TG_EVENT=1; V11_DUMP=0; V11_LARGS=""; REF_PATH=astar; FLOOR_Z=""; EXPORT_SET=0; EARLY=1; FAST_TEARDOWN=1; START_MODE=""; START_MODE_SRC=default; DRY_RUN=0; FS_MODE=off; VARIANT=none; DEBUG_TRACKS=0; DIAG_GTFILTER=0; GT_MAX_DEPTH=; INJECT=
GOAL_TOL=0.6; GOAL_SETTLE=1   # success = min distance to goal <= GOAL_TOL at any time; run ends GOAL_SETTLE s (sim) after the first entry
READY_TIMEOUT=180             # [s wall] /scot/perception_ok + /scot/appearance_ready (CLIP load + warm-up ~10-30 s)
while [[ $# -gt 0 ]]; do case "$1" in
  --scene) SCENE="$2"; shift 2;; --method) METHOD="$2"; shift 2;; --export-level) EXPORT="$2"; EXPORT_SET=1; shift 2;; --frontend) FRONTEND="$2"; shift 2;; --ref-path) REF_PATH="$2"; shift 2;; --floor-z) FLOOR_Z="$2"; shift 2;; --no-early-stack) EARLY=0; shift;; --videos) VIDEOS=1; shift;; --tg-fixed-sleep) TG_EVENT=0; shift;; --v11-dump) V11_DUMP=1; shift;; --v11-arg) V11_LARGS="$V11_LARGS $2"; shift 2;; --graceful-teardown) FAST_TEARDOWN=0; shift;;
  --export-variant) EXPORT_VARIANT="$2"; shift 2;; --rec-depth) REC_DEPTH=1; shift;; --rec-rgb) REC_RGB=1; shift;; --rec-points) REC_POINTS=1; shift;; --duration) DURATION="$2"; shift 2;; --seed) SEED="$2"; shift 2;; --record-debug) DEBUG=1; shift;;
  --sigma-a) SIGMA_A="$2"; shift 2;; --out-root) OUT_ROOT="$2"; shift 2;; --no-process) PROCESS=0; shift;; --cpu-pin) CPU_PIN=1; shift;; --cpu-sets) CPU_PIN=1; CPU_SETS="$2"; shift 2;; --omp-threads) OMP_THREADS="$2"; shift 2;;
  --vref) VREF="$2"; shift 2;; --selection) SELECTION="$2"; shift 2;; --no-appearance) APPEARANCE=0; shift;; --no-static-channel) STATIC_CHANNEL=0; shift;; --world) WORLD="$2"; shift 2;; --map) MAP="$2"; shift 2;; --lighting) LIGHTING="$2"; shift 2;;
  --scenario-json) SCEN_JSON_IN="$2"; shift 2;; --no-map-check) MAP_CHECK=0; shift;;
  --start-mode) START_MODE="$2"; START_MODE_SRC=flag; shift 2;; --dry-run) DRY_RUN=1; shift;; --fs-mode) FS_MODE="$2"; shift 2;; --variant) VARIANT="$2"; shift 2;; --debug-tracks) DEBUG_TRACKS=1; shift;; --diag-gtfilter) DIAG_GTFILTER=1; shift;; --gt-max-depth) GT_MAX_DEPTH="$2"; shift 2;; --inject) INJECT="$2"; shift 2;;
  --gui|--use-rviz) shift 2;;   # accepted for run_queue_par.sh compatibility
  *) echo "unknown arg $1" >&2; exit 2;; esac; done
[[ "$EXPORT_VARIANT" == existence || "$EXPORT_VARIANT" == confirmed ]] || { echo "--export-variant must be existence|confirmed" >&2; exit 2; }
[[ "$FRONTEND" == scot || "$FRONTEND" == gt || "$FRONTEND" == dodt || "$FRONTEND" == dodtl || "$FRONTEND" == fapp || "$FRONTEND" == v11vel || "$FRONTEND" == v11velgeo || "$FRONTEND" == v11velrm ]] || { echo "--frontend must be scot|gt|dodt|dodtl|fapp|v11vel|v11velgeo|v11velrm (the old v11 / v11geo are gone)" >&2; exit 2; }
FRONTEND_NAME=$FRONTEND; V11_CONFIG=arena_v11.yaml
case "$FRONTEND" in v11vel) FRONTEND=v11;; v11velgeo) FRONTEND=v11; V11_CONFIG=arena_v11_geo.yaml;; v11velrm) FRONTEND=v11; V11_CONFIG=arena_v11_rematch.yaml; V11_LARGS="$V11_LARGS crop_mode:=maskfill_letterbox";; esac   # FRONTEND = the launch front end (frontends/frontend_<name>.launch); FRONTEND_NAME = what the user asked for
if [[ "$FRONTEND" != scot ]]; then   # the adapter exports the front end's own state without uncertainty; there is no appearance worker
  [[ $EXPORT_SET == 0 || "$EXPORT" == det ]] || { echo "--frontend $FRONTEND needs --export-level det (got $EXPORT)" >&2; exit 2; }
  EXPORT=det; APPEARANCE=0
fi
[[ $V11_DUMP == 0 || "$FRONTEND" == v11 ]] || { echo "--v11-dump needs --frontend v11vel|v11velgeo|v11velrm (got $FRONTEND_NAME)" >&2; exit 2; }
case "$FRONTEND" in gt) FE_VARIANT=gt;; dodt) FE_VARIANT=dodt;; dodtl) FE_VARIANT=dodt_l;; fapp) FE_VARIANT=fapp;; scot) FE_VARIANT=scot_v2;; v11) FE_VARIANT=scot_$FRONTEND_NAME;; esac   # scot_v11vel | scot_v11velgeo
# --diag-gtfilter: the label of the run in frontend.txt / frontend_variant.txt / planning_metrics.json (FRONTEND_NAME and FE_VARIANT stay the plain names for the logic below)
FE_LABEL=$FRONTEND_NAME; FE_VARIANT_LABEL=$FE_VARIANT; DIAG_GTFILTER_BOOL=false
[[ $DIAG_GTFILTER == 1 ]] && { FE_LABEL="$FRONTEND_NAME+diag_gtfilter"; FE_VARIANT_LABEL="$FE_VARIANT+diag_gtfilter"; DIAG_GTFILTER_BOOL=true; }
[[ "$FS_MODE" == off || "$FS_MODE" == shadow || "$FS_MODE" == on ]] || { echo "--fs-mode must be off|shadow|on" >&2; exit 2; }
[[ "$FS_MODE" == off || "$FRONTEND" == scot ]] || { echo "--fs-mode $FS_MODE needs --frontend scot (got $FRONTEND)" >&2; exit 2; }
[[ "$VARIANT" == none || -f "$(dirname "${BASH_SOURCE[0]}")/scot/variants/$VARIANT.yaml" ]] || { echo "--variant $VARIANT: no scot/variants/$VARIANT.yaml" >&2; exit 2; }
[[ "$VARIANT" == none || "$FRONTEND" == scot ]] || { echo "--variant $VARIANT needs --frontend scot (got $FRONTEND)" >&2; exit 2; }
export SCOT_VARIANT="$VARIANT" SCOT_DEBUG_TRACKS=$([[ $DEBUG_TRACKS == 1 ]] && echo true || echo false)   # read by frontend_scot.launch
[[ -z "$INJECT" || "$FRONTEND" == gt ]] || { echo "--inject needs --frontend gt (got $FRONTEND_NAME)" >&2; exit 2; }
[[ -n "$INJECT" ]] && export GT_OUTPUT_TOPIC=/frontend/tracks_raw   # --inject: the oracle publishes on /frontend/tracks_raw, perturb_tracks.py on /frontend/tracks
[[ -n "$GT_MAX_DEPTH" ]] && export GT_MAX_DEPTH   # --gt-max-depth M: oracle (--frontend gt) max depth in m, read by frontend_gt.launch ($(optenv GT_MAX_DEPTH 7.0)); unset = 7.0
export SCOT_FS_MODE="$FS_MODE"   # read by frontend_scot.launch ($(optenv SCOT_FS_MODE off)); exported once, before the early and the main roslaunch
[[ "$REF_PATH" == astar || "$REF_PATH" == global || "$REF_PATH" == straight ]] || { echo "--ref-path must be astar|global|straight" >&2; exit 2; }
[[ -z "$START_MODE" || "$START_MODE" == time || "$START_MODE" == progress ]] || { echo "--start-mode must be time|progress" >&2; exit 2; }
[[ "$SELECTION" == topk_nearest || "$SELECTION" == risk ]] || { echo "--selection must be topk_nearest|risk" >&2; exit 2; }
[[ -f "$SCENE" && -n "$OUT_ROOT" ]] || { echo "need --scene and --out-root" >&2; exit 2; }
[[ "$METHOD" == scot_v2 ]] || { echo "only --method scot_v2 is wired in the Arena harness" >&2; exit 2; }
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
# map: --map > scene arena.map > scene arena.world > map_empty; world: --world > map. NOTE the lighting preset is part of the run id (a different
# lighting must not collide with / be mistaken for another run): non-default lighting appends `__<preset>` to the scene id directory.
[[ -n "$MAP" ]] || MAP=$($PY -c "import yaml;a=yaml.safe_load(open('$SCENE')).get('arena',{}) or {};print(a.get('map') or a.get('world') or 'map_empty')")
[[ -n "$WORLD" ]] || WORLD=$MAP
ARENA_WS=/ws/src/arena/simulation-setup/worlds
# study worlds scot_m1..m4: made visible to Arena BEFORE the existence check (the check below is the first reader). Failure is not fatal here: for a
# study map the check below then reports the missing map, for every other map nothing changes.
INSTALL_WORLDS_OUT=$(SCRIPTS=$SD ARENA_WORLDS=$ARENA_WS bash $SD/install_worlds.sh 2>&1) || log "WARNING: install_worlds.sh failed: $INSTALL_WORLDS_OUT"
[[ -f "$ARENA_WS/$MAP/map/map.yaml" ]] || { echo "unknown map $MAP (no $ARENA_WS/$MAP/map/map.yaml)" >&2; exit 2; }
[[ -z "$SCEN_JSON_IN" || -f "$SCEN_JSON_IN" ]] || { echo "--scenario-json $SCEN_JSON_IN not found" >&2; exit 2; }
SCEN_TAG=$SCEN_ID; [[ "$LIGHTING" == arena_default ]] || SCEN_TAG="${SCEN_ID}__${LIGHTING}"
RUN_DIR="$OUT_ROOT/$SCEN_TAG/$METHOD/run_$SEED"
[[ -e "$RUN_DIR" ]] && { echo "run dir exists: $RUN_DIR" >&2; exit 2; }
mkdir -p "$RUN_DIR"; export ROS_LOG_DIR="$RUN_DIR/roslog"; mkdir -p "$ROS_LOG_DIR"
# ---- CPU pinning (--cpu-pin): everything started from here on inherits the E-core affinity; the v1.1 roslaunch is started with taskset on the P-cores (maybe_start_v11)
P_CPUS=""; E_CPUS=""; FE_PIN_RE='scot_tracker|appearance_worker|gt_frontend\.py|bf_baselines|dodt|fapp|yolo_detector_node'
if [[ $CPU_PIN == 1 ]]; then
  if [[ -n "$CPU_SETS" ]]; then P_CPUS=${CPU_SETS%%:*}; E_CPUS=${CPU_SETS##*:}
  else   # P-cores: cores with >1 logical CPU; E-cores: cores with exactly one
    P_CPUS=$(lscpu -p=CPU,CORE 2>/dev/null | grep -v '^#' | awk -F, '{c[$2]++; core[$1]=$2} END{for (i in core) if (c[core[i]]>1) print i}' | sort -n | paste -sd, -)
    E_CPUS=$(lscpu -p=CPU,CORE 2>/dev/null | grep -v '^#' | awk -F, '{c[$2]++; core[$1]=$2} END{for (i in core) if (c[core[i]]==1) print i}' | sort -n | paste -sd, -)
  fi
  if [[ -n "$P_CPUS" && -n "$E_CPUS" ]] && taskset -pc "$E_CPUS" $$ >/dev/null 2>&1; then
    echo "pin=on P=$P_CPUS E=$E_CPUS omp_threads=$OMP_THREADS" > "$RUN_DIR/cpu_pin.txt"; log "cpu-pin: front end -> P-cores $P_CPUS, rest -> E-cores $E_CPUS, OMP/MKL threads $OMP_THREADS"
  else CPU_PIN=0; echo "pin=FAILED (P=[$P_CPUS] E=[$E_CPUS]); running unpinned" > "$RUN_DIR/cpu_pin.txt"; log "WARNING: cpu-pin requested but the core split / taskset failed; unpinned"; fi
else echo "pin=off" > "$RUN_DIR/cpu_pin.txt"; fi
dump_affinity() {   # <label>: affinity of every process (all threads of a process share it unless a library pinned them: `taskset -a` lists per thread, uniq'd per process here)
  [[ -n "${RUN_DIR:-}" ]] || return 0
  { echo "== $1 $(date +%s.%N)"; for pid in $(ps -eo pid=); do
      [[ -r /proc/$pid/comm ]] || continue
      echo "$pid $(cat /proc/$pid/comm) | $(taskset -a -pc $pid 2>/dev/null | sed 's/.*: //' | sort | uniq -c | tr '\n' ';') | $(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null | cut -c1-110)"
    done; } >> "$RUN_DIR/affinity.txt" 2>/dev/null; true
}
pin_frontend_pids() {   # non-v11 front ends: pin the processes of FE_PIN_RE to the P-cores (all threads); v11 is pinned by its own roslaunch
  [[ $CPU_PIN == 1 && "$FRONTEND" != v11 ]] || return 0
  for pid in $(pgrep -f "$FE_PIN_RE" 2>/dev/null); do taskset -a -pc "$P_CPUS" $pid >/dev/null 2>&1; done; true
}
{ [[ -f "$(dirname "$OUT_ROOT")/t_launch.txt" ]] && echo "docker_launch $(cat "$(dirname "$OUT_ROOT")/t_launch.txt")"; echo "container_start $T_START"; } > "$RUN_DIR/phase_times.tsv"
echo "$FS_MODE" > "$RUN_DIR/fs_mode.txt"; echo "$VARIANT" > "$RUN_DIR/variant.txt"; echo "$DEBUG_TRACKS" > "$RUN_DIR/debug_tracks.txt"; echo "$FE_LABEL" > "$RUN_DIR/frontend.txt"; echo "$FE_VARIANT_LABEL" > "$RUN_DIR/frontend_variant.txt"; echo "$DIAG_GTFILTER_BOOL" > "$RUN_DIR/diag_gtfilter.txt"; echo "$REF_PATH" > "$RUN_DIR/ref_path.txt"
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
ROBOT_R=$(sed -n 's/^robot_radius: *\([0-9.]*\).*/\1/p' $SETTINGS | head -1)   # THE robot disc radius (planner constraints, guidance, decomp offset, adapter, map check, metrics)
OBS_R=$(sed -n 's/^obstacle_radius: *\([0-9.]*\).*/\1/p' $SETTINGS | head -1)  # radius the planner gives every exported obstacle (GT pedestrian radius is in the scene yaml)
DT=$(sed -n 's/^integrator_step: *\([0-9.]*\).*/\1/p' $SETTINGS | head -1)   # planner stage step (the adapter's dt)
# Planner safety margin delta [m] (scot_bridge.chord_margin, applied to every exported obstacle radius by scot_to_tmpc.py, see there):
# R = ROBOT_R + smallest pedestrian radius of the scene (the collision criterion), v_c = VMAX + largest scripted pedestrian speed
# (scene generator: max of study_primitives.SPEED_PERSON and motion_library.SPEED_RANGE), dt = DT.  The adapter derives the same number from
# the same three launch args (r_ped, v_ped_max, dt); it is computed here only to record it (adapter_settings.txt, planning_metrics.json).
read -r V_PED_MAX R_PED MARGIN_DELTA < <($PY - <<PYEOF
import re, sys, yaml
sys.path.insert(0, "$SF/src/mpc_nav/scripts")
import scot_bridge
sb = "$SF/src/scot_bench/src/scot_bench/"
v = max(float(re.search(pat, open(sb + f).read(), re.M).group(1))
        for f, pat in (("study_primitives.py", r"^SPEED_PERSON = \([^,]*,\s*([0-9.]+)\)"), ("motion_library.py", r"^SPEED_RANGE = \([^,]*,\s*([0-9.]+)\)")))
scn = yaml.safe_load(open("$SCENE"))
r = min([float(p["radius"]) for p in scn.get("pedestrians", []) if p.get("radius")] or [0.25])
print(v, r, repr(scot_bridge.chord_margin($ROBOT_R + r, $VMAX + v, $DT)))
PYEOF
)
[[ -n "$DT" && -n "$V_PED_MAX" && -n "$R_PED" && -n "$MARGIN_DELTA" ]] || { echo "cannot derive the planner margin delta (dt / scene pedestrian radius / scripted ped speed)" >&2; exit 2; }
[[ -n "$RISK" && -n "$MAXOBS" && -n "$VMAX" && -n "$ROBOT_R" && -n "$OBS_R" ]] || { echo "cannot read risk/max_obstacles/v_max/robot_radius/obstacle_radius from the planner config" >&2; exit 2; }
echo "$SELECTION" > "$RUN_DIR/selection.txt"; echo "$EXPORT_VARIANT" > "$RUN_DIR/export_variant.txt"
echo "robot_radius=$ROBOT_R obstacle_radius_planner=$OBS_R (settings.yaml, used only for an exported obstacle without its own radius) margin_delta=$MARGIN_DELTA (added by scot_to_tmpc.py to every exported obstacle radius); metrics: robot_radius from here, GT pedestrian radius from the scene yaml" > "$RUN_DIR/radii.txt"
echo "frontend=$FRONTEND early_stack=$EARLY fast_teardown=$FAST_TEARDOWN export_variant=$EXPORT_VARIANT risk=$RISK max_obstacles=$MAXOBS selection=$SELECTION v_max=$VMAX r_robot=$ROBOT_R r_obstacle=$OBS_R margin_delta=$MARGIN_DELTA (r_ped=$R_PED v_ped_max=$V_PED_MAX dt=$DT) appearance=$APPEARANCE goal_tol=$GOAL_TOL goal_settle=$GOAL_SETTLE diag_gtfilter=$DIAG_GTFILTER_BOOL" > "$RUN_DIR/adapter_settings.txt"
cp /scripts/arena_perception.yaml /scripts/arena_scot_tracker.yaml /scot_ws/src/umap/config/scot_tracker.yaml "$RUN_DIR/" 2>/dev/null
if [[ $FRONTEND == v11 ]]; then   # the v1.1 overlay (OVERLAY_V11 of arena_launch.sh, mounted at /v11_ws, built from the v1.1 DOA tree)
  [[ -f /v11_ws/devel/setup.bash ]] || { echo "--frontend v11 needs the v1.1 overlay at /v11_ws (arena_launch.sh with OVERLAY_V11=<overlay>, built with OV=/v11_ws build_overlay.sh)" >&2; exit 2; }
  cp /v11_ws/BUILT_FROM.txt "$RUN_DIR/v11_overlay_built_from.txt" 2>/dev/null || echo MISSING > "$RUN_DIR/v11_overlay_built_from.txt"
  V11_UMAP=$(readlink -f /v11_ws/src/umap)
  { echo "v11 umap $V11_UMAP"; git -C "$V11_UMAP" rev-parse HEAD 2>&1; git -C "$V11_UMAP" status --porcelain 2>&1; } > "$RUN_DIR/v11_tree_state.txt"
  cp "$V11_UMAP/config/$V11_CONFIG" "$V11_UMAP/launch/arena_v11.launch" "$RUN_DIR/" 2>/dev/null
  cp /scot_ws/src/mpc_nav/scripts/v11_to_scotarray.py "$RUN_DIR/" 2>/dev/null
  mkdir -p "$RUN_DIR/kf_log"
  V11_DUMP_ARGS=""; if [[ $V11_DUMP == 1 ]]; then   # backbone feature dump (calibration runs); the mounts are in arena_launch.sh
    mkdir -p "$RUN_DIR/dump"; V11_DUMP_ARGS="dump_backbones:=clip_vitb32,dinov2_vits14,dinov3_vits16,resnet50 dump_dir:=$RUN_DIR/dump"
    [[ -d /models/dinov3_vits16 && -d /pylib ]] || { echo "--v11-dump needs /models/dinov3_vits16 and /pylib (arena_launch.sh mounts them with OVERLAY_V11)" >&2; exit 2; }
  fi
  echo "v11 config $V11_CONFIG frontend $FRONTEND_NAME dump=$V11_DUMP extra_launch_args=$V11_LARGS" > "$RUN_DIR/v11_config.txt"
fi
[[ "$VARIANT" != none ]] && cp "/scripts/scot/variants/$VARIANT.yaml" "$RUN_DIR/variant_$VARIANT.yaml"
cp /scripts/scot_arena.launch "$RUN_DIR/" 2>/dev/null; cp -r /scripts/frontends "$RUN_DIR/frontends" 2>/dev/null; cp /scot_ws/src/mpc_nav/scripts/gt_frontend.py "$RUN_DIR/" 2>/dev/null
cp -r /scripts/robots/scot_disc "$RUN_DIR/robot_entity"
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

# ---- pre-launch chores (2026-11-25 harness speed): free-space check (map yaml/png in the world frame: start, goal, straight route for the robot disc, crossers' paths for a pedestrian),
#      static world as small files (static_map/, static_map.json, clutter.csv: Part D input, known static map of the planner grid) and the reference path A* (--ref-path astar: known static map +
#      scene clutter, once, ROS-free, ~1 s) run in the BACKGROUND, in parallel with Arena's bring-up; join_chores (after the scenario is selected, before the scene is spawned) waits for them
#      and keeps the old fatal exits and EXIT_REASONs. None of them reads anything Arena produces.
MC_PID=""; EX_PID=""; AS_PID=""
if [[ $MAP_CHECK == 1 ]]; then
  $PY $SD/map_check.py check --map "$MAP" --scene "$SCENE" --robot-radius "$ROBOT_R" ${SCEN_JSON_IN:+--start-world $SX $SY} --out "$RUN_DIR/map_check.json" > "$RUN_DIR/map_check.log" 2>&1 &
  MC_PID=$!
fi
$PY $SD/export_static_map.py --map "$MAP" --scene "$SCENE" --out-dir "$RUN_DIR" > "$RUN_DIR/export_static_map.log" 2>&1 &
EX_PID=$!
if [[ $REF_PATH == astar ]]; then
  $PY $SD/arena_astar_path.py --map "$MAP" --scene "$SCENE" --start $SX $SY --goal $GX $GY --robot-radius "$ROBOT_R" --out-dir "$RUN_DIR" > "$RUN_DIR/ref_path_astar.log" 2>&1 &
  AS_PID=$!
fi
join_chores() {
  if [[ -n $MC_PID ]]; then
    wait $MC_PID; MC=$?
    log "map_check: $(tr -d ' \n' < "$RUN_DIR/map_check.json" | grep -o '"start_clearance":[0-9.e-]*\|"route_min_clearance":[0-9.e-]*\|"ok":[a-z]*' | tr '\n' ' ')"
    if [[ $MC != 0 ]]; then log "FATAL: map_check failed (start/goal/route/crossers not free for the robot, see map_check.json); --no-map-check overrides"; echo "EXIT_REASON=map_check_failed" > "$RUN_DIR/events.txt"; exit 3; fi
  fi
  wait $EX_PID || { log "FATAL: static map export failed: $(tail -1 "$RUN_DIR/export_static_map.log")"; echo "EXIT_REASON=static_map_export_failed" > "$RUN_DIR/events.txt"; exit 3; }
  if [[ -n $AS_PID ]]; then
    wait $AS_PID || { log "FATAL: A* reference path failed: $(tail -1 "$RUN_DIR/ref_path_astar.log")"; echo "EXIT_REASON=astar_failed" > "$RUN_DIR/events.txt"; exit 3; }
    log "$(tail -1 "$RUN_DIR/ref_path_astar.log")"
  fi
  mark chores_done
}
# ---- Arena scenario JSON: robot start + a dummy goal OFF the route (Arena's task generator must never see the goal
#      reached, else it resets the world; it lies INSIDE the map wall so MBF finds no plan even before it is killed), no Arena obstacles (scripted crossers + boxes are spawned by arena_scene_node)
SCEN_DIR=$ARENA_WS/$MAP/scenarios; JSON=scot_${SCEN_ID}_s${SEED}_$(hostname)_$$.json   # hostname = container id: parallel containers share this dir and have equal PIDs
if [[ -n "$SCEN_JSON_IN" ]]; then cp "$SCEN_JSON_IN" "$SCEN_DIR/$JSON"; else
cat > "$SCEN_DIR/$JSON" <<J
{"robots":[{"start":[$SX,$SY,$SYAW],"goal":[$DGX,$DGY,0.0]}],"obstacles":{"static":[],"dynamic":[]}}
J
fi
cp "$SCEN_DIR/$JSON" "$RUN_DIR/arena_scenario.json"
{ echo "DISPLAY=${DISPLAY:-}"; echo "SCOT_RENDER=${SCOT_RENDER:-cpu}"; glxinfo -B 2>/dev/null | grep -i "OpenGL renderer\|OpenGL vendor\|direct rendering"; } > "$RUN_DIR/render.txt" 2>&1   # which GL stack rendered the cameras
PIDS=(); BAG_PID=""; EARLY_PID=""; V11_PID=""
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
  if [[ $FAST_TEARDOWN == 1 ]]; then
    hard_kill
  else
    for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill -INT "$p" 2>/dev/null; done
    sleep 2
    for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill -TERM "$p" 2>/dev/null; done
    [[ -n "${ARENA_PID:-}" ]] && { kill -INT "$ARENA_PID" 2>/dev/null; wait "$ARENA_PID" 2>/dev/null; }
  fi
  rm -f "$SCEN_DIR/$JSON"
  mark exit; write_phase_json
}
trap cleanup EXIT
# the SCOT front end's slow loader (CLIP worker) starts as soon as the ROS master and /clock exist, in parallel with Arena's bring-up
STACK_COMMON=(sx:=$SX sy:=$SY gx:=$GX gy:=$GY export_level:=$EXPORT export_variant:=$EXPORT_VARIANT sigma_a:=$SIGMA_A vref:="$VREF"
  risk:=$RISK max_obstacles:=$MAXOBS selection:=$SELECTION v_max:=$VMAX r_robot:=$ROBOT_R r_obstacle:=$OBS_R dt:=$DT r_ped:=$R_PED v_ped_max:=$V_PED_MAX diag_gtfilter:=$DIAG_GTFILTER_BOOL scene:=$RUN_DIR/scene.yaml static_map_dir:=$RUN_DIR/static_map clutter_csv:=$RUN_DIR/clutter.csv)
maybe_start_early() {
  [[ $EARLY == 1 && -z "$EARLY_PID" && $FRONTEND == scot && $APPEARANCE == 1 ]] || return 0
  rostopic list 2>/dev/null | grep -q '^/clock$' || return 0
  roslaunch $SD/scot_arena.launch frontend:=scot stage:=early appearance:=true "${STACK_COMMON[@]}" > "$RUN_DIR/roslaunch_scot_early.log" 2>&1 &
  EARLY_PID=$!; PIDS+=($EARLY_PID); mark early_stack_launched; log "early stage (CLIP worker) launched (pid $EARLY_PID), parallel to Arena's bring-up"
}
# SCOT v1.1 nodes (frontend v11): own roslaunch, in a subshell that puts the v1.1 overlay (its `umap` shadows the v2 one) in front. Started as soon as /clock exists (the
# CLIP worker is the slow loader), in parallel with Arena's bring-up. K6 logs -> $RUN_DIR/kf_log (gzip CSV, written at the node's shutdown).
maybe_start_v11() {
  [[ $FRONTEND == v11 && -z "$V11_PID" ]] || return 0
  rostopic list 2>/dev/null | grep -q '^/clock$' || return 0
  ( set +u; source /v11_ws/devel/setup.bash
    [[ $V11_DUMP == 1 ]] && export PYTHONPATH=/pylib:$PYTHONPATH   # transformers 4.56 for dinov3 (host /data/scot_pilot/pylib_tf456), only for the v1.1 nodes
    export PYTHONUNBUFFERED=1
    PINCMD=(); if [[ $CPU_PIN == 1 ]]; then PINCMD=(taskset -c "$P_CPUS"); export OMP_NUM_THREADS=$OMP_THREADS MKL_NUM_THREADS=$OMP_THREADS OPENBLAS_NUM_THREADS=$OMP_THREADS; fi
    exec "${PINCMD[@]}" roslaunch umap arena_v11.launch config:=$V11_CONFIG depth_topic:=/scot_disc/rgbd/depth/image_raw rgb_topic:=/scot_disc/rgbd/rgb/image_raw kf_log_dir:=$RUN_DIR/kf_log use_appearance:=true legacy_velmeas:=true masktrack_fixed_frame:=odom $V11_DUMP_ARGS $V11_LARGS ) > "$RUN_DIR/roslaunch_v11.log" 2>&1 &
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
TG_MODE=fixed; TG_NOTE="--tg-fixed-sleep"
if [[ $TG_EVENT == 1 ]]; then   # env-gated patch of the task generator (atomic, idempotent; see install_tg_patch.sh); no patch = Arena as shipped
  if bash $SD/install_tg_patch.sh > "$RUN_DIR/install_tg_patch.log" 2>&1; then TG_MODE=event; TG_NOTE="patched task generator, SCOT_TG_EVENT_START=1"
  else TG_NOTE="install_tg_patch.sh failed (see install_tg_patch.log): fixed sleeps"; log "WARNING: $TG_NOTE"; fi
fi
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
  maybe_start_early; maybe_start_v11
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
  APP_BOOL=true; [[ $APPEARANCE == 1 ]] || APP_BOOL=false
  STATIC_BOOL=true; [[ $STATIC_CHANNEL == 1 ]] || STATIC_BOOL=false
  echo "static_channel=$STATIC_BOOL planner=$(cat "$RUN_DIR/planner.txt")" > "$RUN_DIR/static_channel.txt"
  cp /scripts/arena_static_costmap.yaml "$RUN_DIR/" 2>/dev/null
  [[ $REF_PATH == global ]] && cp /scripts/arena_global_costmap.yaml /scripts/arena_global_path.launch "$RUN_DIR/" 2>/dev/null
  [[ -n "$FLOOR_Z" ]] || FLOOR_Z=$(grep -A3 "position:" "$RUN_DIR/odom_at_ready.txt" | awk '/ z:/{z=$2} END{print (z==""?"0.0":z)}')
  echo "$FLOOR_Z" > "$RUN_DIR/floor_z.txt"
  STAGE=all; [[ -n "$EARLY_PID" ]] && STAGE=late   # the CLIP worker is already loading (early stage): start the rest only
  if [[ -n "$INJECT" ]]; then   # error injection between the oracle and the bridge (before the front end, so no oracle message is missed)
    $PY $SD/perturb_tracks.py _spec:="$INJECT" _seed:=$SEED _scene_key:="$SCENE_KEY" _stats_file:=$RUN_DIR/inject_stats.json > "$RUN_DIR/roslaunch_perturb.log" 2>&1 &
    PIDS+=($!)
  fi
  roslaunch $SD/scot_arena.launch frontend:=$FRONTEND floor_z:=$FLOOR_Z stage:=$STAGE static_channel:=$STATIC_BOOL appearance:=$APP_BOOL "${STACK_COMMON[@]}" > "$RUN_DIR/roslaunch_scot.log" 2>&1 &
  SCOT_PID=$!; PIDS+=($SCOT_PID); mark stack_launched
  if [[ $REF_PATH == global ]]; then   # off-the-shelf global planner + its costmap, in parallel with the perception warm-up
    roslaunch $SD/arena_global_path.launch > "$RUN_DIR/roslaunch_global.log" 2>&1 &
    PIDS+=($!)
  fi
  # pre-GO metadata + throttles (item 3): the static costmap wait runs in the background from here (same command and file; its timeout now also covers the perception warm-up that precedes the join), the
  # throttles start as soon as the stack is launched (topic_tools throttle subscribes lazily; their source topics exist or appear within seconds)
  if [[ $STATIC_CHANNEL == 1 ]]; then
    timeout $((READY_TIMEOUT + 40)) rostopic echo -n1 /static_costmap/costmap_node/costmap/costmap/info > "$RUN_DIR/static_costmap_info.txt" 2> "$RUN_DIR/static_costmap_info.err" &   # (stderr apart: the "does not appear to be published yet" warning of a not-yet-advertised topic must not enter the file)
    COSTMAP_PID=$!
  fi
  rosrun topic_tools throttle messages /gazebo/model_states 20 /scot_arena/model_states_20hz > "$RUN_DIR/roslaunch_throttle.log" 2>&1 &
  PIDS+=($!)
  if [[ ${REC_POINTS:-0} == 1 ]]; then   # --rec-points: umap non-ground points (camera frame) throttled to 5 Hz -> /scot_arena/nonground_5hz (I10 test: does a low box show up in the depth points)
    rosrun topic_tools throttle messages /umap/nonground_points 5 /scot_arena/nonground_5hz > "$RUN_DIR/roslaunch_throttle_points.log" 2>&1 &
    PIDS+=($!)
  fi
  if [[ $STATIC_CHANNEL == 1 ]]; then   # the grid T-MPC reads (decayed perceived grid + known static map, static_decay_gate.py) at 3 Hz; the perceived-only grid below keeps the meaning of the perception metrics
    rosrun topic_tools throttle messages /static_costmap/planner_costmap 3 /scot_arena/static_costmap_planner_3hz > "$RUN_DIR/roslaunch_throttle_planner_costmap.log" 2>&1 &
    PIDS+=($!)
  fi
  if [[ $STATIC_CHANNEL == 1 ]]; then   # costmap grid at 3 Hz for debugging / the renderer (the full 15 Hz grid is 1.2 MB/s)
    rosrun topic_tools throttle messages /static_costmap/costmap_node/costmap/costmap 3 /scot_arena/static_costmap_3hz > "$RUN_DIR/roslaunch_throttle_costmap.log" 2>&1 &
    PIDS+=($!)
  fi

  TRIG_EXTRA=(); [[ $REF_PATH == global ]] && TRIG_EXTRA=(_publish_path:=false)   # global: the path comes from arena_global_path.py
  [[ $REF_PATH == astar ]] && TRIG_EXTRA=(_path_file:=$RUN_DIR/ref_path_points.csv)   # astar: the stored path, published once at GO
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
  maybe_start_early; maybe_start_v11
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
$PY - <<PYEOF
import csv, re, yaml
d = yaml.safe_load(open("$RUN_DIR/scene.yaml"))
log = open("$RUN_DIR/roslaunch_scene.log").read()
sdf = {int(m.group(1)): (m.group(2), m.group(3)) for m in re.finditer(r"ped(\d+) skin (\S*) -> (\S+)", log)}
try:
    tab = {s["skin_id"]: (s.get("rendered_lit") or {}).get("height_m") for s in yaml.safe_load(open("$SD/skins/skin_table.yaml"))["skins"]}
except Exception:
    tab = {}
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
# ---- readiness gate: tracker + adapter alive (/scot/perception_ok True) AND the appearance worker warmed up (/scot/appearance_ready True,
#      latched). No dummy messages: the worker publishes the flag itself after loading CLIP and warming every batch size.
WAIT_ARGS=(--ready --timeout $READY_TIMEOUT); [[ $APPEARANCE == 1 ]] && WAIT_ARGS+=(--appearance)
log "SCOT stack launched (frontend $FRONTEND, stage $STAGE), waiting for /scot/perception_ok$([[ $APPEARANCE == 1 ]] && echo ' + /scot/appearance_ready') (timeout ${READY_TIMEOUT} s)"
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
if [[ $REF_PATH == global ]]; then   # make_plan service up and the global costmap (map + obstacle layer) publishing before GO; the replanning node starts here, waits for the goal at GO
  GOK=0; for w in $(seq 1 150); do rosservice list 2>/dev/null | grep -q '^/global_planner_node/make_plan$' && { GOK=1; break; }; sleep 0.4; done
  [[ $GOK == 1 ]] && timeout 40 rostopic echo -n1 /global_planner_node/costmap/costmap/info > "$RUN_DIR/global_costmap_info.txt" 2>&1 \
    && log "global planner up, costmap: $(tr -d '\n ' < "$RUN_DIR/global_costmap_info.txt" | cut -c1-140)" \
    || { log "FATAL: global planner / global costmap not ready"; tail -5 "$RUN_DIR/roslaunch_global.log" >&2; echo "EXIT_REASON=global_planner_not_ready" >> "$RUN_DIR/events.txt"; exit 3; }
  $PY $SD/arena_global_path.py _sx:=$SX _sy:=$SY _gx:=$GX _gy:=$GY _events_file:=$RUN_DIR/global_path_events.jsonl > "$RUN_DIR/roslaunch_global_path.log" 2>&1 &
  PIDS+=($!)
fi
# join the background metadata jobs (item 3). The planner does not solve without a costmap: it must exist before GO (the wait started at the stack launch)
if [[ $STATIC_CHANNEL == 1 ]]; then
  wait $COSTMAP_PID \
    && log "static costmap up: $(tr -d '\n ' < "$RUN_DIR/static_costmap_info.txt" | cut -c1-120)" \
    || { log "FATAL: static costmap not publishing"; echo "EXIT_REASON=static_costmap_not_ready" >> "$RUN_DIR/events.txt"; exit 3; }
fi
wait "${META_PIDS[@]}" 2>/dev/null
log "pre-go: camera_info/header/topic lists captured"
# ---- 5. recording
TRACKS_EXTRA=""; [[ $FRONTEND != scot ]] && TRACKS_EXTRA=" /frontend/tracks"   # non-SCOT front ends: their own track output
TOPICS="/tf /tf_static /clock /scot_disc/odom /scot_disc/cmd_vel /mpc/cmd_vel_raw /mpc/status /scot_arena/goal /scot_arena/go \
 /pedsim_simulator/simulated_agents /scot_arena/model_states_20hz /scot/tracks /scot/perception_ok /scot/safety_stop /scot/tracker_ms \
 /scot/tracker_details /doa_obstacles_tmpc /scot/export_dropped /scot/appearance_request /scot/appearance_result /scot/appearance_ready \
 /appearance_worker/stats /umap/3D_bounding_boxes /umap/2D_bounding_boxes /scot_disc/rgbd/depth/camera_info /scot_disc/rgbd/rgb/camera_info \
 /scot/static_filter_stats /mpc/decomp_stats /mpc/costmap_stats /scot_arena/static_costmap_3hz /scot_arena/triggers$TRACKS_EXTRA"  # 2D boxes: image-border truncation (bag_to_csv box columns)
[[ $STATIC_CHANNEL == 1 ]] && TOPICS="$TOPICS /scot_arena/static_costmap_planner_3hz /scot/static_decay_stats"   # the grid T-MPC reads (perceived + decay + known static map), the decay gate's counters
[[ $DIAG_GTFILTER == 1 ]] && TOPICS="$TOPICS /scot/diag_gtfilter"
[[ -n "$INJECT" ]] && TOPICS="$TOPICS /frontend/tracks_raw"   # --inject: the oracle's unperturbed output (the input of perturb_tracks.py)   # diag_gtfilter counters of the adapter: [stamp, slots in, slots removed, GT count]
[[ $FRONTEND == v11 ]] && TOPICS="$TOPICS /v11/rematch/tracker_details /v11/umap/3D_bounding_boxes"   # v1.1 fine-tracker output (small), the input of the bridge; the detector's 3D boxes (small, debugging)
[[ $FS_MODE != off ]] && TOPICS="$TOPICS /scot/tracks_debug /scot/freespace_stats"   # free-space evidence logs (SCOT tracker, plan 3.3)
[[ $FS_MODE == off && $DEBUG_TRACKS == 1 ]] && TOPICS="$TOPICS /scot/tracks_debug"    # tracker debug table without the free-space module (variants)
[[ $REF_PATH == astar ]] && TOPICS="$TOPICS /input/reference_path"   # the path T-MPC received (also in ref_path_points.csv)
[[ $REF_PATH == global ]] && TOPICS="$TOPICS /input/reference_path /scot_arena/global_path_stats /global_planner_node/costmap/costmap"   # the path T-MPC follows, the replan counters, the global costmap grid (1 Hz)
if [[ $DEBUG == 1 ]]; then
  TOPICS="$TOPICS /scot_disc/rgbd/rgb/image_raw/compressed /scot_disc/rgbd/depth/cdepth/compressedDepth \
 /mpc_planner_jackalsimulator/markers"
  rosrun image_transport republish raw compressedDepth in:=/scot_disc/rgbd/depth/image_raw out:=/scot_disc/rgbd/depth/cdepth > "$RUN_DIR/roslaunch_republish.log" 2>&1 &
  PIDS+=($!)
  # planner / guidance visual markers (names depend on ros_tools VISUALS; recorded by regex below)
fi
# (throttles are started right after the stack launch, see above)
[[ ${REC_POINTS:-0} == 1 ]] && TOPICS="$TOPICS /scot_arena/nonground_5hz"   # --rec-points: umap non-ground points throttled to 5 Hz (I10 test)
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
for w in $(seq 1 15); do T=$(rostopic list 2>/dev/null); grep -q '^/scot_arena/model_states_20hz$' <<< "$T" && { [[ $STATIC_CHANNEL == 0 ]] || grep -q '^/scot_arena/static_costmap_3hz$' <<< "$T"; } && break; sleep 0.2; done
log "pre-go: throttle topics advertised"
REGEX_ARGS=()
[[ $DEBUG == 1 ]] && REGEX_ARGS=(-e "/mpc_planner.*" -e "/guidance.*" -e "/visualization_marker.*")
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
rosbag record -O "$RUN_DIR/raw.bag" --lz4 $TOPICS "${REGEX_ARGS[@]}" > "$RUN_DIR/roslaunch_bag.log" 2>&1 &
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
pin_frontend_pids; ( dump_affinity at_go ) &   # background: the ps/taskset sweep must not delay the episode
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
if [[ $FAST_TEARDOWN == 1 ]]; then
  hard_kill; ARENA_PID=""   # bag is closed; the container is --rm, nothing else persists: no roslaunch SIGINT escalation (~15-20 s)
else
  kill -INT $SCOT_PID 2>/dev/null; wait $SCOT_PID 2>/dev/null
  [[ -n "$EARLY_PID" ]] && { kill -INT $EARLY_PID 2>/dev/null; wait $EARLY_PID 2>/dev/null; }
  kill -INT $ARENA_PID 2>/dev/null; wait $ARENA_PID 2>/dev/null; ARENA_PID=""
fi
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
printf '%q ' --run-dir "$RUN_DIR" --scene "$SCENE" --sigma-a $SIGMA_A --export-level $EXPORT --goal-tol $GOAL_TOL --goal-settle $GOAL_SETTLE --map "$MAP" --robot-radius "$ROBOT_R" \
  --planner-obstacle-radius "$OBS_R" --planner-margin-delta "$MARGIN_DELTA" --vref "$(head -1 "$RUN_DIR/vref.txt")" --vref-source "$(sed -n 2p "$RUN_DIR/vref.txt" | cut -d' ' -f1)" --frontend "$FRONTEND_NAME" > "$RUN_DIR/metrics_args.txt"
if [[ $PROCESS == 1 ]]; then
  log "computing metrics"
  bash $SD/process_run.sh "$RUN_DIR" >&2   # (writes metrics.log itself)
else
  echo "post_pending $(date +%s.%N)" > "$RUN_DIR/post_pending.txt"   # marker: the metrics step (process_run.sh) has not run; Gazebo-free, ROS-master-free (own roscore), GPU-free
  log "metrics left to process_run.sh / post_queue.sh (--no-process): $RUN_DIR"
fi
log "done $RUN_DIR"
