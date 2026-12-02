#!/usr/bin/env bash
# Metrics of finished Arena runs, INSIDE the scot-arena container (shared by arena_scot_run.sh inline and post_queue.sh).
#   process_run.sh <run-dir | /runs/<run-id>>...     run dir = the directory with raw.bag (<out-root>/<scene>/scot_v2/run_<seed>)
# Runs arena_metrics.py with the arguments arena_scot_run.sh wrote to <run-dir>/metrics_args.txt, then stamps map / world / lighting / rtf / map_check /
# frontend / start_mode into planning_metrics.json (arena_metrics.py does not know them), and records `metrics_done` in phase_times.{tsv,json}.
# A run dir that already has planning_metrics.json is skipped (FORCE=1 recomputes; delete csv/ yourself for a fresh bag_to_csv).
# tf2_ros.Buffer (bag_to_csv) needs a master even offline: a throw-away roscore is started when none answers.
set -uo pipefail
source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
export PYTHONUNBUFFERED=1; PY=/opt/arena_venv/bin/python3; SD=/scripts
log() { printf '[process_run %s] %s\n' "$(date +%T)" "$*" >&2; }
[[ $# -ge 1 ]] || { echo "usage: process_run.sh <run-dir | /runs/<run-id>>..." >&2; exit 2; }
DIRS=()
for a in "$@"; do
  if [[ -f "$a/raw.bag" ]]; then DIRS+=("$a")
  else for d in "$a"/data/*/*/run_*; do [[ -f "$d/raw.bag" ]] && DIRS+=("$d"); done; fi
done
[[ ${#DIRS[@]} -gt 0 ]] || { echo "no run dir with raw.bag under: $*" >&2; exit 2; }
# study maps scot_m1..m4: arena_metrics.py loads the map through map_check.load (worlds/<map>/map); a metrics container that never ran arena_scot_run.sh needs the links too
SCRIPTS=$SD bash $SD/install_worlds.sh >&2 || log "WARNING: install_worlds.sh failed"
ROSCORE_PID=""
if ! rostopic list >/dev/null 2>&1; then
  [[ -n "${ROS_LOG_DIR:-}" ]] || export ROS_LOG_DIR=/tmp/roslog_process_run
  mkdir -p "$ROS_LOG_DIR"
  roscore -p 11311 > "$ROS_LOG_DIR/roscore_metrics.log" 2>&1 & ROSCORE_PID=$!
  for w in $(seq 1 100); do rostopic list >/dev/null 2>&1 && break; sleep 0.2; done   # condition wait (was: sleep 5)
fi
RC=0
for R in "${DIRS[@]}"; do
  [[ -f "$R/metrics_args.txt" ]] || { log "SKIP $R: no metrics_args.txt"; RC=1; continue; }
  if [[ -f "$R/planning_metrics.json" && "${FORCE:-0}" != 1 ]]; then log "SKIP $R: planning_metrics.json exists"; continue; fi
  log "metrics $R"
  eval "$PY $SD/arena_metrics.py $(cat "$R/metrics_args.txt")" 2>&1 | tee "$R/metrics.log"
  $PY $SD/export_run_logs.py "$R" 2>&1 | tail -2 >&2 || log "WARNING: export_run_logs.py failed ($R)"   # csv/robot.csv, csv/cmd.csv, camera_extrinsic.json (H7)
  if [[ -f "$R/planning_metrics.json" ]]; then
    $PY - <<PYEOF 2>&1 | tee -a "$R/metrics.log" >&2
import json, sys
R = "$R"
def warn(f, e): print("WARNING: %s missing or unreadable (%s: %s); field not stamped into planning_metrics.json" % (f, type(e).__name__, e), file=sys.stderr)
p = R + "/planning_metrics.json"; pm = json.load(open(p)); wi = json.load(open(R + "/world_info.json"))
try: pm["rtf"] = json.load(open(R + "/rtf.json"))
except Exception as e: warn("rtf.json", e)
pm.update(map=wi["map"], world_file=wi["world_file"], lighting=wi["lighting"],
          world_info={k: wi.get(k) for k in ("map", "world_arg", "world_file", "variant", "lighting", "scene", "source_scene", "source_world", "world_md5", "robot_radius")})
try: pm["map_check"] = json.load(open(R + "/map_check.json"))
except Exception as e: warn("map_check.json", e)
try: pm["frontend"] = open(R + "/frontend.txt").read().strip()
except Exception as e: warn("frontend.txt", e)
try: pm["frontend_variant"] = open(R + "/frontend_variant.txt").read().strip()   # gt | scot_v2 | scot_v11vel | scot_v11velgeo | dodt | fapp
except Exception as e: warn("frontend_variant.txt", e)
try:   # pilot variant (scene.yaml pilot: block, variant.csv)
    import yaml; pm["pilot"] = (yaml.safe_load(open(R + "/scene.yaml")) or {}).get("pilot")
except Exception as e: warn("scene.yaml", e)
try:   # --ref-path astar (default since 2026-11-24): the pre-computed A* path on the known static map (ref_path_astar.json); length also under the old key for the table scripts
    ra = json.load(open(R + "/ref_path_astar.json")); pm["ref_path_astar"] = {k: ra.get(k) for k in ("length_m", "straight_m", "min_clearance_m", "plan_ms", "n_expanded", "start_moved_m", "goal_moved_m", "n_clutter_polygons", "smooth_sigma_m")}
    pm["global_path_length_m"] = ra.get("length_m")
except Exception as e: warn("ref_path_astar.json", e)
try: pm["start_mode"] = open(R + "/start_mode.txt").read().split()[0]   # time|progress (arena_scot_run.sh --start-mode)
except Exception as e: warn("start_mode.txt", e)
json.dump(pm, open(p, "w"), indent=1)
PYEOF
  else RC=1; fi
  echo "metrics_done $(date +%s.%N)" >> "$R/phase_times.tsv"
  awk 'BEGIN{printf "{"} {printf "%s\"%s\": %s", (NR>1?", ":""), $1, $2} END{print "}"}' "$R/phase_times.tsv" > "$R/phase_times.json"
done
[[ -n "$ROSCORE_PID" ]] && kill -INT $ROSCORE_PID 2>/dev/null
exit $RC
