#!/usr/bin/env bash
# Task A probe (inside scot-arena:noetic under xvfb, via `arena_launch.sh xjob <id> "bash /scripts/taskA_probe_static_models.sh <out_dir>"`):
# Arena (map_empty, tm_obstacles:=scenario) spawns every candidate static model from a probe scenario JSON; probe_static_models.py measures them.
# Same Arena start-up as arena_scot_run.sh (scenario chosen by dynamic_reconfigure before the first reset, MBF killed), written independently.
set -uo pipefail
OUT=${1:?out dir}; WORLD=map_empty
source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
PY=/opt/arena_venv/bin/python3; mkdir -p "$OUT"
# Arena's gazebo.launch overrides GAZEBO_MODEL_PATH with worlds/<world>/models, so `model://<name>/sdf/...` of the static library cannot be
# resolved (mesh visuals missing). Gazebo also searches ~/.gazebo/models: link the library there (inside the container only).
if [[ "${PROBE_LINK_MODELS:-1}" == 1 ]]; then mkdir -p ~/.gazebo/models; for d in /ws/src/arena/simulation-setup/entities/obstacles/static/*/; do ln -sfn "${d%/}" ~/.gazebo/models/$(basename "$d"); done; fi
SCEN_DIR=/ws/src/arena/simulation-setup/worlds/$WORLD/scenarios; JSON=taskA_probe_$$.json
$PY - "$SCEN_DIR/$JSON" "$OUT" <<'PYE'
import json, sys
models = ["shelf", "pallet", "pallet2", "pallet_jack_1", "pallet_jack_2", "pallet_jack_3", "warehouse_shelf", "table", "office_desk", "office_chair", "chair", "tree"]
xs, ys = [5, 12, 19, 26], [5, 12, 19]
pos = {}; static = []
for i, m in enumerate(models):
    x, y = xs[i % 4], ys[i // 4]; pos[m] = [x, y]
    static.append({"name": "probe_" + m, "model": m, "pos": [x, y, 0.0]})
json.dump({"robots": [{"start": [2.0, 2.0, 0.0], "goal": [0.2, 0.2, 0.0]}], "obstacles": {"static": static, "dynamic": []}}, open(sys.argv[1], "w"), indent=1)
json.dump({"probe_" + m: p for m, p in pos.items()}, open(sys.argv[2] + "/models.json", "w"))
PYE
cp "$SCEN_DIR/$JSON" "$OUT/arena_scenario.json"
cleanup() { [[ -n "${ARENA_PID:-}" ]] && { kill -INT "$ARENA_PID" 2>/dev/null; wait "$ARENA_PID" 2>/dev/null; }; rm -f "$SCEN_DIR/$JSON"; }
trap cleanup EXIT
( source /opt/arena_venv/bin/activate; bash /scripts/install_robot.sh || exit 3
  exec roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=scot_disc local_planner:=teb \
    map_file:=$WORLD tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false timeout:=-1 ) > "$OUT/roslaunch_arena.log" 2>&1 &
ARENA_PID=$!
SET=0
for i in $(seq 1 120); do sleep 1
  kill -0 $ARENA_PID 2>/dev/null || { echo "ARENA DIED"; break; }
  if rosnode list 2>/dev/null | grep -q "^/task_generator_server$" && rosservice list 2>/dev/null | grep -q "^/task_generator_server/set_parameters$"; then
    rosnode kill /task_generator_filewatcher >/dev/null 2>&1; sleep 2
    for k in 1 2 3; do
      timeout 20 rosrun dynamic_reconfigure dynparam set /task_generator_server SCENARIO_file "$JSON" > "$OUT/dynparam_set.log" 2>&1
      sleep 2; [[ "$(rosparam get /task_generator_server/SCENARIO_file 2>/dev/null)" == "$JSON" ]] && { SET=1; break; }
    done
    break
  fi
done
[[ $SET == 1 ]] || { echo "FATAL scenario not set"; exit 3; }
OK=0
for i in $(seq 1 360); do sleep 1
  kill -0 $ARENA_PID 2>/dev/null || { echo "ARENA DIED"; break; }
  rosnode list 2>/dev/null | grep -q "^/scot_disc/move_base_flex$" && rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay >> "$OUT/kill_mbf.log" 2>&1
  (( i % 4 == 0 )) || continue
  if rosparam get /task_generator_setup_finished 2>/dev/null | grep -qi true && rostopic list 2>/dev/null | grep -q "^/scot_disc/rgbd/depth/image_raw$"; then OK=1; break; fi
done
[[ $OK == 1 ]] || { echo "FATAL Arena not up"; exit 3; }
sleep 3
rosnode kill /scot_disc/move_base_flex /scot_disc/mbf_cmd_vel_relay /scot_disc/move_base_legacy_relay > "$OUT/kill_mbf.log" 2>&1
rostopic echo -n1 /gazebo/model_states/name > "$OUT/model_names_at_ready.txt" 2>&1
sleep 20   # let Arena finish its reset/respawn, then probe
rostopic echo -n1 /gazebo/model_states/name > "$OUT/model_names_before_probe.txt" 2>&1
rostopic list > "$OUT/topics.txt" 2>&1; timeout 8 rostopic hz /clock > "$OUT/clock_hz.txt" 2>&1; timeout 8 rostopic hz /scot_disc/rgbd/depth/camera_info > "$OUT/ci_hz.txt" 2>&1
PYTHONUNBUFFERED=1 $PY /scripts/taskA_probe_static_models.py "$OUT" "$OUT/models.json" 2>&1 | tee "$OUT/probe.log"
echo PROBE_EXIT=${PIPESTATUS[0]}
