# Supplemental Experiment Operation Guide

Run commands from the `simulation_framework` workspace root:

```bash
cd /home/patrick/sim_dev/simulation_framework
```

The new runners automatically set `ROS_PACKAGE_PATH` so the experiment-local
ROS package `sup_exp` can be found. All generated results are written under
`exp/data/`.

## Experiment 1: Tracking-to-Planning

Purpose: compare different tracking inputs with the same MPC and report
collision/near-collision rate, minimum dynamic-obstacle clearance, and
prediction RMSE/ADE-style statistics.

Smoke run:

```bash
./exp/scripts/run_tracking_to_planning_sup.sh \
  --methods "ours_full oracle_gt" \
  --scenes "front_crossing:3" \
  --duration 60 \
  --repeats 1
```

Paper-style run:

```bash
./exp/scripts/run_tracking_to_planning_sup.sh \
  --methods "dodt fapp ours_no_clip ours_full oracle_gt" \
  --scenes "pair_crossing:2 front_crossing:3 random_multi:0" \
  --duration 60 \
  --repeats 3
```

Outputs:

```text
exp/data/sup_tracking_to_planning/<scene>/<method>/run_<n>/
  raw.bag
  gt.csv
  tracker.csv
  metrics.csv
  prediction_error.csv
  planning_metrics.csv
  clearance_timeseries.csv

exp/data/sup_tracking_to_planning/
  summary_metrics.csv
  summary_prediction_error.csv
  summary_planning_metrics.csv
```

Direct launch for interactive debugging:

```bash
export ROS_PACKAGE_PATH="$PWD:${ROS_PACKAGE_PATH:-}"
roslaunch exp/launch/sup_tracking_to_planning.launch method:=ours_full scene:=3 use_rviz:=true
```

Method notes:

- `ours_full`: full DOA two-stage tracking, DOA adapter, same MPC.
- `ours_no_clip`: disables CLIP matching by setting `SIMILARITY_THRESHOLD=-1`
  and `SIMILARITY_WEIGHT=0`, then relays SAM output through
  `no_clip_dummy_features.py` so rematch still receives one neutral feature
  vector per obstacle.
- `stage1_only`: uses coarse `/tracker/dynamic_obstacles` through the
  experiment adapter.
- `oracle_gt`: relays Gazebo GT `/obstacles` into the same MPC.
- `dodt`: expects `onboard_detector` to publish marker output.
- `fapp`: expects FAPP to publish `/states`; the experiment adapter converts it
  to `ObstacleArray`. The runner checks whether `obj_state_msgs` is importable
  and runs `catkin build obj_state_msgs` when needed. If the FAPP stack is not
  already wired to the current Gazebo scene, launch it separately or treat this
  as the post-processing hook.

DODT uses the local `onboard_detector/cfg/detector_param.yaml` file. There is
no `detector_param_sim.yaml` in this workspace.

## Experiment 2: Controlled Occlusion + Re-ID

Purpose: vary occlusion duration and report ID switches, Re-ID success rate,
and prediction RMSE after reappearance.

Smoke run:

```bash
./exp/scripts/run_occlusion_reid_sup.sh \
  --methods "ours_full ours_no_clip stage1_only" \
  --durations "1.0 2.0" \
  --record-duration 35 \
  --repeats 1
```

Paper-style run:

```bash
./exp/scripts/run_occlusion_reid_sup.sh \
  --methods "stage1_only ours_no_clip ours_no_fastsam ours_full dodt fapp" \
  --durations "0.5 1.0 2.0 3.0 4.0" \
  --record-duration 35 \
  --repeats 3
```

Outputs:

```text
exp/data/sup_occlusion_reid/duration_<x>s/<method>/run_<n>/
  raw.bag
  gt.csv
  tracker.csv
  metrics.csv
  prediction_error.csv
  occlusion_reid_metrics.csv
  occlusion_identity_events.csv
  occlusion_prediction_error.csv

exp/data/sup_occlusion_reid/
  summary_metrics.csv
  summary_prediction_error.csv
  summary_occlusion_reid_metrics.csv
```

Direct launch for interactive debugging:

```bash
export ROS_PACKAGE_PATH="$PWD:${ROS_PACKAGE_PATH:-}"
roslaunch exp/launch/sup_occlusion_reid.launch method:=ours_full occlusion_duration:=2.0 use_rviz:=true
```

## Experiment 3: Corridor Planning-Level + Runtime Tables

Purpose: compare DODT/FAPP/DOA ablations under the same corridor MPC task and
produce the two requested tables:

```text
exp/data/sup_corridor_planning/planning_level_table.csv
exp/data/sup_corridor_planning/module_runtime_table.csv
```

Scene: 5 cylinders cross the corridor at linearly-spaced speeds
(0.2–0.9 m/s, wrap-around mode). The planning benchmark disables the physical
side walls by default because the UMAP coarse detector otherwise locks onto
the walls and stops publishing useful dynamic-obstacle input to MPC. The robot
navigates from (0, 0) to (0, 8).

Smoke run:

```bash
./exp/scripts/run_corridor_planning_table.sh \
  --methods "ours_no_clip ours_no_sam ours_full" \
  --duration 40 \
  --repeats 1
```

Paper-style run:

```bash
./exp/scripts/run_corridor_planning_table.sh \
  --methods "dodt fapp ours_no_clip ours_no_sam ours_full" \
  --duration 70 \
  --repeats 3
```

Outputs:

```text
exp/data/sup_corridor_planning/corridor/<method>/run_<n>/
  raw.bag
  planning_metrics.csv
  planning_metrics.json
  clearance_timeseries.csv
  runtime_table.csv
  fig_corridor_trajectory.pdf     (BEV path visualization)
  fig_corridor_trajectory.png
  raw.bag includes /mpc/nav_path   (full online nav-to-goal path)

exp/data/sup_corridor_planning/
  summary_planning_metrics.csv
  summary_runtime_table.csv
  planning_level_table.csv
  planning_level_table.md
  module_runtime_table.csv
  module_runtime_table.md
```

Direct launch for interactive debugging:

```bash
export ROS_PACKAGE_PATH="$PWD:${ROS_PACKAGE_PATH:-}"
roslaunch exp/launch/sup_corridor_planning.launch method:=ours_full use_rviz:=true
```

Scene parameters (passed through launch file, adjustable via shell script):

| Param | Default | Description |
|-------|---------|-------------|
| `corridor_spacing` | 1.6 | Meters between cylinder rows along Y (produces 5 cylinders) |
| `corridor_speed` | 0.35 | Nominal speed m/s |
| `corridor_min_speed` | 0.2 | Slowest cylinder speed |
| `corridor_max_speed` | 0.9 | Fastest cylinder speed |
| `corridor_speed_variance` | 0.05 | ±jitter added to each cylinder's assigned speed |
| `corridor_motion_mode` | `wrap` | `wrap` = one-way crossing with wrap-around; `bounce` = back-and-forth |
| `corridor_spawn_walls` | `false` | Enable only for interactive wall-debug runs; leave false for the table benchmark |

Use `--duration 40` or longer for smoke tests. A 5 s run is useful only for
launch debugging; it is too short for the robot to reach `(0, 8)`, so success,
time-to-goal, and path-length-to-goal columns are not meaningful.

The corridor runner delays the fixed goal until after `--startup-wait` by
default (`--goal-start-delay auto`). This keeps the recorded bag aligned with
the full nav-to-goal process instead of dropping the initial avoidance segment
during sensor warm-up.

Metric definitions:

- `Success`: percentage of runs where `/odom` enters the fixed goal tolerance
  around `(0, 8)`. **Each per-run value is 0 or 1; the table reports mean × 100
  across all repeats.**
- `Collision`: mean collision events per run from robot/GT obstacle clearance.
  **Averaged across repeats.**
- `Min Dist.`: mean per-run minimum signed clearance to GT dynamic obstacles.
  **Averaged across repeats.**
- `Time-to-goal`: mean time to first goal entry, successful runs only.
  **Averaged across repeats (NaN runs excluded).**
- `Path Len.`: mean path length to first goal entry, successful runs only.
  **Averaged across repeats (NaN runs excluded).**
- `MPC Violations`: mean count of `/mpc/status.success == false` samples per
  run. **Averaged across repeats.**
- All metrics are computed from per-run `planning_metrics.csv` files aggregated
  by `summarize_sup_results.py` then averaged by `make_corridor_tables.py`.
  The `Runs` column reports the number of runs used.
- Runtime rows are computed only for modules that publish timing topics in the
  bag: `/rematch_statistics*` and `/mpc/status`.
- The BEV trajectory figure (`fig_corridor_trajectory.pdf`) is generated for
  each run by `calc_planning_metrics.py`; it shows the robot path color-coded
  by clearance, GT obstacle trajectories, corridor walls, and the goal.

## Reprocessing Existing Bags

Tracking-to-planning run directory:

```bash
./exp/scripts/process_bag.sh exp/data/sup_tracking_to_planning/front_crossing/ours_full/run_1 \
  --topic /doa_obstacles --no-cluster

python3 exp/scripts/stats_viz/calc_planning_metrics.py \
  --bag exp/data/sup_tracking_to_planning/front_crossing/ours_full/run_1/raw.bag \
  --output-dir exp/data/sup_tracking_to_planning/front_crossing/ours_full/run_1
```

Occlusion run directory:

```bash
./exp/scripts/process_bag.sh exp/data/sup_occlusion_reid/duration_2.0s/ours_full/run_1 \
  --topic /rematch/tracker_details --no-cluster

python3 exp/scripts/stats_viz/calc_occlusion_reid.py \
  --gt exp/data/sup_occlusion_reid/duration_2.0s/ours_full/run_1/gt.csv \
  --tracker exp/data/sup_occlusion_reid/duration_2.0s/ours_full/run_1/tracker.csv \
  --output-dir exp/data/sup_occlusion_reid/duration_2.0s/ours_full/run_1 \
  --occlusion-start 5.0 \
  --occlusion-duration 2.0
```

## SCOT v2 closed-loop runs (`--method scot_v2`)

`scot_v2` runs the new pipeline through the same harness (`run_avoidance_exp.sh`
-> `avoidance_exp.launch`), scenes and metrics as the other methods:

```text
d435 depth -> umap_extract -> /umap/3D_bounding_boxes
           -> scot_tracker -> /scot/tracks (every frame, also empty)
           -> scot_to_tmpc.py -> /doa_obstacles_tmpc (planner input)
                              -> /scot/perception_ok (heartbeat)
planner (mpc_planner) /output/command -> /mpc/cmd_vel_raw
           -> safety_gate.py -> /cmd_vel   (zero while perception_ok is False or older than t_dead = 0.5 s;
                                            state on /scot/safety_stop)
```

No coarse_match, SAM, CLIP, aggregator or detailed_match is started. The goal
publisher is the normal one (started by the harness once the bag records).

Prerequisites (build on the machine that runs it): the DOA branch `scot-v2`
(messages `ScotTrack*`, node `scot_tracker`) and a planner built with the repo's
`settings.yaml` (`probabilistic.enable: true`, `propagate_uncertainty: false`).
`--export-level` picks the adapter export level (`0a 1a 1b 2a 2b 2c`, default `0a`);
`sigma_a` of the adapter (launch arg, default 1.0) must equal `sigma_a` in
`umap/config/scot_tracker.yaml`. Other methods ignore both.

```bash
exp/scripts/run_avoidance_exp.sh --subscene pair_crossing --method scot_v2 \
  --export-level 0a --gui false --use-rviz false --duration 60 \
  --out-root /data/rosbags/avoidance_scot_v2_0a
```

The output dir is `<out-root>/<subscene>/scot_v2/run_<i>`; it does not contain the
export level, so use one `--out-root` per level (the level and the tracker yaml are
also copied to `export_level.txt` / `scot_tracker.yaml` in the run dir).

Extra bag topics (appended by the script, yaml lists untouched): `/scot/tracks`,
`/scot/perception_ok`, `/scot/safety_stop`, `/scot/tracker_ms`, `/mpc/cmd_vel_raw`.

Metrics (`planning_metrics.json`): all existing keys are unchanged. For `scot_v2`:
`rematch_msgs` = number of non-empty `/scot/tracks` messages, `planner_obstacle_msgs`
= number of non-empty `/doa_obstacles_tmpc` messages (the adapter publishes at 20 Hz
also when empty). New method-agnostic keys: `perception_topic`, `perception_msgs`
(all messages on that topic), `perception_nonempty_msgs`. New scot_v2-only keys:
`scot_perception_ok_time_frac`, `scot_safety_stop_events`, `scot_safety_stop_time_frac`,
`scot_tracker_ms_mean/p95`. Validity adds `no-scot-tracks` (no non-empty tracks) for
scot_v2 instead of `no-rematch`. A high `scot_safety_stop_time_frac` explains a "static"
run (the gate held the robot). `process_bag.sh` auto-detects `/scot/tracks` as the
tracker topic (ids are stable, so no clustering).

## Visual debugging of a closed-loop run (`--record-debug` + `render_run.py`)

Two steps: record extra topics during the run, then turn one run's bag into `debug.mp4`.
The renderer also works on bags recorded WITHOUT `--record-debug` (all runs so far): missing
streams are skipped and listed in red at the bottom of every frame.

### Recording: `run_avoidance_exp.sh --record-debug [--debug-image-hz 10]`

Default off, all methods (topics no node publishes are simply absent from the bag). Added to the
usual bag topics:

| What | Topic in the bag | How |
|---|---|---|
| RGB | `/dbg/rgb/compressed` | `/d435/image_raw` -> `topic_tools throttle` (10 Hz) -> `image_transport republish raw compressed` (JPEG q85) |
| depth | `/dbg/depth/compressedDepth` | `/d435/depth/image_raw` -> throttle -> `republish raw compressedDepth` (16-bit PNG, level 1) |
| intrinsics | `/d435/camera_info`, `/d435/depth/camera_info` | direct |
| umap 2D boxes | `/umap/2D_bounding_boxes` | direct |
| umap 3D boxes | `/dbg/boxes3d` | `exp/scripts/debug_boxes3d_relay.py`: the raw topic carries one mono8 mask image per box, which would dominate the bag, so the masks are stripped |
| appearance | `/scot/appearance_request`, `/scot/appearance_result` | direct (scot_v2 only) |
| planner trajectory | `/dbg/mpc_planner/planned_trajectory` | throttled copy of `/mpc_planner/planned_trajectory` (visualization_msgs/MarkerArray, ros_tools, frame `map`) |
| T-MPC candidates | `/dbg/mpc_planner/optimized_trajectories`, `/dbg/mpc_planner/guidance_trajectories` | throttled copies of `/mpc_planner/guidance_constraints/optimized_trajectories` (one polyline per homotopy class, selected one magenta) and `/mpc_planner/guidance_planner/trajectories`; only published by the `tmpc` planner config |
| GT | `/obstacles`, `/pedsim_simulator/simulated_agents` | direct (`/obstacles` is already in the yaml list) |
| control | `/cmd_vel`, `/mpc/cmd_vel_raw`, `/mpc/status`, `/scot/safety_stop`, `/scot/perception_ok` | direct, listed again so that non-scot_v2 methods get them if they publish them |

Transport: the compressed plugins are used when `compressed_image_transport` and
`compressed_depth_image_transport` are found by `rospack` (they are installed in the `scot:noetic`
image through `ros-noetic-image-transport-plugins`); otherwise the throttled RAW images are recorded and
`rosbag record --lz4` is used (a warning is logged and the mode is written to `record_debug.txt`
in the run dir). Throttling happens BEFORE compression, so compression runs at the debug rate, not
at the 30 Hz camera rate. `--debug-image-hz 0` records at the full camera rate (relay instead of
throttle, about 3x the image volume). The helper nodes log to `<run_dir>/debug_helpers.log`.

Expected size (ESTIMATE, not measured on the Gazebo D435 yet; check `du -h raw.bag` after the first run):
at 10 Hz roughly 40 to 110 MB/min for images (640x480 JPEG about 30-60 kB, compressedDepth about
40-120 kB), plus about 20 MB/min of planner markers for LMPCC and clearly more for T-MPC (several
trajectories per message). Raw fallback: about 1.3 GB/min before lz4.

### Rendering: `scot_bench/scripts/render_run.py` (inside the container)

```bash
# in tmux (rendering is about 0.25 s per 1920x1080 frame on a laptop CPU; no GPU or X needed)
docker run --rm --init -v $HOME/SCOT/simulation_framework:/ws -v $HOME/SCOT/runs:/runs scot:noetic bash -lc \
  'source /opt/ros/noetic/setup.bash && PYTHONPATH=/ws/src/scot_bench/src:$PYTHONPATH /usr/bin/python3 /ws/src/scot_bench/scripts/render_run.py \
     --run-dir /runs/<run-id>/data/<subscene>/scot_v2/run_1 --fps 10'
# -> <run_dir>/debug.mp4
```

Options: `--run-dir` or `--bag`, `--out`, `--t0/--t1` (s since the first `/odom`), `--fps` (default 10),
`--panels rgb,depth,bev,ts`, `--size 1920x1080`, `--bev fixed|robot` (+ `--bev-range`), `--eps` (outer
ellipse = 1-eps region, default 0.05), `--occluder cx,cy,sx,sy` (repeatable; the scene-5 box is added
automatically if the path contains `occlusion`, or put `occluders.json` in the run dir), `--still T`
(single PNG, quick look), `--encoder auto|ffmpeg|cv2|png`, `--topic key=/topic`, `--gt-topic`.
Frames sit on the camera stamps (thinned to `--fps`) so image, boxes and tracks of one frame share a
stamp; without images they sit on a regular time grid.

Needs `rosbag` (system python3.8 of the image) plus `numpy`, `matplotlib` and `pillow`; the video is
written by `ffmpeg` (libx264) if it is on PATH, else `cv2.VideoWriter` (mp4v), else a PNG sequence in
`debug_frames/`. Check once: `python3 -c "import matplotlib, PIL, numpy"` (else
`pip3 install --user matplotlib pillow` or `apt install python3-matplotlib`).

Panels: (a) RGB + 2D boxes (cyan), projected tracks (colour = id, thick = mover, dashed = tentative,
dotted = coasting; label id, existence, mover, episode, ambiguity) and appearance requests (magenta =
pending, green = valid, red = invalid result); (b) depth with the same boxes; (c) bird's-eye (odom):
robot, executed path, camera FOV, goal, planner trajectory (magenta), T-MPC candidates, GT agents
(`g<id>`, black), raw 3D detections (teal x), tracks (circle = radius, filled = mover, arrow =
velocity, solid 1-sigma and dashed 1-eps position ellipses per mode, mode weights, episode label) and the
predicted modes sent to the planner (`/doa_obstacles_tmpc`: polyline + every 3rd step ellipse, alpha
by weight, label p = probability incl. existence); (d) time series: cmd v and w raw vs gated, flags
(perception_ok, safety_stop, MPC success), min clearance to GT, ambiguity mass per track + number
of modes, tracker_ms and MPC solve time, per-track position error and NEES (2 dof, dashed = 5.99)
against GT. Tracks are matched to GT greedily within 1 m with sticky pairs, using the
moment-matched mode mixture.

Tests (no ROS): `cd src/scot_bench && python -m pytest tests/test_debug_geom.py tests/test_debug_render.py`
(the second renders 2-4 s of a synthetic fake bag end to end).


### render_run.py pitfalls (verified on omen 2026-11-06, run render-test-20261106-d)
- Use `/usr/bin/python3` (plain `python3` in the image is the conda env without rosbag) and APPEND to PYTHONPATH (`PYTHONPATH=<scot_bench>/src:$PYTHONPATH`); overwriting it removes the ROS python path.
- The image has no ffmpeg: the renderer falls back to cv2/mp4v (612 frames in ~2 min, 18 MB for 60 s at 10 fps).
