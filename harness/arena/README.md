# Arena harness: closed-loop SCOT episodes in Arena-Rosnav

One episode = one container of `scot-arena:noetic` that starts Gazebo 11 on an Arena-Rosnav map, drives the robot `scot_disc` (disc,
radius 0.25 m, RGB-D camera at x 0.18 m / z 0.55 m) from the scene's start to its goal through scripted pedestrians and static clutter,
records a bag and computes the metrics. The data path is the same for every perception front end:

```
front end -> /frontend/tracks (frontend_msgs/ScotTrackArray) -> scot_to_tmpc.py adapter -> /planner/obstacles -> T-MPC -> safety_gate.py -> cmd_vel
depth -> scot_static/umap_extract non-ground / ground clouds -> static_points_filter.py -> costmap_2d -> DecompUtil half-spaces in T-MPC   (static channel)
```

The reference for every flag and output is the header of the script named below; this file says how the pieces fit together.
Building the image, the Arena workspace and the overlays: `harness/REPRODUCE.md`. The history of this harness is in git (the README up to
commit 866384e was a dated log of every change since 2026-11-06).

## Running

All host paths come from `harness/scot.env` (copy of `scot.env.example`); a missing value is fatal. Every run happens in a tmux window
with `cmd.txt` (exact command, tree shas, dirty state) and `run.log` in its run dir.

| What | Command (host) | Reference |
|---|---|---|
| one episode | `arena_launch.sh scot <run-id> <arena_scot_run.sh args>` | `arena_launch.sh`, `arena_scot_run.sh` |
| a queue of episodes | `run_queue_arena_par.sh <tag> <queue-file>` (`SLOTS`, `FORMAL=1`, `POST=queue`, `CLEAN_RUN=1`) | `run_queue_arena_par.sh` |
| the full-batch queue (387 scenes x arms, ablation rows) | `python3 study/make_queue.py [--arms gt,scot,dodt,fapp] [--ablation box\|norematch --tag T] > queue.txt` | section "Queue generator" |
| metrics later / again | `post_queue.sh --once <run-id>`; `FORCE=1` recomputes | `post_queue.sh`, `process_run.sh` |
| a command in the container | `arena_launch.sh job|xjob <run-id> <command>` | `arena_launch.sh` |
| mini batch (5 front ends, compared with the paper's values) | `batch/mini_batch.sh` | `REPRODUCE.md` section 7 |
| interactive debugging (GUI, RViz) | `../debug/scot_debug.sh` | `../debug/COMMANDS.md` |

A queue line is `<run-suffix> <arena_scot_run.sh args>`; the run id becomes `q-<tag>-<suffix>`. The run arguments of a scene of the
paper's set come from `study/make_scenes.py --args --cell <key>`, e.g.

```
gt-s3 --frontend gt --scene /scripts/scenes/fb/base-M2I10boxlowS1/study1_M2_I10box_low_S1_s3.yaml --map scot_m2_rackhall --floor-z 0.0 \
      --duration 29.95 --seed 3 --start-mode progress --vref 1.2 --lighting lit
```

Front ends (`--frontend`): `gt` (camera-limited ground truth, `src/mpc_nav/scripts/gt_frontend.py`), `dodt`, `dodtl` (DODT with its YOLO
module), `fapp` (`src/bf_baselines`), `scot` (SCOT) and `scot_norematch` (SCOT without re-match). The method comes from the SCOT tree (`SCOT_TREE`,
the commit of `harness/trees.lock`), whose packages (`umap` = front end, `scot_static` = static channel) are built into the one overlay
next to the framework's. The SCOT parameters are the launch defaults of `umap/launch/arena.launch` at that commit; the harness adds
only the arm's config yaml (and `crop_mode:=maskfill_letterbox` for `scot`), and a `--scot-arg K:=V` overrides one (ablation rows;
row 1 = `segfirst_tracker:=box`). `scot_config.txt` and `scot_params.yaml` (`roslaunch --dump-params`) record what the SCOT nodes got. `--inject` (only with `gt`) adds controlled position / velocity / dropout errors
(`perturb_tracks.py`). Removed flags (`--start-mode time`, pre-roll, the planner tuning flags) exit 2; `--export-level det` and
`--ref-path astar` are still accepted because old queue files carry them.

### Queue generator (`study/make_queue.py`)

`make_queue.py` writes the queue of the paper's full batch from `study/fb_cells.yaml` (cells, test seeds) through `make_scenes.py --args`, one line per
scene and arm: `<prefix>-<cell>-s<seed>-<arm>-<date> <scene args> --export-level det --ref-path astar --vref 1.2 --lighting lit <arm args> --no-process`.
Order: cells sorted by family and matrix cell, then the seeds round-robin over the cells (a partial batch stays balanced), per scene the arms in
`--arms` order. Arms: `gt` (`--frontend gt --rec-rgb`), `scot` (`--frontend scot`, no `--scot-arg` list: the SCOT parameters are the launch
defaults of the SCOT tree), `dodt`, `dodtl`, `fapp`. `--date` is the end of every run id (never reuse one). Ablation rows (SCOT only, id
`<prefix>-<cell>-s<seed>-<tag>-scot-<date>`): `--ablation box` = row 1 (`--scot-arg segfirst_tracker:=box --scot-arg segfirst_box_vel:=kf`, more
switches with `--scot-arg K:=V`), `--ablation norematch` = row 3 (`--frontend scot_norematch`, the arm without the re-match block). The first token is the run suffix:
`run_queue_arena_par.sh <tag> <queue-file>` turns it into the run id `q-<tag>-<suffix>`.
`pytest study/test_make_queue.py` checks the output against the 2026-11-30 full-batch queue (1548 lines), the DODT-L baseline queue and both
ablation queues, each with the old `--scot-arg` list removed.

### Per-episode extras (`extras/`, run by `process_run.sh`)

Beside the metrics (as soon as `csv/` is written; for a GT run after them), `process_run.sh` writes `<run-dir>/extras/` for full-batch runs: `coverage.json` (`fb_cov.py`: `cov_n`, `mov_n`, `fp_slots`,
`slot_msgs`, `vis_movers`; every run), and for GT-front-end runs `dancetrack.json` (`dancetrack_difficulty.py`: A2 adjacent IoU, A3 relative-position
switches, A4 occlusion) and `a1.json` (`a1_appearance.py`: A1, DINOv2 ViT-S/14 appearance similarity; needs the run recorded with `--rec-rgb`, the
appearance venv `APPFEAT_VENV` mounted at `/venvs`, and a GPU or CPU torch). The scripts are the omen ones (`scratch/fb/fb_cov.py`,
`dt_ws/.../dancetrack_difficulty.py`, `scratch/pl29/a1/a1_appearance.py`; A1 definition and provenance in the planning record
`2026-12-02-harness-review/a1_provenance.md`), with `image_difficulty.py` (from branch `dtmetrics`) next to `dancetrack_difficulty.py`. Switch: `EXTRAS=auto`
(default: on when the scene is under `scenes/fb`), `EXTRAS=1` (every run), `EXTRAS=0`; the container does not inherit host env, so write
`EXTRAS=1 bash /scripts/process_run.sh /runs/<id>` as the job command to force it. A run whose metrics already exist still gets its missing extras
(`FORCE=1` recomputes them). A failed step leaves its file missing and prints `WARNING: extras/<file> missing ... keep the bag`; extras need `raw.bag`
and `csv/`, so they come before `CLEAN_RUN=1` deletes the bag (the cleanup does not check the extras: check the warning first).
`pytest extras/test_extras.py` covers the shell wiring and `fb_cov.py`.

Parallel runs: several containers run side by side (`SLOTS=N`, own ROS / Gazebo masters per container). N-up is not equivalent to 1-up
(MPC solve time rises), so paper numbers run with `FORMAL=1` (1-up) and every run dir records `slots.txt`. `RENDER=gpu` renders the cameras
on the host GPU through X display `:1`; without it `arena_launch.sh` falls back to CPU rendering and says so in `render.txt`.

## What one episode does (`arena_scot_run.sh`)

1. Checks the scene: free start, goal and route on the known static map (`map_check.py`), and computes the reference path once with A* on
   that map plus the clutter footprints (`arena_astar_path.py`); no path is fatal.
2. Links the study worlds and the pedestrian skins into the Arena workspace and writes the run's Gazebo world (`arena_prepare.py`): the
   lighting copy of the map's world (`make_world_variant.py`) plus the scripted scene, static clutter and pedestrians at their pre-GO poses.
   Arena-Rosnav supplies assets only; its bring-up (task generator, pedsim, map server, move_base_flex) is not started.
3. Starts, in parallel: the ROS master, the SCOT nodes, gzserver with that world, the robot at the scene's start (`scot_world.launch`), the
   scene node, and (once the known static map and the path exist) the front end, the adapter, the planner and the static channel
   (`scot_arena.launch`, `frontends/frontend_<name>.launch`), the recorder and the GO gate (`arena_pre_go.py`: robot odometry, the scene
   in Gazebo, `/scot/perception_ok`, for SCOT its appearance node, the static costmap, the recorder's subscriptions).
4. GO: the trigger publishes the goal and the stored path; the scripted pedestrians start per sync group when the robot's route progress
   reaches the group's trigger point (`--start-mode progress`). The run ends `GOAL_SETTLE` s after the robot first reached the goal, or at
   `--duration`.
5. Closes the bag and computes the metrics (`process_run.sh` -> `arena_metrics.py`: one process, one pass over the bag), unless `--no-process`.

Every wait has a timeout; a timeout is fatal and names its reason (`EXIT_REASON=` in `events.txt`). A start-up failure before GO with
`scene spawn failed` or a ROS transport error is retried once by the queue (`retry_rule.sh`), never after GO.

Planner settings that the adapter mirrors (robot and obstacle radius, risk, slot count, integrator step, speed bound, largest pedestrian
speed) come from `planner_params.py`, which reads them from the planner's `settings.yaml` and solver model; `scot_arena.launch` has no
defaults for them. The one robot radius is `settings.yaml robot_radius`.

## Outputs

Run dir `<RUNS_DIR>/<run-id>/data/<scene_id>/arena/run_<seed>/` (scripts find runs by `data/*/*/run_*`):

| File | Contents |
|---|---|
| `raw.bag` | the recorded topics (front-end tracks, adapter output, planner status, GT agents, odometry, ...); deleted by `CLEAN_RUN=1` |
| `planning_metrics.json` | goal, path, clearance and collisions (per kind), message counts, MPC solve time, `valid`, `invalid_reasons`, `success` |
| `tracking_metrics.json` | MOTA / IDF1 / IDSW on the visible GT, `detection_rate_by_kind`, `latency_chain` per pedestrian |
| `encounter.json`, `scene_check.json`, `events.json` | encounter flag, scenario validation, GO time |
| `difficulty.json` | dynamic-scene difficulty; only with the run flag `--difficulty` (off by default) |
| `csv/` | `gt.csv`, `tracker.csv`, `camera.csv`, `detections.csv`, `mpc_status.csv`, `view_count.csv` (`src/scot_bench/README.md`) |
| `cmd.txt`, `run.log`, `events.txt`, `slots.txt`, `phase_times.json`, `roslaunch_*.log` | provenance, exit reason, timing, logs |

The metric definitions are in the docstring of `arena_metrics.py`. A metrics block that raises (tracking, latency, encounter,
difficulty) writes none of its keys and adds `metrics_error:<block>` to `invalid_reasons`; the run is then invalid and the other blocks
are still written. `harness/docker/check_runs.py` prints the verdict of a run (VALID or the reasons).

## Scenes

`scenes/fb` holds the 387 scenes (60 cells) of the paper's batch; `study/fb_cells.yaml` lists the cells and seeds and
`study/make_scenes.py` regenerates them (`--all` or `--cell`, `--check` against `scenes/fb/MANIFEST.md5`). Scene bytes depend on the numpy
major version, so the base cells (profile v1) are built with numpy 2 and the crowd cells (profile v2) inside the image (numpy 1); cells of the
other numpy are skipped with exit 3. A scene yaml gives the map, start and goal, the scripted agents (person or other kinds, skins, sync
groups with trigger points) and the static clutter; its coordinates are local, world = local + `arena.offset`.
`study_v1` and `pilot_v1` are the older sets the batch was built from (source records); `library_g1`, `lowobs_probe` and `i10_test` are
test fixtures of `src/scot_bench/tests`.

Maps and worlds: `worlds/scot_m1_corridor`, `scot_m2_rackhall`, `scot_m3_office`, `scot_m4_tjunction` (Gazebo world + occupancy map; the
static occluders are part of the world). Lighting presets (`--lighting`): `arena_default`, `dark`, `lit`, `lit_shadows`; each is a copy of
the world dir, the pinned Arena dirs are never edited.

## Other files

| Path | What |
|---|---|
| `frontends/` | one launch per front end (contract: publish `frontend_msgs/ScotTrackArray` on `/frontend/tracks`, accept `floor_z`) |
| `robots/scot_disc` | the robot: URDF and controller configuration (`scot_world.launch`) |
| `skins/` | pedestrian skins (`install_skins.sh`; meshes from `harness/fetch_assets.sh`, licences in `LICENSES_ASSETS.md`) |
| `analysis/` | `inj_check.py` (error-injection check), `radius_check.py`, `extract_depth.py` |
| `batch/` | the mini batch and its expected values |
| `build_ws.sh`, `fetch_ws.sh`, `arena_pinned.repos` | the Arena workspace (`REPRODUCE.md` section 4) |
| `build_overlay.sh`, `link_overlay.sh`, `overlay_stamp.sh` | the overlay (framework + SCOT packages) and its build stamp (`../build_overlays.sh`) |
