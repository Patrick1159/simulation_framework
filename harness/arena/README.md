# Arena-Rosnav (master, Arena 3.0) in Docker on omen

Feasibility setup of Arena-Rosnav as dynamic-obstacle benchmark for SCOT. Image `scot-arena:noetic` derives from `scot:noetic` (not modified). Since 2026-11-07 the master copies are in git: `simulation_framework/harness/arena/` (branch `scot-v2`; the laptop `SCOT_re/docker/arena/` holds symlinks into it plus smoke/evidence files that are not in git); on omen `~/SCOT/arena/docker` is a symlink to `~/SCOT/simulation_framework/harness/arena` (the snapshot tree; old dir: `docker.pre_git_20261107`), the catkin workspace in `~/SCOT/arena/ws/` (5.8 GB, bind-mounted at `/ws`). Evidence of the first smoke runs: `smoke/` (frames, rates, bag info). Runs: `~/SCOT/runs/arena-*-20261106*`.

## State (2026-11-06)
- arena-rosnav `master` @ `5de9d380d94e01963dc48f7a3f62c1b99c9c9556` (2025-07-14). Third-party repos pinned by `.repos` (exported in `ws/arena_pinned.repos`): arena-simulation-setup 55fb308, pedsim_ros f3bbae97, flatland 862fb2d5, crowdsim deb6dfb, move_base_flex 7bd11528, navigation 6172aaf0, jackal 85e16bd7, ford_msgs b01f3ff4 (bitbucket still alive), rosnav-rl d9004d3, mpc_local_planner 5b4e465.
- `catkin build`: 92 packages, 0 failed, 0 skipped, 2.5 min (24 cores).
- Smoke test works (hospital world + 10 pedsim actors + Jackal with RGB-D, headless under xvfb/llvmpipe). See "Smoke test results".

## Files
| File | Use |
|---|---|
| `Dockerfile.arena` | `FROM scot:noetic`; apt deps (install2.sh list + `rosdep install --simulate` result), poetry 1.8.5 venv `/opt/arena_venv` (main group only), `rosnav_rl` stub `.pth`, extra pip pkgs |
| `pyproject.arena.toml`, `poetry.lock` | upstream pyproject trimmed (see Skipped); lock is upstream's, re-locked with `--no-update` in the build (it is stale upstream too) |
| `upstream.repos`, `arena.repos` | upstream `.repos` and the filtered one used (13 repos instead of 25) |
| `arena_launch.sh host\|job\|xjob <run-id> <cmd>` | one tmux window per run in session `scot`, `cmd.txt` + `run.log` in `~/SCOT/runs/<run-id>/`; `job` = in container, `xjob` = in container under xvfb |
| `arena_status.sh <run-id>` | one-line status for Monitor loops |
| `fetch_ws.sh`, `apply_skips.sh`, `build_ws.sh` | in container: `vcs import`, CATKIN_IGNORE + rosdep list, `catkin build` |
| `jackal_rgbd.urdf` | RGB-D camera for Arena's Jackal (via `JACKAL_URDF_EXTRAS`) |
| `smoke.sh`, `smoke_probe.py`, `extract_frames.py`, `smoke_explore.sh` | smoke test, helpers, launch-and-dump exploration |
| `probe_rosnav_rl.sh`, `probe_tg.sh` | dependency probes used to find the `rosnav_rl` import chain (kept as record) |
| `scenarios/` | scenario JSON copies (see Pedestrians) |

## Build (all steps in tmux, session `scot`)
```bash
# 0. clone (host, no sudo): ~/SCOT/arena/ws/src/arena/arena-rosnav (layout of install2.sh: src/arena/arena-rosnav)
git -c http.proxy= -c https.proxy= clone https://github.com/Arena-Rosnav/arena-rosnav.git ~/SCOT/arena/ws/src/arena/arena-rosnav
cd ~/SCOT/arena/docker   # contains the files above (scp from laptop)
./arena_launch.sh host arena-build-20261106 "set -o pipefail; docker build -f Dockerfile.arena -t scot-arena:noetic . 2>&1 | tee build.log"
./arena_launch.sh job arena-fetch-20261106 "set -o pipefail; bash /scripts/fetch_ws.sh"   # vcs import arena.repos into ws/src (+ rosdep list)
./arena_launch.sh job arena-skips-20261106 "bash /scripts/apply_skips.sh"                  # CATKIN_IGNORE on unused parts
./arena_launch.sh job arena-catkin-20261106 "set -o pipefail; bash /scripts/build_ws.sh"
```
Always wrap commands in `set -o pipefail`, otherwise `EXIT=0` comes from `tee`. The build ran 4 times before it was right (see Pitfalls); on a clean machine it is one pass (image ~10 min, import ~5 min incl. the 1.6 GB rosnav-rl repo, catkin 2.5 min). Image size 17.3 GB (shares the 16.1 GB `scot:noetic` layers); `/` has ~15 GB free afterwards.

## Skipped (and why)
- All learned/DRL planners (all_in_one, applr, arena-ros, cadrl, cohan, crowdnav, dragon, lflh, rlca, sarl-star, trail), Unity (`ros_tcp_endpoint`), `unitree_ros`: not needed for Gazebo + pedsim + Jackal. `planners/mpc` (mpc_local_planner) is kept because `arena_bringup` depends on it; `planners/rosnav` is kept because `task_generator` imports `rosnav_rl.states.simulation` at start-up.
- `src/arena/utils/3rd-party-robot-packages` (tiago, youbot, cob4, ridgeback): `CATKIN_IGNORE`, unresolved rosdep keys (`pal_*`, `urdf_test`, `orocos_kdl`), not needed (Jackal comes from `extern/jackal`).
- `spencer_tracking_rviz_plugin` (pedsim): `CATKIN_IGNORE` as in Arena's own Dockerfile; headless.
- Poetry groups `planner` (torch 2.4.1 + DRL), `training` (path dependency outside the repo, breaks `poetry lock`), `social` (crowdsim sfm: `socialforce` pulls torch 1.13 + CUDA libs, +11 GB image). Only `main` is installed (+ matplotlib, pillow, sismic, ruamel.yaml, pyinstrument via pip). The `crowdsim` entity manager with `sfm:=pysocial` therefore does not work; `entity_manager:=pedsim` is what we use.
- `rosnav_rl` is NOT installed as a package: its `__init__` eagerly imports torch, stable-baselines3, dreamerv3 -> wandb -> gym. A `.pth` file registers an empty `rosnav_rl` package pointing at the source dir, so only `rosnav_rl.states.simulation` (dataclasses + rospy) is importable. Anything using Arena's DRL planner (`local_planner:=rosnav`) is out.

## Smoke test
```bash
cd ~/SCOT/arena/docker
./arena_launch.sh xjob arena-smoke-20261106 "set -o pipefail; bash /scripts/smoke.sh"
# variants: SCEN=<scenario.json> NOCAM=1 BAGLEN=15 MAP=<world> bash /scripts/smoke.sh
```
`smoke.sh` launches `roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=jackal local_planner:=teb map_file:=arena_hospital_small tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false` with `JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf`, waits for >= 10 pedsim agents, records a bag (rgb, depth, camera_info, tf, odom, pedsim agents, model_states, clock), measures rates, RTF, CPU, extracts frames. Under xvfb (`xvfb-run`, `docker run --init`) Gazebo renders with llvmpipe; the host GPU was not used (host display `:1` is gdm/patrick's desktop; not tried since RTF is usable).

### Smoke test results (run `arena-smoke-20261106`; run 2/3 for scenario variants)
| Item | Result |
|---|---|
| World | `arena_hospital_small` (Arena sim-setup), 177 static Gazebo models (beds, chairs, seated people, desks) |
| Actors | 10 pedsim agents (`Doctor_1,2 Nurse_1,2 Visitor_1,2 visitor6-9`), all appear in `/gazebo/model_states` (177 -> 187 models) as skinned, walking Gazebo actors (`actor1`), visible in RGB and depth |
| Robot | Jackal (Arena `jackal` model, MBF + TEB local planner); drives autonomously from scenario start to goal. Arena's Jackal has only 2D laser/IMU/GPS and flea3/bumblebee RGB accessories, **no depth camera**; I added `jackal_rgbd.urdf` (libgazebo_ros_openni_kinect, 640x480, 15 Hz, hfov 69 deg, 0.1-10 m, at x=0.18 z=0.40 on `base_link`, frame `rgbd_camera_optical_frame`) |
| RGB | `/jackal/rgbd/rgb/image_raw` sensor_msgs/Image 8-bit RGB 640x480 (encoding string not checked; `extract_frames.py` converts with `bgr8`), 14.8 Hz (sim time), `/jackal/rgbd/rgb/camera_info` |
| Depth | `/jackal/rgbd/depth/image_raw` sensor_msgs/Image **32FC1 metres**, 14.8 Hz, `/jackal/rgbd/depth/camera_info`, also `/jackal/rgbd/depth/points` (PointCloud2) |
| Pedestrian GT | `/pedsim_simulator/simulated_agents` pedsim_msgs/AgentStates, ~50-60 Hz (sim time): `id` (string, = scenario `name`), `type`, `social_state`, `pose`, `twist`, `acceleration`, `destination`, `forces` (incl. `vmax`, force factors). Also `/gazebo/model_states` (gazebo_msgs/ModelStates, ~1000 Hz, contains jackal + all actors by name) |
| Other | `/jackal/odom` nav_msgs/Odometry 50 Hz, `/tf` ~100 Hz, `/clock`, `/jackal/cmd_vel` |
| RTF | Gazebo `performance_metrics` real_time_factor 0.28-0.94 (median ~0.6); clock vs wall over the window 0.58 (run 2) / ~0.4 (run 1, includes 3 image-rate probes and bag of 1.1 GB) |
| Load | gzserver ~340-370 % CPU (24 hardware threads, other jobs may have been present), `mbf_costmap_nav` 110-190 %, task_generator 30 %, RES gzserver 2.1 GB; GPU idle (llvmpipe; the 21-24 % / 429 MiB on `nvidia-smi` belong to other processes) |
| Bag | 20 s, 1.1 GB uncompressed with 640x480 images (`bag/smoke.bag` in the run dir, not copied) |
| Frames | `smoke/hospital_small_default/rgb_{0,1,2}.png`, `depth_{0,1,2}_preview.png` (jet, 0-10 m), `depth_{0,1,2}_mm.png` (16-bit mm). Frames were selected where >= 1 pedestrian is inside the camera FOV by ground truth; checked by eye: pedestrians visible in all 6 images (frame 0: 1 pedestrian, 1: 3, 2: 2) |
| Rosnode check | 22 nodes up, no dead nodes after the fix of the pedsim crash (see Pitfalls) |

### Pedestrians: scripting and reactivity
- Scenario JSON (`arena-simulation-setup/worlds/<world>/scenarios/<name>.json`): `robots: [{start:[x,y,yaw], goal:[x,y,yaw]}]`, `obstacles.static/interactive/dynamic: [...]`. Each dynamic entry: `name`, `pos:[x,y,yaw]`, `model` (e.g. `actor1`, `actor2`), `waypoints:[[x,y,r],...]`, `waypoint_mode` (0 = loop, 1 = random order), and optional per-pedestrian pedsim keys read from the entry (`vmax`, `start_up_mode`, `wait_time`, `force_factor_desired|obstacle|social|robot`, chatting/talking probabilities, ...; defaults in `arena_bringup/configs/pedsim.yaml`). `hospital_small/default.json` has exactly the 10 pedestrians above.
- Selecting a scenario: `arena_bringup/configs/task_generator.yaml` (`SCENARIO: file:`) is watched by `task_generator_filewatcher` and pushed into dynamic_reconfigure; `smoke.sh` patches it with `SCEN=` and restores it on exit (the repo stays clean, `git status` empty). Random mode instead uses `RANDOM: dynamic: min/max/models` in the same yaml (default 20 `actor1`), and a Parametrized XML mode exists.
- Non-reactive to the robot: the robot repulsion in pedsim is `force_factor_robot * robotForce()`. Measured from `AgentState.forces.robot_ffactor`: in the default scenario it is already 0.0 for all 10 agents (pedestrians ignore the robot; `scenarios/hospital_small_reactive5.json` sets 5.0 and the field reads 5.0, so the JSON key is honoured). Ped-ped social force (factor 5) and wall/obstacle force (factor 1) stay active; `vmax` is drawn per run (0.3 or 0.6 m/s seen) unless set in the JSON. Not tested: a fully open-loop trajectory (Gazebo actor `<script>`), and whether the robot's footprint collides with actors (Gazebo actors have no collision shape unless the actor plugin adds one).

## Pitfalls hit (in order)
| Symptom | Cause | Fix |
|---|---|---|
| `EXIT=0` after a failed `docker build` | `bash -c "docker build \| tee"` without pipefail | `set -o pipefail;` in every command |
| `poetry install`: `Path /planners/rosnav for rosnav_rl does not exist`, lock stale | `training` group path dependency, upstream lock out of date | trimmed `pyproject.arena.toml`, `poetry lock --no-update` in the build |
| image +11 GB (27 GB) | `social` group: socialforce -> torch 1.13 + CUDA | drop group; deleted the image |
| rosdep: `crowdsim: Cannot locate crowdnav_msgs`, tiago/youbot keys | stale package.xml keys, 3rd-party robots | ignore (catkin does not need it), `CATKIN_IGNORE` robots |
| `task_generator` dies: `No module named rosnav_rl` / `matplotlib` / `PIL` | venv has no system site-packages; rosnav_rl is a path dependency | clone `planners/rosnav`, `.pth` stub, `include-system-site-packages = true`, pip extras |
| `import cv_bridge` -> `SystemError: initialization of cv_bridge_boost` in the venv | venv lacks system `cv2` | `include-system-site-packages = true` (numpy version was not the cause) |
| `rosnav_rl` real import needs wandb/gym/torch, wandb breaks on `pyOpenSSL` | DRL stack | stub package instead (see Skipped) |
| `pedsim_simulator` dies with `free(): invalid pointer` (exit -6) as soon as `task_generator` calls `spawn_obstacles`, REQUIRED node -> everything shuts down | pedsim_ros f3bbae97 crashes when built with `-DCMAKE_BUILD_TYPE=Release` (I had set it); upstream builds with no build type | `build_ws.sh` leaves `CMAKE_BUILD_TYPE` unset (`BUILD_TYPE=` env to change); root cause in pedsim not analysed (undefined behaviour exposed by -O3) |
| `Updating ModelState: model [Doctor_1] does not exist` at start | pedsim publishes before actors are spawned | harmless, resolves within seconds |
| `Characters replaced when decoding message pedsim_msgs/AgentStates ... 0xff` | an uninitialised string field in `AgentState` | harmless for numeric use; use `rospy` anon decoding or ignore |
| `torch` wheel download `ECONNRESET` in `docker build` | network | retry (loop in Dockerfile for torch; later removed with the stub) |
| bare `ssh ... git clone` of the 1.6 GB rosnav-rl hit the tool timeout | repo size | run clones in tmux |
| `bc: command not found` in smoke.sh | not in image | python for the RTF arithmetic |

## Next step: plugging in SCOT
- Perception: subscribe U-depth to `/jackal/rgbd/depth/image_raw` (32FC1 metres, frame `rgbd_camera_optical_frame`, `camera_info` on `/jackal/rgbd/depth/camera_info`); the RGB-D is a Gazebo openni_kinect, no noise model, fx from hfov 69 deg (mind that D435 depth hfov is 87 deg; adjust `jackal_rgbd.urdf` `horizontal_fov` and noise to match the real camera). Ground truth for evaluation: `/pedsim_simulator/simulated_agents` (world frame).
- Harness: simplest path (benchmark survey recommendation): use Arena only as world + pedestrian-scenario provider. Run `start_arena.launch` with `local_planner:=teb` (default, MBF) as is, take the world, scenario JSON and pedsim, and let our planner publish `/jackal/cmd_vel` (Arena's `cmd_vel_relay` forwards `/jackal/cmd_vel` to the velocity controller; stop `jackal/mbf_cmd_vel_relay` / the MBF local planner or goal publisher so they do not compete). T-MPC is not an MBF plugin, so wrapping it as a `mbf_costmap_core::CostmapController` is the alternative to get Arena's evaluation metrics.
- Our `pedsim_original` has the same package names as Arena's `pedsim_ros` fork: keep them in separate workspaces/containers (this image has only Arena's).

## SCOT v2 closed loop in Arena (2026-11-06)
Detection (U-depth, `umap_extract`) -> `scot_tracker` -> `scot_to_tmpc` -> `safety_gate` -> T-MPC (tmpc solver) on Arena's `map_empty` world with the Arena Jackal + RGB-D (87 deg hfov, see `jackal_rgbd.urdf`), scripted mirrored crossing pair (A continue, B turn back, lateral offset 0.6 m, scot_bench scenario format).

### Layout
| Item | Where |
|---|---|
| Overlay workspace | `~/SCOT/arena/scot_overlay_ws` (mounted `/scot_ws`, `catkin config --extend /ws/devel`). Since 2026-11-06 `src/*` are SYMLINKS into the git tree `~/SCOT/simulation_framework` (`link_overlay.sh`; umap -> `src/DOA/src/umap`), the tree is mounted at its host path in the container (`-v $SF:$SF`, ro for `scot` runs, rw for job/xjob) so symlinks and `SYSTEM_CONFIG_PATH(__FILE__)` resolve. The old rsync copies are in `src_copies_20261106/` (delete after agreement). Packages: umap, mpc_nav, mpc_planner family, guidance_planner, ros_tools, roadmap(+msgs), decomp_util, asr_rapidxml, catkin_simple, scot_bench; NOT pedestrian_simulator / pedsim_original. Solver (git-ignored, generated): `WS=$SF BUILD=0 bash /scripts/select_planner.sh tmpc` in a `job` container, THEN `catkin clean -y && bash /scripts/build_overlay.sh` (1 min; writes `BUILT_FROM.txt` = sf/doa sha, dirty lines, planner). `arena_launch.sh` records sf/doa sha, tree status and `BUILT_FROM.txt` in `cmd.txt` and writes `STALE_OVERLAY` / `WORKTREE_DIRTY` marker files into the run dir if the overlay was not built from the tree as it is now. Update flow: `docker/scot_snap.sh -m ...` (laptop) -> regenerate solver if solver code changed (the generator also rewrites the tracked `mpc_planner_modules/package.xml`: keep the laptop copy equal to the tmpc output, `<depend>guidance_planner</depend>`, so the tree stays clean) -> rebuild overlay |
| Harness | `arena_scot_run.sh` (in container) via `arena_launch.sh scot <run-id> --scene ... --duration ... --record-debug` |
| Nodes/scripts | `scot_arena.launch` (SCOT stack), `arena_scene_node.py` (spawn crossers + boxes, publish scripted GT), `arena_trigger.py` (goal + go), `arena_ref_path.py`, `arena_wait.py`, `arena_metrics.py` |
| Config | `arena_perception.yaml`, `arena_scot_tracker.yaml` (camera: fx 337.2, px/py 320.5/240.5, `jackal/rgbd_camera_optical_frame`, FOV half angle 43.5) |
| Scenes | `scenes/arena_cross_off0.6_v<V>_{A,B}.yaml` from `make_scenes.py --vref V --t-lag L` (pilot set: V=1.2, L=0.75 s measured, y0=-10, pedestrians 1.2 m/s, `t_cross = t_lag + (|y0| - d_pre)/vref`, d_pre 2.5 m). The older `arena_cross_off0.6_{A,B}` (y0 -6) and the retired `..._slow_{A,B}` sets are kept, do not use. Local frame, `arena.offset` [15,12] maps to world |

### How it works / facts verified on Arena
- Frames: `/jackal/odom` has `frame_id=/jackal/odom`, child `/jackal/base_link`; TF `map -> odom` and `map -> jackal/odom` are identity (world = map = odom coordinates, odom pose is GT, no noise). Camera optical frame is `jackal/rgbd_camera_optical_frame`; `jackal/rgbd_camera_link` has x forward.
- Depth is only published while subscribed (also `camera_info`); `umap` reads `camera/px,py` (the `cx,cy` keys of simulation.yaml are ignored by the code).
- Arena's MBF drives the robot to the scenario goal as soon as the task generator publishes it. The harness gives Arena a DUMMY goal off the route (reaching the goal makes the task generator reset the world), and kills `/jackal/move_base_flex`, `/jackal/mbf_cmd_vel_relay`, `/jackal/move_base_legacy_relay` after start-up (`rostopic info /jackal/cmd_vel`: no publisher left). T-MPC output goes through `safety_gate` to `/jackal/cmd_vel`.
- `AgentState.id` is a STRING = Gazebo actor model name; `PedsimGazeboActorPlugin` moves the actor whose name equals the id (queue size 1, only its own id is read). The scripted crossers are Gazebo actors `ped<id>` (Arena `actor1` skin for both, collision plugin dropped) spawned by `arena_scene_node.py`, NOT pedsim agents; the node publishes them on `/pedsim_simulator/simulated_agents` (ids cannot clash with pedsim's). The commanded GT is that topic; `scot_bench.ros_mapping.agent_id_to_int` maps `ped101 -> 101` (any other name -> stable id >= 1000000).
- Scenario selection: `task_generator.yaml` is NOT edited. The harness waits for `/task_generator_server`, kills `/task_generator_filewatcher` (its start-up push of the yaml would override us) and sets `SCENARIO_file` with `dynparam` BEFORE the first reset (~10 s sim later), then checks the robot is at the scenario start (abort otherwise). Reason: any config change after the first reset makes the task generator respawn the default scenario's obstacles (and reset the robot). Parallel runs are safe (no shared file edit); the per-run scenario json in `worlds/map_empty/scenarios/` is deleted at exit.
- Arena resets the world every 60 s (`timeout` of the task generator, default 60 s) and when the robot is within 1.5 m of the Arena goal: the harness passes `timeout:=-1` and a DUMMY goal inside the map wall (0.2, 0.2) so MBF finds no plan even in the seconds before it is killed (MBF is killed as soon as it appears).
- T-MPC (contouring) starts driving as soon as it has a reference path and obstacles, with no goal: `arena_trigger.py` publishes goal, reference path and the pedestrian clock (`/scot_arena/go`) at one sim time.
- Python: the image's `/usr/bin/python3` has no scipy; use `/opt/arena_venv/bin/python3` (numpy, scipy, rospy, rosbag). rospy logs go to stderr, block-buffered when redirected: `PYTHONUNBUFFERED=1` (the harness greps those logs). `tf2_ros.Buffer` needs a master even offline: the harness starts a throw-away roscore for the metrics step.
- Reference velocity (2026-11-06): `settings.yaml weights.reference_velocity` = 1.2 (pilot value; was 0.3); the tmpc solver's state bound v <= 2.0 (was 1.0, `ContouringSecondOrderUnicycleModel`). Per run: `arena_scot_run.sh --vref V` sets the private ROS param `/mpc_planner/reference_velocity`, which `ros1_jackalsimulator.cpp` writes into `CONFIG["weights"]["reference_velocity"]` right after `Configuration::initialize` (all readers, mpc_base weights, guidance_constraints, contouring, see it; the dynamic_reconfigure first callback copies CONFIG, so it is not overwritten). Without `--vref` the yaml value is used. `vref.txt` in the run dir, `reference_velocity` + `reference_velocity_source` in `planning_metrics.json`; scene timing needs the matching `make_scenes.py --vref`. Measured start-up lag t_lag = 0.74 s, cruise speed 1.19 m/s at vref 1.2. Speed bursts to ~2.0 m/s occur when the pedestrians first enter the planner (evasive acceleration against the new 2.0 bound).
- T-MPC `objectiveReached` is `x > 25` (reset); its timeout timer resets the solver every 60 s of wall time.

### Run (omen, tmux session `scot`)
```bash
cd ~/SCOT/arena/docker
./arena_launch.sh scot arena-scot-<YYYYMMDD>-<tag> --scene /scripts/scenes/arena_cross_off0.6_v1.2_A.yaml \
   --method scot_v2 --export-level 0a --duration 30 --seed 1 --vref 1.2 [--record-debug] [--sigma-a 0.15]
# output: ~/SCOT/runs/<run-id>/data/<scene_id>/scot_v2/run_<seed>/  (raw.bag, planning_metrics.json, tracking_metrics.json, scene_check.json, csv/)
python3 ~/SCOT/docker/check_runs.py ~/SCOT/runs/<run-id>/data      # verdict table (reads `valid`)
```
`--duration` is SIM seconds after GO; the run ends early when the robot has stayed within 0.5 m of the goal for 3 s. One run takes ~2.5 min wall (RTF ~1, Gazebo under xvfb/llvmpipe), 38-110 MB bag (debug: compressed RGB + compressedDepth + planner markers). `arena_launch.sh scot` runs one container per run; Arena instances do not share a ROS master, so `run_queue_par.sh`-style parallel launching works (CPU contention changes RTF; not measured here).
`planning_metrics.json` `valid` = robot moved > 0.5 m AND /scot/tracks non-empty AND planner obstacles non-empty; `evidence/` holds the metrics of the acceptance runs.

`python3 ~/SCOT/arena/docker/vref_table.py <run_dir>...` prints the acceptance line per run (valid, cruise/fit speed, goal, labeler events, tracking, clearance, solve time). tmux window names containing a dot (`...v1.2-A1`) cannot be targeted by name (`tmux kill-window -t scot:<name>` fails): use the window id (`@NNN`, printed by `arena_launch.sh`).

## Perception interfaces update (2026-11-07, Part B of `.planning/2026-11-06-n1-impl/spec_perception.md`)
- Tentative tracks are exported (`STATUS_TENTATIVE`, existence r); `scot_to_tmpc` has no existence gate (param `r_min_planner` removed). The planner weighs every mode by p_h = w_h r (eps_h = eps / (M_kept p_h)); r <= eps is not avoided, chi = -2 ln eps_h goes to 0 continuously there. The mover gate stays, so a track is only exported once the GLRT mover test fired (>= glrt_min_span 0.5 s of detections + t_on 0.3 s, i.e. ~0.8 s after the first detection at the earliest); non-movers never reach the adapter (also: a pedestrian who stops is dropped from the export after n_off = 10 frames).
- Slot budget: the adapter keeps the most urgent tracks if their pseudo-obstacles exceed `max_obstacles` (`scot_bridge.select_by_risk`), reports the dropped track count on `/scot/export_dropped` (recorded). `risk`, `max_obstacles`, `v_max` are read by `arena_scot_run.sh` from the checked-out planner config (`settings.yaml`, `solver_model.py`) and written to `adapter_settings.txt`.
- v_max: T-MPC state bound v <= 1.5 (was 2.0); needs a solver regeneration.
- Appearance worker runs in the Arena container (py3.9 `$SCOT_PERCEPTION_PY`, torch + CLIP are already in `scot-arena:noetic`; `arena_launch.sh` now mounts `~/.cache/clip`). `--no-appearance` disables it. Latched `/scot/appearance_ready` (False while loading, True after warm-up of every batch size 1..8); `arena_wait.py --ready --appearance` is the gate before GO (fatal after 180 s), wall times in `perception_ready.txt`.
- Goal rule: success = min distance to goal <= 0.6 m at any time; the run ends 1 s (sim) after the first entry (`arena_wait.py DURATION GX GY TOL SETTLE`). `planning_metrics.json`: `min_goal_distance_m`, `t_goal_reached_s`, `t_after_goal_s` (+ kept `final_goal_distance_m`, `time_to_goal_s`).
- `tracking_metrics.json`: `mot_all_published` / `mot_confirmed_only` (+ predictive), `latency_chain` per GT pedestrian (first visible frame -> detection -> published track -> confirmed -> planner obstacle). Appearance and export counters in `planning_metrics.json` (`appearance_*`, `export_dropped_*`, `scot_track_rows_tentative`).
- Slot selection (Part C addendum, 2026-11-07): `arena_scot_run.sh --selection topk_nearest|risk` (default `topk_nearest`) sets the adapter param `~selection` (rule used only when the tracks need more than `max_obstacles` pseudo-obstacles; `scot_bridge.select_tracks`; `risk` = p_h x uniform-reach-disc overlap fraction, documented in the block comment there). Recorded in `selection.txt`, `adapter_settings.txt`, `planning_metrics.json` (`selection`, `export_dropped_msgs`, `export_dropped_total_msgs`). First validation round (6 runs, `arena-scot-20261107-r{1,2}-*`): selection never acted (<= 7 pseudo-obstacles), so the two rules are not distinguishable in these scenes. `scot/reproc_metrics.sh` recomputes the metrics of old run dirs in a copy.

## Measurement covariance, image-border truncation, sensing range (2026-11-07, `.planning/2026-11-06-n1-impl/spec_measurement.md`)
Implementation details of the tracker; none of this is a contribution claim.
- Centroid covariance (`cv_filter.h::measurementCovariance`): in camera axes lateral = (z sigma_px/fx)^2 + sigma_body^2 + w^2/12, depth = (depth_quad z^2)^2 + sigma_body^2 + t^2/12 (w, t = width / thickness of THIS detection; the w^2/12 term is the variance of a point uniform over the object's extent, because the centroid of the visible surface can sit anywhere in the object). Before, every object got a pedestrian-sized isotropic 0.10 m, so a static 1.2 m box whose visible centroid drifted 0.6 m in 2.7 s was declared a 0.4 m/s mover (r1-A1 ghost). The mover test (GLRT) uses the same per-sample R as the filter.
- Image-border truncation: a detection whose 2D box touches the left/right image border (`trunc_margin_px` 3) gets lateral sigma `noise/sigma_trunc` (1.0 m), still updates the position, is left out of the GLRT window (the mover flag keeps its state on such frames) and cannot shrink the low-pass width. Top/bottom contact is counted only. The node pairs `/umap/2D_bounding_boxes` and `/umap/3D_bounding_boxes` by stamp and index (umap drops the same boxes from both lists); a stamp without 2D boxes or with different lists is an ERROR log + counter, summary at node shutdown (`roslaunch_scot.log`: "frames N (no 2D boxes, 2D/3D mismatch) ... truncated").
- Sensing range = AXIAL depth z (distance along the optical axis), as the depth camera clips and as umap `max_dist` limits (before: Euclidean range in the tracker FOV / P_D table / labeler). A point at z 6.9 m, bearing 40 deg (Euclidean 9 m) is in range. `scot_tracker.yaml`: `fov_min_depth`, `fov_max_depth` (old `fov_*_range` read as aliases), `pd_table/range` is axial depth; scene yaml `camera.min_depth/max_depth` (old `min_range/max_range` read, both written); scot_bench labeler, calibrate (P_D bins, clutter area `tan(fov/2)(z_max^2-z_min^2)`), `arena_metrics.py` (pose of the optical frame from `camera_optical.csv`, base_link pose only as fallback) and the analysis scripts use it.
- The detector cuts the depth of the FRONT face at `max_dist` but a track state is the centroid, up to ~half a thickness further: the state-space range test is `fov_max_depth + fov_centroid_margin` (0.3 m). Without the margin a detection at the sensor limit was outside the tracker's own FOV (P_D 0), and with the wider covariance its hit then lost against 'miss + birth' so a box was split into duplicate tracks (found in the offline replay, it delayed the first mover flag of a pedestrian by 2.5 s).
- Bags now always record `/umap/2D_bounding_boxes`; `bag_to_csv.py` writes `u_min,u_max,v_min,v_max,img_w,img_h,box_from_2d` into `detections.csv` (2D boxes if present, else reconstructed from the 3D box, `ros_mapping.box_px_from_3d`).
- Offline replay (laptop, g++ + Eigen): `code/DOA/src/umap/test/track_replay.cpp` runs the real `TrackStore` on `csv/detections.csv`; `analysis/replay_report.py` builds the ghost-mover / mover-latency table (models legacy | extent | full). Depth-image occlusion P_D and appearance are not replayed.

## Maps, worlds, lighting (2026-11-07, task B of `reviews/arena_eval_alignment.md`)
Evidence: `results/arena_worlds/` (laptop; `summary.md`, `montage_rgb.png`, `worlds_list.md`, one dir per `<map>__<lighting>` with `probe.json`, `rgb_peds.png`, `depth.png`). Runs: `worldprobe-20261107-*` and `arena-scot-20261107-w-*` on omen (`~/SCOT/runs/`).

### CLI (`arena_scot_run.sh`, via `arena_launch.sh scot <run-id> ...`)
| flag | meaning |
|---|---|
| `--map NAME` | Arena map = `worlds/<map>/map/map.yaml` (task generator, `map_check.py`, scenarios dir). Default: scene yaml `arena.map`, else `arena.world`, else `map_empty` |
| `--world NAME\|PATH` | Gazebo world: Arena world name, an Arena-style world dir, or a `.world` file. Default = the map name. Map and world are not cross-checked except by the free-space check and the depth/map alignment probe |
| `--lighting P` | `arena_default` (default: world as shipped), `dark`, `lit`, `lit_shadows`, `lit_bright` (see below). Non-default lighting appends `__<P>` to the scene-id directory of the run |
| `--scenario-json PATH` | hook for per-seed scene sampling: an Arena scenario JSON (world frame) used instead of the minimal generated one. Its `robots[0].start` overrides the scene yaml start (spawn, reference path, map check); the goal and the scripted pedestrians still come from the scene yaml. The JSON is also copied to `scenario_json_in.json` |
| `--robot-radius R`, `--no-map-check` | disc radius used by the pre-launch free-space check (default 0.3 = Jackal; the place to swap for the disc robot), skip the check |

Recorded per run: `world_info.json` (map, world arg, world file, variant, lighting, ambient/shadows of source and used world, md5s), `map_world_lighting.txt`, `map_check.json` (start/goal/route/crossers clearance in the map, fatal if the robot disc does not fit), `rtf.json` (sim s / wall s between GO and the end of the wait), `map_traj_clearance.json` (clearance of the recorded odom path to the map's non-free cells; the Arena run metrics only know our boxes and pedestrians), and in `planning_metrics.json` the keys `map`, `world_file`, `lighting`, `world_info`, `rtf`, `map_check`, `map_traj_clearance`.

### Files (this task)
| file | use |
|---|---|
| `scot/make_world_variant.py` | lighting presets as COPIED world dirs `worlds/scot_<world>__<preset>/` (relative symlinks for meshes and `models`; the pinned originals are never edited; atomic + idempotent, safe for parallel runs); prints a json line; fixes arena_rooms1's dangling `models/models` link |
| `scot/map_check.py` | occupancy-map helpers: `check` (scene start/goal/route/crossers/occluders), `survey` (straight free runs), `route`, `bagtraj` (recorded path vs map) |
| `scot/make_map_scenes.py` | the hand-picked crossing route per map (`ROUTES`) -> `scot/scenes/arena_cross_<map>_v1.2_{A,B}.yaml` |
| `arena_world_probe.sh`, `scot/arena_world_probe.py` | no-SCOT bring-up of one map/world/lighting: RTF in 4 camera-subscription phases, RGB frame + two test pedestrians (crop luma), depth vs map ray-cast over 8 views |
| `scot/summarize_probes.py` | table + montage of the probes; `scot/run_queue_cmds.sh` sequential queue (one tmux window per run) |

### Lighting presets (all are copies; measured 2026-11-07, probe, 1-up except that another agent's container sometimes ran next to it)
`dark` = ambient 0 + shadows off, sun kept. `arena_default` = world as shipped (map_empty: ambient 0, no shadows, `model://sun`; hospital: 0.4 + shadows; corridor and rooms1: 0.8, no shadows). `lit` = ambient 0.4 + directional sun 0.8 + shadows OFF (**chosen standard**). `lit_shadows` = same with shadows. `lit_bright` = ambient 0.7.
The Arena actor skin is dark; with ambient 0 the pedestrians are black silhouettes (crop luma 17-19 of 255, map_empty shipped), with `lit` shirt and trousers are readable (38-40). Crop luma = mean luma of the depth-foreground pixels in the GT box of two test pedestrians at 2.5 m and 4.5 m.
Render cost: RTF stays 0.998 in all four camera phases (idle / depth / rgb / both) for every world and preset (probe without the SCOT stack). The cost shows up in the RGB rate: hospital with shadows (shipped, or `lit_shadows`) delivers 11.8-12.5 Hz against the nominal 15 Hz, without shadows 15.0 Hz; all other worlds 15.0 Hz. Hence shadows off. Closed loop (full stack): RTF 0.92-0.94 in every map and preset (table below), i.e. the world does not change it.

### Standard maps (one hand-picked route each; world coordinates; vref 1.2, export 0a, `lit`, one run each, seed 1 = bring-up, not results)
| map (world frame) | route (start -> goal), crossing centre | crossing pedestrians | free-space suitability for the crossing primitive | clutter | run (`runs_summary.md`) |
|---|---|---|---|---|---|
| `map_empty` (x 0.5-30.8, y 0.5-23.5) | (14,2) -> (14,18), centre (15,12), 5 boxes | 1.2 m/s, start 8.4 m from the centre | open 30 x 23 m box: fits (free half-width 14 m) | none besides our boxes | VALID, goal, path 16.1 m, MPC success 0.99, solve 45 ms, RTF 0.92, no collision |
| `arena_hospital_small` (map -25..25) | (-5.75,-4.5) -> (-5.75,10), centre (-4.75,5.5), 1 box | 1.2 m/s, 8.4 m | poor: the central hall is a furniture maze (blocks x -10..-6.5 and x -4..3); the route is a 1.6 m wide channel (clearance 0.7) and the crossing line y 5.2/5.8 sits in a 1.2-1.9 m band (pedestrian clearance 0.3 m, marginal) | high: seated people (static models), benches, bins, curved desk; furniture appears as `unknown` in the map | VALID, goal, 14.8 m, MPC success 0.66 (0.62 with the shipped shadows), solve 35 ms, RTF 0.94, no collision (min map clearance 0.30 = robot radius) |
| `arena_corridor` (x -16.3..13.3, y -2.1..2.3: 29.6 x 4.4 m) | (-11,1.1) -> (0,1.1) along +x, centre (-6,0.1) | 0.55 m/s only (run-up 5 m, start 1.56 m from the centre) | does NOT fit: the primitive starts the pedestrians `speed * t_cross` from the centre, so a 4.4 m wide corridor allows a 5 m run-up only with slow pedestrians | none, plain walls | VALID (moved) but 1 pedestrian collision (clearance -0.01) and the robot swerved to 0.1 m from the wall (57 % of the path closer than 0.3 m); MPC success 0.79, RTF 0.94 |
| `arena_rooms1` (two 16 x 16 m rooms, 8 m x 31 m corridor between) | (-1,12) -> (-1,28), centre (0,22) in the top room | 1.05 m/s (room half-width 7.5 m) | fits in a room (not in the corridor, 8 m wide) | low: bare rooms, 5 of our boxes | VALID, goal, 16.1 m, MPC success 0.99, solve 45 ms, RTF 0.92, no collision (min map clearance 3.0) |

Facts checked on all four maps (probe, 8 views, depth image centre rows against a ray cast in the occupancy map): world frame = map frame (no offset, also for maps with origin -20/-25/-65), median abs depth error 0.05-0.08 m, 86-100 % of columns within 0.3 m. The robot spawns at the scenario start on all maps (deviation < 0.01 m), odom is the Gazebo ground truth, `map -> odom` identity. None of the four world files contains an actor, pedsim agents appear only through the scenario json (we pass none): nothing to disable. No teleport or world reset seen (`timeout:=-1`). Per-map scene yamls: `make_map_scenes.py` (local frame, `arena.offset` = crossing centre in the world, `arena.map`, `arena.dummy_goal` = a free cell >= 8 m from the route; MBF is killed, the robot did not move before the start check).
Other worlds in the checkout (36, with sizes, free-space bbox, ambient/shadows): `results/arena_worlds/worlds_list.md`. `evaluation_floor` (20 x 13 m free, furniture) is too small for a 10 m run-up; `arena_hospital_large`, `arena_hawker_centre`, `arena_nus_com*` not tried.

### Pitfalls found
| Symptom | Cause | Fix |
|---|---|---|
| arena_rooms1: all frames black / uniform, depth empty, nothing to compare with the map | the shipped `worlds/arena_rooms1/models/models -> ../../gazebo_models` is a dangling link (resolves to `worlds/gazebo_models`); `gazebo.launch` sets `GAZEBO_MODEL_PATH=<world_file>/models` only, so `model://arena_rooms1` is not found and Gazebo renders an empty world | `make_world_variant.py` always makes a copy for this world with `models` -> `simulation-setup/gazebo_models` |
| hospital: seated patients and waiting-room people are in the world | static models in `arena_hospital_small.world`, not pedsim agents | distractors for the person detector and CLIP; not removed |
| T-MPC drives into walls of narrow maps | `linearized_constraints.add_halfspaces: 0`, the planner has no static map; only the straight reference path is free by construction (`map_check.py`) | corridor run: swerve to 0.1 m from the wall; keep routes wide or give the planner static constraints |
| `valid` is true although a pedestrian was hit | `valid` = moved + tracks + planner obstacles | read `collision_events_ped` and `map_traj_clearance.json` |
| `min_clearance_static_m` says 5.8 m in the hospital | the run metrics only know our spawned boxes | `map_traj_clearance.json` (map non-free incl. unknown) |
| world sim time starts at hundreds/thousands of s | `<state><sim_time>` blocks in the shipped worlds | harmless, all clocks are relative |

### Robot model: where it is selected (for the later swap to the disc robot)
- Arena side: `model:=jackal` and `JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf` in `arena_scot_run.sh` and `arena_world_probe.sh` (RGB-D sensor extras to the Jackal URDF; controller limits in `simulation-setup/entities/robots/jackal/control.yaml`).
- Names tied to `jackal`: topics `/jackal/odom`, `/jackal/cmd_vel`, `/jackal/rgbd/...` (`scot_arena.launch`, `arena_scot_tracker.yaml`, `arena_wait.py`, `arena_metrics.py`, the bag topic list in `arena_scot_run.sh`), the camera frame `jackal/rgbd_camera_optical_frame` (`arena_perception.yaml`, `arena_metrics.py --camera-frame`, `arena_world_probe.py`), the MBF node names killed in `arena_scot_run.sh`.
- SCOT side: planner footprint `robot_radius` 0.18 / `robot:` block in `mpc_planner_jackalsimulator/config/settings.yaml`, `v_max` in `solver_model.py` (read by the harness), scene yaml `robot.radius` 0.3 (metrics), `--robot-radius` of the harness (map check).
