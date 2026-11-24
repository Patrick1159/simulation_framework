# bf_baselines: offline replay of the NATIVE DODT and FAPP pipelines on Arena depth bags

Purpose: log exactly what DODT (onboard_detector 4b4be99 + `third_party_state/onboard_detector.patch`, which since 2026-11-21 only adds persistent track ids; detector parameters are the upstream defaults except sensor/frame fields, see "DODT parameters" below) and FAPP (mot_mapping, dbd8173 + `third_party_state/FAPP.patch`) would hand to their planners, from the recorded `/scot_disc/rgbd/depth/image_raw` of an Arena run. Task context: `SCOT_re/.planning/2026-11-06-n1-impl/baseline_failrate/`.

## Files
| File | Role |
|---|---|
| `src/dodt_logger.cpp` | `dynamicDetector` built exactly as `detector_node.cpp`; 200 Hz sim-time timer calls `getDynamicObstacles(boxes, 0)`, writes `t,track_id,x,y,vx,vy,wx,wy` (deduped) + `*_tracked.csv` (all tracked boxes) + `*_diag.txt` |
| `src/fapp_logger.cpp` | `MappingRos` built exactly as `mapping_node.cpp` (FAPP's `mapping_manger.cpp`, `Hungarian.cpp` compiled unmodified into the executable, mot_mapping CMake flags copied); hook on the same synchronizer; logs every tracker per callback, plus `/states` |
| `launch/dodt.launch`, `launch/fapp.launch` | node graphs; `config/*_arena.yaml` = Arena params; `config/*_v1.*` = unmodified copies of the patched v1 configs (for `diff`) |
| `scripts/dummy_color.py` | one latched black image (pointcloud_generator returns until it has a colour image; the bags have no RGB) |
| `harness/arena/scot/analysis/baseline_failrate/bf_replay.sh`, `bf_replay_list.sh` | in-container replay of one run dir / host driver for a list; `bf_to_scorer.py` CSV conversion; `bf_validate.py` validation + top-view PNG |

Both third-party trees are untouched; private state is read with `-fno-access-control` in our two translation units only (class layout unchanged).

## What the loggers record
**DODT** (`<run>/baselines/dodt_native.csv`): one row per dynamic box in `dynamicBBoxes_` (what the user API returns), time = sim time of the first logger tick that saw the output (<= 5 ms after the classification timer). `track_id` = `box.id`: in this source a persistent track id (new history `++globalTrackID_`, matched history inherits `boxHist_[match][0].id`; upstream stores the detection index). Association is not one-to-one (two detections can inherit one id) and unmatched histories are dropped at once (no coasting), so an object missed for one tick re-appears under a new id. `wx, wy` = box widths without robot size. Detection, tracking and classification are 1/15 s sim-time timers, independent of image arrival (a tick may process a stale image or skip one) -- native behaviour.

**FAPP** (`<run>/baselines/fapp_native.csv`): `t,track_id,x,y,vx,vy,matched,age,update_num,erased`, every tracker after every callback. `matched` = updated by >= 1 detection in that callback = contributes to `/states` (FAPP publishes only those; `published == matched`). `erased` rows are trackers deleted at the end of the same callback (`age - update_num > 20`) after having been updated and published; they are recovered from shared_ptr copies kept from the previous hook. `fapp_states.csv` holds every entry of every `/states` message (no ids) and `fapp_frames.csv` per-callback counters.

### Hook ordering (verified)
`MappingRos` takes `(cloud, odom)` through an ApproximateTime `message_filters::Synchronizer`, so its callback fires from whichever subscriber completes a pair; a second subscriber on the cloud topic is therefore NOT guaranteed to run right after it. The logger registers a second callback on the same synchronizer (`sync_cloud_odom_`) after `init()`. `message_filters::Signal9::call` iterates `callbacks_` (a vector filled by `push_back`) in registration order, same thread, same pair. Checked at run time: `order_violations 0` (after each non-empty cloud, `md_->T` equals the odom position of the pair given to the hook) and the reconciliation `sum(update_num increments) == number of /states entries` (e.g. s11-C: 1167 == 1167).

## Arena configuration changes (only sensor / robot / frame specific fields)
Reference configs: `config/detector_param_v1.yaml`, `config/sim_mapping_v1.launch`, `config/pcgen_sim_param_v1.yaml` (+ the fapp group of `src/exp/launch/perception_dispatch.launch`).

| System | Field | v1 | Arena | Why |
|---|---|---|---|---|
| DODT | `depth_image_topic`, `aligned_depth_image_topic` | `/d435/depth/image_raw` | `/scot_disc/rgbd/depth/image_raw` | Arena topic (32FC1, 640x480, ~15 Hz; DODT converts 32FC1 to 16UC1 mm with `depth_scale_factor` 1000, unchanged) |
| DODT | `odom_topic` | `/odom` | `/scot_disc/odom` | Arena odom, `localization_mode` stays 1 (frame `scot_disc/odom` = `map`, static identity) |
| DODT | `depth_intrinsics`, `color_intrinsics` | 554.26, 554.26, 320.0, 240.0 | 337.2219, 337.2219, 320.5, 240.5 | bag `/scot_disc/rgbd/depth/camera_info` K |
| DODT | `body_to_camera`, `body_to_camera_color` | v1 TB3 mount (0.065, 0.01, 0.12) | R = [[0,0,1],[-1,0,0],[0,-1,0]], t = (0.18, 0, 0.55) | bag `/tf_static`: `scot_disc/base_link -> rgbd_camera_link (0.18,0,0.55) -> optical (q -0.5,0.5,-0.5,0.5)`; same optical-frame convention as v1 |
| DODT | `time_difference` | 0.033 | 0.0666667 | sensor period 1/15 s (drives all three timers) |
| DODT | `ground_height` | 0.2 (= 0.2 m above the floor) | `floor_z + 0.2` set per run by `bf_replay.sh` | the Arena floor z in the map frame depends on the map: corridor -0.25, hospital_small / map_empty 0.0 (z of `/scot_disc/odom`, base_link is on the floor; camera 0.55 m above it). The numeric value 0.2 would remove 0.45 m of every body in the corridor, so the floor-relative meaning is kept |
| FAPP front-end | depth topic / odom remap | `/d435/...` via camera_pose + `/odom` | `/scot_disc/rgbd/depth/image_raw`, `/scot_disc/odom`, TF `map -> scot_disc/rgbd_camera_optical_frame` | Arena |
| FAPP front-end | `camera/fx,fy,cx,cy` | 525, 525, 319.5, 239.5 (v1 sim_param.yaml; not even the v1 camera's 554) | 337.2219, 337.2219, 320.5, 240.5 | camera_info |
| FAPP front-end | `static_ground_z_max` | 0.05 | `floor_z + 0.05` per run | as `ground_height` |
| FAPP front-end | `dynamic_only`, `static_only`, `filter_ground` | set as ABSOLUTE params in v1 launch (no effect, see below) | `false`, `false`, `true` in the node's private namespace | the intended v1 setting (full cloud, ground removed) |
| all else | mot_mapping params (`dbscan/*`, `detection/*`, `lidar/*`), view_field 4.0, grid 0.05, DODT detector/KF/classification params | -- | unchanged | not sensor specific |

### DODT parameters (user decision 2026-11-21: upstream defaults)
`config/detector_param_arena.yaml` is the upstream `cfg/detector_param.yaml` of 4b4be99 with ONLY these fields changed: `localization_mode` (1), the three topics, `depth_intrinsics`/`color_intrinsics`, `body_to_camera`/`body_to_camera_color`, `time_difference` (sensor period 1/15 s); `ground_height` is set per run by the launch as `floor_z + 0.2` (upstream's 0.2 m above the floor). Everything else, including the classification (`frame_skip` 5, `dynamic_velocity_threshold` 0.15, `dynamic_voting_threshold` 0.8), the size gate (`constrain_size: true`, `target_object_size: [0.5, 0.5, 1.7]`, tolerance 0.5 per axis) and the detection tuning (`depth_max_value`/`raycast_max_length` 5.0, `depth_skip_pixel` 2, `voxel_occupied_thresh` 15, `dbscan_min_points_cluster` 10, `dbscan_search_range_epsilon` 0.1), is upstream. The patch no longer contains the DBSCAN-only fallback or `threshold_point` 2 of the v1 tuning. The old values are in `config/detector_param_arena_v1patch_values.yaml` (not loaded by any launch); DODT logs and replays made before 2026-11-21 used them, so they are not comparable. Keep/revert table: `.planning/2026-11-20-harness-speedup/report.md` section 3c. In the table above, the rows for `depth_*`/`raycast`/classification/size fields (v1 tuning) no longer apply; the rows for topics, intrinsics, body_to_camera, time_difference and ground_height do.

Not changed on purpose: FAPP's 0.02 s EKF timer and `/0.02` velocity quirk, FAPP greedy matching and the `previous_p[min_index]` out-of-range read (counted as `n_oob_match` in `fapp_frames.csv`), DODT's timer-driven pipeline.

### FAPP cloud frame
`mapping_manager.cpp` has `// p = md_->R * p + md_->T;` commented out in `pointsBodyToWorld` and uses `md_->T` (odom position) only for a 5 m range test, so FAPP expects the cloud ALREADY in the world/odom frame, ground removed (otherwise the floor is clustered). v1 fed `/RED/pointcloud_process/pointcloud` produced by DOA's `pointcloud_generator` (`camera_pose.py` TF -> pose, `processor`: depth -> camera-frame points -> world frame via the optical-frame pose, 4 m pass-through, 0.05 voxel, euclidean noise filter, ground cut). We use the same two nodes (exact v1 front-end) with Arena parameters, parent frame `map`.

### Finding about the v1 FAPP launch (not fixed here)
`perception_dispatch.launch` method:=fapp sets `/pointcloud_generate/dynamic_only=false`, `filter_ground=true`, `static_ground_z_max` and `/camera/pointcloud_frame_id` as ABSOLUTE params, but the processor reads them with a private NodeHandle (`/camera_node/...`). The yaml loaded inside the node tag sets `/camera_node/pointcloud_generate/dynamic_only: true`, so in v1 the front-end was in dynamic-only mode with no `/model_output/obstacles` publisher, which drops every point: FAPP received empty clouds (consistent with the "publish empty states" patch). Here the parameters are set in the private namespace.

## Replay
`bf_replay.sh <run_dir>` (inside `scot:noetic`, workspace at `/ws`, runs at `/runs`): per system one roscore + one `rosbag play --clock --pause -r 0.5` (topics: depth image, camera_info, `/tf`, `/tf_static`, `/scot_disc/odom`; the recorded `/clock` is not replayed), nodes start while the player is paused (clock at bag start, latched `/tf_static` present), the player is released through `/bf_player/pause_playback` when both depth and odom have subscribers. Systems run in separate passes (isolation: one system's compute cannot perturb the other's timer-driven pipeline; each gets the full CPU). `BF_PASSES="dodt+fapp"` runs both in one pass. Outputs in `<run_dir>/baselines/`, including `versions.txt`, `config_dump/` (configs + rosparam dump), `bag_info.txt`.

```bash
# on omen, in tmux window bf-replay-<date>
DRIVER_LOG=~/SCOT/runs/bf-replay-<date>.log bash ~/SCOT/bf_ws/harness/arena/scot/analysis/baseline_failrate/bf_replay_list.sh <list-file | run_dir ...>
```

## Live front ends (closed loop, 2026-11-20)
Same nodes as the loggers, additionally publishing `umap/ScotTrackArray` on `/frontend/tracks` (interface: `.planning/2026-11-20-harness-speedup/impl_spec.md`): one array per processed sensor frame (also empty), `frame_id` odom, `header.stamp` = sensor time, per track id / CONFIRMED / mover / existence 1 / radius = enclosing circle of the front end's own box or cluster (DODT: 0.5 * hypot(x_width, y_width) of the box without robot size; FAPP: 0.5 * hypot of the horizontal extent of the cluster last matched to the tracker, `third_party_state/FAPP_extent.patch`, 0 if none recorded; the planner then uses its config radius) / one mode with weight 1, state (x, y, vx, vy), zero covariance, `episode_id` -1.

| Launch | Node | Publishes | Stamp |
|---|---|---|---|
| `launch/dodt_live.launch` (`harness/arena/scot/frontends/frontend_dodt.launch`) | `dodt_logger` with `publish_tracks:=true` | exactly `getDynamicObstacles(boxes, 0)` (box id, centre, Vx, Vy) once per classification tick | stamp of the depth image that the most recent detection tick processed (second slot on DODT's depth/odom synchronizer; the four DODT timers are re-created around DODT's own callbacks, order detection, tracking, classification, visualization). Timer driven, so a stale image can repeat its stamp |
| `launch/fapp_live.launch` (`.../frontend_fapp.launch`) | `fapp_live` = hook TU + patched copy of FAPP's tracker sources | the trackers matched in each callback (= what `/states` carries, incl. one erased at the end of the same callback), id = FAPP tracker id | cloud stamp (= depth frame stamp) |

Launch args: `floor_z` (REQUIRED, z of the floor in the map frame: corridor -0.25, hospital_small / map_empty 0.0; DODT `ground_height` = floor_z + 0.2, FAPP `static_ground_z_max` = floor_z + 0.05), `csv_prefix` (non-empty: also write the logger CSVs of the same process), `rate_correct` (FAPP only, default true), `frame_id` (odom), `tracks_topic`. Sim time: the caller sets `/use_sim_time`.

FAPP rate correction: `third_party_state/FAPP_rate.patch` (applied at configure time to a build-dir copy, see `third_party_state/README.md`) adds `~rate_correct`: per processed sensor frame ONE EKF predict with dt = cloud stamp - previous cloud stamp (empty clouds count as frames), the velocity measurement divides by that dt, the 0.02 s predict timer does nothing; Qt, Rt, gate 0.8 and the deletion rule are untouched (variant `rate` of `baseline_failrate/ports/port_fapp.py`). `rate_correct:=false` is native FAPP.

Verification replay: `harness/arena/scot/analysis/baseline_failrate/bf_live_replay.sh <run_dir>` (in `scot-arena:noetic`, overlay at `/bf_ws`) writes `<run_dir>/baselines_live/`; `bf_live_compare.py <run_dir>` compares with the same-process logger CSV, the offline `baselines/*_native.csv` and GT.

### Building the live front ends in an overlay (omen, `scot-arena:noetic`)
Packages the closed loop needs (all built from the checked-out tree, symlinked into the overlay `src/`): `umap` (`src/DOA/src/umap`), `pointcloud_generator` (`src/DOA/src/pointcloud_generator`), `obj_state_msgs` (`src/FAPP/src/obj_state_msgs`), `onboard_detector` (`src/onboard_detector`), `bf_baselines` (`src/bf_baselines`). `FAPP` and `onboard_detector` are the git-ignored third-party trees (`third_party_state/`, `docker/fetch_third_party.sh`): they must exist inside the SAME tree that is mounted into the container (`$SF/src/FAPP`, `$SF/src/onboard_detector`), because `CMakeLists.txt` reads `FAPP/src/mot_mapping` and `../../third_party_state` relative to the REAL path of `bf_baselines` (symlinks are resolved). The FAPP sources themselves are not built as a package (`mot_mapping` is compiled into our executables), so only `obj_state_msgs` is linked from FAPP. No system package is needed beyond what `scot-arena:noetic` has (build verified 2026-11-21). Build: `bash /scripts/build_overlay.sh` in a `job` container (`arena_launch.sh job ...` with `SF=<tree> OVERLAY=<overlay> SCRIPTS=<tree>/harness/arena`); first time `catkin init` in `/scot_ws`.

Replay check of one bag: `BF_OVERLAY=/scot_ws BF_LIVE_PASSES=dodt BF_OUT=<new dir> bash /scripts/scot/analysis/baseline_failrate/bf_live_replay.sh <run_dir>`; `bf_live_compare.py <run_dir> [--dodt-dir <dir of the dodt pass>]`.
