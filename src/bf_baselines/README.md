# bf_baselines: live DODT / FAPP front ends and real-bag runs of the NATIVE pipelines

Purpose: run exactly what DODT (onboard_detector 4b4be99 + `third_party_state/onboard_detector.patch` and `onboard_detector_params.patch`, which add persistent track ids and expose hard-coded numbers as parameters without changing detection; for the parameter values see "DODT parameters" below) and FAPP (mot_mapping, dbd8173 + `third_party_state/FAPP*.patch`) would hand to their planners, (1) as live front ends in the Arena closed loop (`/frontend/tracks`, below) and (2) on the real-robot test bags (`dodt_realbag.launch`, `fapp_realbag.launch`; same binaries, CSV logging on, mocap pose instead of TF). The tuned parameters are `config/dodt_tuned.yaml` and `config/dodtl_tuned.yaml`.

## Files
| File | Role |
|---|---|
| `src/dodt_logger.cpp` | `dynamicDetector` built exactly as `detector_node.cpp`; 200 Hz sim-time timer calls `getDynamicObstacles(boxes, 0)`; optional CSV (`t,track_id,x,y,vx,vy,wx,wy` (deduped) + `*_tracked.csv` + `*_diag.txt`) and track publishing |
| `src/fapp_logger.cpp` | hook TU of `fapp_live`: `MappingRos` built as `mapping_node.cpp` on a patched copy of FAPP's `mapping_manger.cpp`, `Hungarian.cpp` (mot_mapping CMake flags copied); hook on the same synchronizer; optional CSV of every tracker per callback, plus `/states`; track publishing |
| `launch/dodt_live.launch`, `launch/fapp_live.launch` | Arena live front ends; `config/*_arena.yaml` = Arena params, `config/*_tuned.yaml` = tuned overrides |
| `launch/dodt_realbag.launch`, `launch/fapp_realbag.launch` | real-robot bags (mocap pose); `config/*_realbag.yaml`, `config/realbag_floor_calib.yaml`; `scripts/pose_fix.py` publishes `/bf_realbag/pose` and `/bf_realbag/odom` |
| `scripts/dummy_color.py` | one latched black image (pointcloud_generator returns until it has a colour image; Arena bags have no RGB) |

The third-party sources are not edited by hand: they are the pinned commits plus the patches of `third_party_state/`, applied when they are fetched (FAPP's tracker sources: a patched copy made at build time). Private state is read with `-fno-access-control` in our translation units only (class layout unchanged).

## What the loggers record
**DODT** (`<run>/baselines/dodt_native.csv`): one row per dynamic box in `dynamicBBoxes_` (what the user API returns), time = sim time of the first logger tick that saw the output (<= 5 ms after the classification timer). `track_id` = `box.id`: in this source a persistent track id (new history `++globalTrackID_`, matched history inherits `boxHist_[match][0].id`; upstream stores the detection index). Association is not one-to-one (two detections can inherit one id) and unmatched histories are dropped at once (no coasting), so an object missed for one tick re-appears under a new id. `wx, wy` = box widths without robot size. Detection, tracking and classification are 1/15 s sim-time timers, independent of image arrival (a tick may process a stale image or skip one) -- native behaviour.

**FAPP** (`<run>/baselines/fapp_native.csv`): `t,track_id,x,y,vx,vy,matched,age,update_num,erased`, every tracker after every callback. `matched` = updated by >= 1 detection in that callback = contributes to `/states` (FAPP publishes only those; `published == matched`). `erased` rows are trackers deleted at the end of the same callback (`age - update_num > 20`) after having been updated and published; they are recovered from shared_ptr copies kept from the previous hook. `fapp_states.csv` holds every entry of every `/states` message (no ids) and `fapp_frames.csv` per-callback counters.

### Hook ordering
`MappingRos` takes `(cloud, odom)` through an ApproximateTime `message_filters::Synchronizer`, so its callback fires from whichever subscriber completes a pair; a second subscriber on the cloud topic is therefore NOT guaranteed to run right after it. The logger registers a second callback on the same synchronizer (`sync_cloud_odom_`) after `init()`. `message_filters::Signal9::call` iterates `callbacks_` (a vector filled by `push_back`) in registration order, same thread, same pair. Checked at run time: `order_violations 0` (after each non-empty cloud, `md_->T` equals the odom position of the pair given to the hook) and the reconciliation `sum(update_num increments) == number of /states entries`.

## Arena configuration changes (only sensor / robot / frame specific fields)
| System | Field | Arena value | Why |
|---|---|---|---|
| DODT | `depth_image_topic`, `aligned_depth_image_topic` | `/scot_disc/rgbd/depth/image_raw` | Arena topic (32FC1, 640x480, ~15 Hz; DODT converts 32FC1 to 16UC1 mm with `depth_scale_factor` 1000, unchanged) |
| DODT | `odom_topic` | `/scot_disc/odom` | Arena odom, `localization_mode` stays 1 (frame `scot_disc/odom` = `map`, static identity) |
| DODT | `depth_intrinsics`, `color_intrinsics` | 337.2219, 337.2219, 320.5, 240.5 | bag `/scot_disc/rgbd/depth/camera_info` K |
| DODT | `body_to_camera`, `body_to_camera_color` | R = [[0,0,1],[-1,0,0],[0,-1,0]], t = (0.18, 0, 0.55) | bag `/tf_static`: `scot_disc/base_link -> rgbd_camera_link (0.18,0,0.55) -> optical (q -0.5,0.5,-0.5,0.5)` |
| DODT | `time_difference` | 0.0666667 | sensor period 1/15 s (drives all three timers) |
| DODT | `ground_height` | `floor_z + ground_offset` set per run by the launch (default 0.30 m, the tuned value; upstream 0.2) | the Arena floor z in the map frame depends on the map: 0.0 in the study maps (z of `/scot_disc/odom`, base_link is on the floor; camera 0.55 m above it). The numeric value 0.2 would remove 0.45 m of every body in the corridor, so the floor-relative meaning is kept |
| FAPP front-end | depth topic / odom remap | `/scot_disc/rgbd/depth/image_raw`, `/scot_disc/odom`, TF `map -> scot_disc/rgbd_camera_optical_frame` | Arena |
| FAPP front-end | `camera/fx,fy,cx,cy` | 337.2219, 337.2219, 320.5, 240.5 | camera_info |
| FAPP front-end | `static_ground_z_max` | `floor_z + 0.05` per run | as `ground_height` |
| FAPP front-end | `dynamic_only`, `static_only`, `filter_ground` | `false`, `false`, `true` in the node's private namespace | full cloud, ground removed |
| all else | mot_mapping params (`dbscan/*`, `detection/*`, `lidar/*`), view_field 4.0, grid 0.05, DODT detector/KF/classification params | unchanged | not sensor specific |

### DODT parameters (the Arena file; the default run adds `config/dodt_tuned.yaml`)
`config/detector_param_arena.yaml` is the upstream `cfg/detector_param.yaml` of 4b4be99 with ONLY these fields changed: `localization_mode` (1), the three topics, `depth_intrinsics`/`color_intrinsics`, `body_to_camera`/`body_to_camera_color`, `time_difference` (sensor period 1/15 s); `ground_height` is set per run by the launch as `floor_z + ground_offset` (upstream: 0.2 m above the floor; launch default 0.30). Everything else, including the classification (`frame_skip` 5, `dynamic_velocity_threshold` 0.15, `dynamic_voting_threshold` 0.8), the size gate (`constrain_size: true`, `target_object_size: [0.5, 0.5, 1.7]`, tolerance 0.5 per axis) and the detection tuning (`depth_max_value`/`raycast_max_length` 5.0, `depth_skip_pixel` 2, `voxel_occupied_thresh` 15, `dbscan_min_points_cluster` 10, `dbscan_search_range_epsilon` 0.1), is upstream.

Not changed on purpose: FAPP's 0.02 s EKF timer and `/0.02` velocity quirk, FAPP greedy matching and the `previous_p[min_index]` out-of-range read (counted as `n_oob_match` in `fapp_frames.csv`), DODT's timer-driven pipeline.

### FAPP cloud frame
`mapping_manager.cpp` has `// p = md_->R * p + md_->T;` commented out in `pointsBodyToWorld` and uses `md_->T` (odom position) only for a 5 m range test, so FAPP expects the cloud ALREADY in the world/odom frame, ground removed (otherwise the floor is clustered). The cloud comes from `pointcloud_generator` (`camera_pose.py`: TF to pose; `processor`: depth to camera-frame points, to the world frame via the optical-frame pose, 4 m pass-through, 0.05 m voxel, euclidean noise filter, ground cut), parent frame `map`.

## Live front ends (closed loop)
Same nodes as the loggers, additionally publishing `frontend_msgs/ScotTrackArray` on `/frontend/tracks`: one array per processed sensor frame (also empty), `frame_id` odom, `header.stamp` = sensor time, per track id / CONFIRMED / mover / existence 1 / radius = enclosing circle of the front end's own box or cluster (DODT: 0.5 * hypot(x_width, y_width) of the box without robot size; FAPP: 0.5 * hypot of the horizontal extent of the cluster last matched to the tracker, `third_party_state/FAPP_extent.patch`, 0 if none recorded; the planner then uses its config radius) / one mode with weight 1, state (x, y, vx, vy), zero covariance, `episode_id` -1.

| Launch | Node | Publishes | Stamp |
|---|---|---|---|
| `launch/dodt_live.launch` (`harness/arena/frontends/frontend_dodt.launch`) | `dodt_logger` with `publish_tracks:=true` | exactly `getDynamicObstacles(boxes, 0)` (box id, centre, Vx, Vy) once per classification tick | stamp of the depth image that the most recent detection tick processed (second slot on DODT's depth/odom synchronizer; the four DODT timers are re-created around DODT's own callbacks, order detection, tracking, classification, visualization). Timer driven, so a stale image can repeat its stamp |
| `launch/fapp_live.launch` (`.../frontend_fapp.launch`) | `fapp_live` = hook TU + patched copy of FAPP's tracker sources | the trackers matched in each callback (= what `/states` carries, incl. one erased at the end of the same callback), id = FAPP tracker id | cloud stamp (= depth frame stamp) |

Launch args: `floor_z` (REQUIRED, z of the floor in the map frame, 0.0 in the study maps), `ground_offset` (DODT `ground_height` = floor_z + ground_offset, default 0.30; FAPP `static_ground_z_max` = floor_z + ground_offset, default 0.10), `thresh_dist`, `eud_range`, `eud_min_points` (FAPP only: the tuned values of `fapp_live.launch`), `age_fix` (FAPP only, default true: one tracker age step per frame, `third_party_state/FAPP_age.patch`), `csv_prefix` (non-empty: also write the logger CSVs of the same process), `rate_correct` (FAPP only, default true), `frame_id` (odom), `tracks_topic`. Sim time: the caller sets `/use_sim_time`.

FAPP rate correction: `third_party_state/FAPP_rate.patch` (applied at configure time to a build-dir copy, see `third_party_state/README.md`) adds `~rate_correct`: per processed sensor frame ONE EKF predict with dt = cloud stamp - previous cloud stamp (empty clouds count as frames), the velocity measurement divides by that dt, the 0.02 s predict timer does nothing; Qt, Rt, gate 0.8 and the deletion rule are untouched. `rate_correct:=false` is native FAPP.

### Building the live front ends in the overlay
Packages the closed loop needs (all built from the checked-out tree, symlinked into the overlay `src/`): `umap` (the SCOT tree's front end, `$SCOT_TREE/src/umap`: `pointcloud_generator` includes its `Obstacles` message), `pointcloud_generator` (`src/pointcloud_generator`), `obj_state_msgs` (`src/FAPP/src/obj_state_msgs`), `onboard_detector` (`src/onboard_detector`), `bf_baselines` (`src/bf_baselines`). `FAPP` and `onboard_detector` are the git-ignored third-party trees (`third_party_state/`, `harness/docker/fetch_third_party.sh`): they must exist inside the SAME tree that is mounted into the container (`$SF/src/FAPP`, `$SF/src/onboard_detector`), because `CMakeLists.txt` reads `FAPP/src/mot_mapping` and `../../third_party_state` relative to the REAL path of `bf_baselines` (symlinks are resolved). The FAPP sources themselves are not built as a package (`mot_mapping` is compiled into our executables), so only `obj_state_msgs` is linked from FAPP. No system package is needed beyond what `scot-arena:noetic` has. Build: `bash /scripts/build_overlay.sh` in a `job` container (`arena_launch.sh job ...` with `SF=<tree> OVERLAY=<overlay> SCRIPTS=<tree>/harness/arena`); first time `catkin init` in `/scot_ws`.
