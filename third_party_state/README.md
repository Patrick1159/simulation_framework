# Nested third-party repos in src/ (not tracked here)

| path | origin | commit | patches applied after the clone (`harness/docker/fetch_third_party.sh`) |
|---|---|---|---|
| src/FAPP | https://github.com/arclab-hku/FAPP.git | dbd8173bd1518419b5e33faa7eecb75ed9d9cdcd | `FAPP.patch` (the tracker publishes an empty result and returns on an empty input cloud, which the code after that point assumes non-empty; nothing else changes) |
| src/roadmap | https://github.com/oscardegroot/roadmap.git | d8fa9e728895b98c2bfaa0a59634c2e022d2859d | none (a dependency of the T-MPC planner packages; its repository declares no license, so it is fetched and not shipped) |
| src/onboard_detector | https://github.com/Zhefan-Xu/onboard_detector.git | 4b4be99ea0697c0c617dd9c256507e94d83a307d | `onboard_detector.patch` (persistent track ids, also as the ids of the visualisation markers; no change of detection or classification), then `onboard_detector_params.patch` (exposes the hard-coded U-depth numbers, the IoU match gate and the YOLO confidence / device as parameters; the defaults are the hard-coded values, and the launches of this repository set the YOLO confidence and device only) |


## Patches applied at build time (to a copy in the build directory, not to the cloned trees)
| patch | applied to | how | effect |
|---|---|---|---|
| `FAPP_rate.patch` (on top of `FAPP.patch`; paths `a/src/mot_mapping/...`) | a build-dir COPY of `src/FAPP/src/mot_mapping/{src,include}` made by `src/bf_baselines/CMakeLists.txt` (`patch -p3`), used only by the executable `fapp_live` | configure time; the build writes `build/bf_baselines/fapp_patches_applied.txt` (md5 of patch, fetched and patched `mapping_manger.cpp`) | adds param `~rate_correct` (default false = FAPP's own timing, bit-identical behaviour): the 0.02 s constants of the velocity measurement and EKF predict become the actual interval between consecutive processed sensor frames (cloud stamps); the 0.02 s predict timer is a no-op, one predict per frame. |
| `FAPP_extent.patch` (on top of `FAPP.patch` + `FAPP_rate.patch`; same path layout, `patch -p3`) | the same build-dir COPY, applied right after the rate patch, used only by `fapp_live` | configure time; md5 of the patch is written to `build/bf_baselines/fapp_patches_applied.txt` | adds the public side record `tracker_extent_xy_` (tracker id -> hypot of the horizontal extent of the cluster FAPP last matched to it; the extent is FAPP's own `detections[i].size`, `pcl::getMinMax3D` of the DBSCAN cluster). Nothing in FAPP reads it; the live front end publishes 0.5 * this as the track radius |
| `FAPP_age.patch` (on top of the two patches above; same path layout, `patch -p3`) | the same build-dir COPY, used only by `fapp_live` | configure time | adds param `~age_fix` (default false = FAPP's own ageing): one tracker age step per sensor frame with a non-empty cloud instead of one per detection, so FAPP's deletion rule (age - update_num > 20) means 20 frames without a match |
