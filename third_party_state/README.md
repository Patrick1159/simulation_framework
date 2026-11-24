# Nested third-party repos in src/ (not tracked here). State on 2026-11-06.

| path | origin | commit | local changes |
|---|---|---|---|
| src/FAPP | https://github.com/arclab-hku/FAPP.git | dbd8173bd1518419b5e33faa7eecb75ed9d9cdcd | 3 (patch: third_party_state/FAPP.patch) |
| src/jackal_simulator | https://github.com/oscardegroot/jackal_simulator.git | 70f32759a97c08829faa9f30805fee6b9ba2e9fa | 0 (patch: third_party_state/jackal_simulator.patch) |
| src/pedestrian_simulator | https://github.com/oscardegroot/pedestrian_simulator.git | 3f1ad536a94ff56ec21ff0b349f0cb2cefc45e14 | 0 (patch: third_party_state/pedestrian_simulator.patch) |
| src/pedsim_original | https://github.com/oscardegroot/pedsim_original.git | 8b5d63483089faf8535bf51e2061cda2c773fd37 | 0 (patch: third_party_state/pedsim_original.patch) |
| src/onboard_detector | https://github.com/Zhefan-Xu/onboard_detector.git | 4b4be99ea0697c0c617dd9c256507e94d83a307d | 3 files (patch: third_party_state/onboard_detector.patch; since 2026-11-21 only persistent track ids + visualisation ids + the rviz-free launch, no detection/classification/parameter change) |

## Patches applied at build time (not to the vendored trees)
| patch | applied to | how | effect |
|---|---|---|---|
| `FAPP_rate.patch` (on top of `FAPP.patch`; paths `a/src/mot_mapping/...`) | a build-dir COPY of `src/FAPP/src/mot_mapping/{src,include}` made by `src/bf_baselines/CMakeLists.txt` (`patch -p3`), used only by the executable `fapp_live` | configure time; the build writes `build/bf_baselines/fapp_rate_applied.txt` (md5 of patch, vendored and patched `mapping_manger.cpp`) | adds param `~rate_correct` (default false = native FAPP, bit-identical behaviour): the 0.02 s constants of the velocity measurement and EKF predict become the actual interval between consecutive processed sensor frames (cloud stamps); the 0.02 s predict timer is a no-op, one predict per frame. Same as variant `rate` of `baseline_failrate/ports/port_fapp.py` |
| `FAPP_extent.patch` (on top of `FAPP.patch` + `FAPP_rate.patch`; same path layout, `patch -p3`) | the same build-dir COPY, applied right after the rate patch, used only by `fapp_live` | configure time; md5 of the patch is written to `build/bf_baselines/fapp_rate_applied.txt` | adds the public side record `tracker_extent_xy_` (tracker id -> hypot of the horizontal extent of the cluster FAPP last matched to it; the extent is FAPP's own `detections[i].size`, `pcl::getMinMax3D` of the DBSCAN cluster). Nothing in FAPP reads it; the live front end publishes 0.5 * this as the track radius (per-obstacle radius, 2026-11-21) |
