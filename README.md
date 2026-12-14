# simulation_framework

Experiments of SCOT (segmentation-first tracking with re-match for navigation among occluded pedestrians): closed-loop runs in
Arena-Rosnav (Gazebo 11, ROS Noetic) where a robot with an RGB-D camera drives to a goal through scripted pedestrians and static clutter.
The perception front end is exchangeable (SCOT, ground truth, DODT, DODT-L, FAPP); all of them publish the same track message, which one
fixed adapter turns into the obstacles of the T-MPC planner.

## Reproducing the experiments

Everything runs in Docker. Step by step: [`harness/REPRODUCE.md`](harness/REPRODUCE.md) (images, Arena workspace, the two overlays,
model weights, and a mini batch that reruns episodes of the paper's batch with all five front ends in about ten minutes). Host paths:
`harness/scot.env.example`. How a run works, its flags and outputs:
[`harness/arena/README.md`](harness/arena/README.md).

## Layout

| Path | Contents |
|---|---|
| `harness/` | run harness: episode and queue scripts, metrics, scenes and their generator, real-recording replay, Docker files |
| `src/mpc_nav` | ground-truth front end, SCOT bridge, adapter to T-MPC, safety gate, static channel |
| `src/scot_bench` | metrics, labeller, scene library (ROS-free Python) |
| `src/bf_baselines` | DODT / DODT-L / FAPP baselines (live front ends and real-bag runs) |
| `src/mpc_planner`, `src/guidance_planner`, `src/roadmap`, `src/ros_tools`, `src/DecompUtil`, `src/asr_rapidxml`, `src/catkin_simple` | T-MPC planner and its dependencies |
| `src/frontend_msgs`, `src/pointcloud_generator` | the track messages every front end publishes; the point-cloud processor in front of FAPP (third-party, MIT) |
| `harness/trees.lock` | the one external tree: the SCOT repository (the method: front end `umap`, static channel `scot_static`) at a pinned commit, checked out at `SCOT_TREE` and built into the same overlay |

Names: `bf_` marks the baseline front ends (DODT, DODT-L, FAPP) and their files; `fb` is the scene set of the paper's full batch
(`harness/arena/scenes/fb`).

Third-party repositories that are not vendored (onboard_detector, FAPP, pedestrian simulator, ...) are fetched by
`harness/docker/fetch_third_party.sh`; their commits and local patches are in `third_party_state/`.

## License

Copyright 2026 The SCOT Authors. The framework's own code (`harness/`, `src/mpc_nav`, `src/scot_bench`, `src/bf_baselines`,
`src/frontend_msgs`) is released under the Apache License 2.0 (`LICENSE`). The vendored packages keep their own terms; where a vendored
manifest names no license, the license file of its package applies:

| Path | License | Stated in |
|---|---|---|
| `src/mpc_planner`, `src/guidance_planner`, `src/ros_tools` | Apache-2.0 | their `LICENSE` files |
| `src/DecompUtil` | BSD-3-Clause | its `LICENSE` |
| `src/asr_rapidxml` | BSD-3-Clause (package), MIT (RapidXml) | `License.txt`, `licenses/third_party_licenses.txt` |
| `src/catkin_simple` | BSD | its `package.xml` |
| `src/pointcloud_generator` | MIT | its `LICENSE` |
| `src/roadmap` | none declared by its upstream repository | - |

Software that the build fetches and does not ship here has its own licenses, among them Arena-Rosnav (MIT), onboard_detector (MIT),
FAPP (MIT), acados (BSD-2-Clause), DINOv2 (Apache-2.0) and FastSAM (AGPL-3.0). The pedestrian skins are listed with source and license
in `harness/arena/skins/LICENSES_ASSETS.md`.

The overlay that the build produces contains the SCOT method, and the Docker image `scot:noetic` contains a FastSAM checkout. SCOT's
tracker binaries include GPL code and its segmentation node imports FastSAM (AGPL-3.0), so distributing the built overlay, alone or
together with the image, is subject to the conditions in the "License" section of the SCOT repository's README; distributing the image
is subject to the licenses of what it installs.
