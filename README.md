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
| `src/mpc_planner`, `src/guidance_planner`, `src/ros_tools`, `src/DecompUtil`, `src/asr_rapidxml`, `src/catkin_simple` | T-MPC planner and its dependencies (one more, `roadmap`, is fetched) |
| `src/frontend_msgs`, `src/pointcloud_generator` | the track messages every front end publishes; the point-cloud processor in front of FAPP (third-party, MIT) |
| `harness/trees.lock` | the one external tree: the SCOT repository (the method: front end `umap`, static channel `scot_static`) at a pinned commit, checked out at `SCOT_TREE` and built into the same overlay |

Names: `bf_` marks the baseline front ends (DODT, DODT-L, FAPP) and their files; `fb` is the scene set of the paper's full batch
(`harness/arena/scenes/fb`).

Third-party repositories that are not vendored (onboard_detector, FAPP, roadmap, pedestrian simulator, ...) are fetched by
`harness/docker/fetch_third_party.sh`; their commits and local patches are in `third_party_state/`.

## License

Copyright 2026 The SCOT Authors. The framework's own code (`harness/`, `src/mpc_nav`, `src/scot_bench`, `src/bf_baselines`,
`src/frontend_msgs`) is released under the Apache License 2.0 (`LICENSE`), except files that carry a license text of their own. The
vendored packages keep their own terms; where a vendored manifest names no license, the license file of its package applies:

| Path | License | Stated in |
|---|---|---|
| `src/mpc_planner`, `src/guidance_planner`, `src/ros_tools` | Apache-2.0 | their `LICENSE` files |
| `src/ros_tools/include/third_party/tkspline.h` (cubic spline, T. Kluge; implemented in `src/ros_tools/src/third_party/tkspline.cpp`) | GPL-2.0-or-later | header of the `.h` file |
| `src/ros_tools/include/third_party/clothoid.h`, `src/ros_tools/src/third_party/clothoid.cpp` (clothoid fitting, E. Bertolazzi) | BSD-2-Clause | file headers |
| `src/DecompUtil` | BSD-3-Clause | its `LICENSE` |
| `src/asr_rapidxml` | BSD-3-Clause (package), MIT (RapidXml) | `License.txt`, `licenses/third_party_licenses.txt` |
| `src/catkin_simple` | BSD | its `package.xml` |
| `src/pointcloud_generator` | MIT | its `LICENSE` |

Software that the build fetches and does not ship here has its own licenses, among them Arena-Rosnav (MIT), onboard_detector (MIT),
FAPP (MIT), acados (BSD-2-Clause), DINOv2 (Apache-2.0) and FastSAM (AGPL-3.0). The planner dependency `roadmap` declares no license in
its repository and contains the same GPL spline file; for that reason it is fetched and is not part of this repository. The pedestrian
skins are listed with source and license in `harness/arena/skins/LICENSES_ASSETS.md`.

What this means for redistribution of a build:

- The overlay that the build produces contains GPL code: the library of `src/ros_tools` compiles the spline file above and the planner
  binaries link it, and SCOT's tracker binaries compile a GPL assignment solver. Whoever distributes the built overlay has to do so
  under the GPL, version 3 (the version compatible with Apache-2.0), with the corresponding source.
- The overlay also contains the build of `roadmap`, which has no license: distributing it needs the permission of its author.
- SCOT's segmentation node imports FastSAM (AGPL-3.0), and the Docker image `scot:noetic` contains a FastSAM checkout. Distributing the
  overlay together with the image, or offering the running system to others over a network, has to meet the AGPL-3.0 as well (see the
  "License" section of the SCOT repository's README).
- The source files of this repository stay under the licenses in the table.
