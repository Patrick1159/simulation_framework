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
| `src/scot_bench` | metrics, labeller, difficulty measures, scene library (ROS-free Python) |
| `src/bf_baselines` | DODT / DODT-L / FAPP baselines (live front ends and real-bag runs) |
| `src/mpc_planner`, `src/guidance_planner`, `src/roadmap`, `src/ros_tools`, `src/DecompUtil`, `src/asr_rapidxml`, `src/catkin_simple` | T-MPC planner and its dependencies |
| `src/frontend_msgs`, `src/pointcloud_generator` | the track messages every front end publishes; the point-cloud processor in front of FAPP (third-party, MIT) |
| `harness/trees.lock` | the one external tree: the SCOT repository (the method: front end `umap`, static channel `scot_static`) at a pinned commit, checked out at `SCOT_TREE` and built into the same overlay |

Names: `bf_` marks the baseline front ends (DODT, DODT-L, FAPP) and their files; `fb` is the scene set of the paper's full batch
(`harness/arena/scenes/fb`).

Third-party repositories that are not vendored (onboard_detector, FAPP, pedestrian simulator, ...) are fetched by
`harness/docker/fetch_third_party.sh`; their commits and local patches are in `third_party_state/`.
