# Reproducing the experiments with Docker

Status: draft, 2026-12-01. This guide covers the closed-loop experiments of the paper: Arena simulation, a robot with a T-MPC planner
among scripted pedestrians, and five perception front ends (camera-limited ground truth, SCOT, DODT, DODT-L, FAPP). Section 7 gives a
mini batch that reproduces a few episodes of the paper's batch in about ten minutes.

What has been checked: the script syntax, the mini batch in dry-run mode, the mini batch summary on records of the paper's batch, and
the asset downloads, which give files with the same sha256 as the ones the experiments used, and the skin
installation from the published archive plus the rebuild of the gazebo_models meshes (complete tree identical to the experiments' by MD5). Not yet checked: building the images from
the pinned Dockerfiles and the overlay from this layout on a clean machine, and an actual run of the mini batch in this layout. The
list at the end says what is open.

Everything runs in two Docker images. The images hold dependencies only; the code, the Arena workspace, the built workspaces and the
model weights are bind-mounted. Every episode writes `cmd.txt` and `run.log` into its run directory. `cmd.txt` records the image ID, the
git revision of every tree, the overlay build stamps and all overrides, so an episode can be traced to the code that produced it.

## Quick start

```bash
git clone --recursive <this repo> simulation_framework && cd simulation_framework
cp harness/scot.env.example harness/scot.env          # edit SCOT_ROOT (default ~/scot_repro) and, if needed, the other paths
bash harness/fetch_trees.sh                            # SCOT tree at the recorded commit + third-party repos + patches     (section 2)
# images (section 3), Arena workspace (section 4)
bash harness/build_overlays.sh                         # solver generation + the overlay workspace                         (section 5)
bash harness/fetch_assets.sh                           # model weights and pedestrian skins, checked against harness/assets.sha256 (section 6)
bash harness/arena/batch/mini_batch.sh                 # 1 scene x 5 front ends, about 10 minutes                       (section 7)
```

## 1. Requirements

- Linux x86_64, Docker with the NVIDIA container toolkit, NVIDIA driver >= 535 (torch 2.7.1+cu118 in the image).
- About 45 GB of disk for the images and workspaces, 0.5 GB for the assets, and about 60 MB per episode (the bag; the metrics take ~100 KB).
- Optional: a host X server on the NVIDIA GPU (`RENDER=gpu` in `scot.env`, Gazebo cameras rendered on the GPU; the paper's batch used it).
  Without it the harness renders with xvfb/llvmpipe (`RENDER=cpu`), which is slower.
- One simulation at a time. The scripts take a host-wide lock, because parallel runs change the planner's solve time.

## 2. Code

| tree | path | revision | contents |
|---|---|---|---|
| this repository | `$SF` | release commit | harness, planner (T-MPC), bridges, ground-truth front end, track messages (`frontend_msgs`), baselines wiring (`src/bf_baselines`, `pointcloud_generator`) |
| SCOT | `$SCOT_TREE` (default `$SCOT_ROOT/SCOT`) | `harness/trees.lock` (line `scot`) | the method: SCOT front end (package `umap`, segmentation-first tracker with re-match; its parameters are the launch defaults of `umap/launch/arena_v11.launch`) and the static channel (package `scot_static`, node `umap_extract`) |
| third-party | `$SF/src/{FAPP,onboard_detector,jackal_simulator,pedestrian_simulator,pedsim_original}` | `third_party_state/README.md` | FAPP, DODT and DODT-L (onboard_detector), robot and pedestrian simulators, with the recorded patches |
| Arena-Rosnav 3.0 and 12 sibling repos | `$ARENA_WS/src` | `harness/arena/arena_pinned.repos` | simulator, task generator, worlds |

`harness/fetch_trees.sh` checks out the SCOT tree and then runs `harness/docker/fetch_third_party.sh`, which clones the third-party repos at
the recorded commits and applies `third_party_state/<name>.patch` and, for onboard_detector, `onboard_detector_params.patch` (DODT's
hard-coded numbers and the YOLO device as parameters, defaults unchanged). The packages of both trees are built into one overlay
(section 5).

All paths come from `harness/scot.env` (a copy of `scot.env.example`): `SF`, `SCOT_TREE`, `ARENA_WS`, `OVERLAY`, `RUNS_DIR`,
the asset dirs, `IMG`, `RENDER`. Variables set in the environment win over the file. `OVERLAY_V11` and `SCOT_FE` (the separate SCOT
overlay until 2026-12-03) are refused with exit 2.

## 3. Images

```bash
# scot:noetic (ROS Noetic, Gazebo 11, perception and planner Python envs, acados)
cd $SF/harness/docker
python3 -m pip download -d wheels --only-binary=:all: --python-version 3.9 --platform manylinux_2_28_x86_64 \
    --platform manylinux2014_x86_64 --platform manylinux_2_17_x86_64 torch==2.7.1 torchvision==0.22.1 \
    --index-url https://download.pytorch.org/whl/cu118 --extra-index-url https://pypi.org/simple
docker build -t scot:noetic .

# scot-arena:noetic (Arena dependencies on top)
cd $SF/harness/arena
docker build -f Dockerfile.arena -t scot-arena:noetic .
```

Both Dockerfiles pin the base image digest, every pip package, CLIP and FastSAM to the versions in the images the paper used.
`harness/docker/lock/` holds the full `pip freeze` of each Python env and the `dpkg` list, `harness/docker/IMAGES.md` the image IDs. apt
packages are not version-pinned: compare a rebuilt image against `lock/dpkg.txt`.

## 4. Arena workspace

```bash
. $SF/harness/scot.env
cd $SF/harness/arena
FG=1 ./arena_launch.sh job arena-fetch  "bash /scripts/fetch_ws.sh"          # vcs import of arena_pinned.repos (arena-rosnav 5de9d38 and 13 more repos, incl. rosnav-rl d9004d3)
FG=1 ./arena_launch.sh job arena-skips  "bash /scripts/apply_skips.sh"       # CATKIN_IGNORE on unused robots and planners
FG=1 ./arena_launch.sh job arena-build  "bash /scripts/build_ws.sh"          # catkin build of the Arena workspace
```

`arena_launch.sh` starts every container with the right mounts. Its modes are `host` (command on the host), `job` (command in the
image), `xjob` (in the image under xvfb) and `scot` (one closed-loop episode); `FG=1` runs in the foreground, otherwise in a tmux window.
The harness uses the Arena workspace for its assets (maps and worlds, actor skins and their Gazebo plugin, the odometry script); it does not start
Arena's own bring-up (task generator, pedsim, map server, move_base_flex). Worlds and pedestrian skins are linked into the workspace by the harness at the start of every episode.

## 5. Overlay workspaces

```bash
bash $SF/harness/build_overlays.sh
```

This links and builds one catkin workspace `$OVERLAY` (mounted at `/scot_ws`) on top of the Arena workspace: planner with the generated
acados solver, bridges, adapter, ground-truth front end, `frontend_msgs`, the live baselines (`src/bf_baselines`, `onboard_detector`,
`obj_state_msgs`, `pointcloud_generator`), and every package of the SCOT tree (`umap`, `scot_static`). Its `src/*` are symlinks into `$SF`
and `$SCOT_TREE` (`harness/arena/link_overlay.sh`); both trees are mounted read-only at their host paths in the container.

The overlay records a stamp of its build inputs (C/C++ sources and headers, CMake and package files, message definitions, the generated
solver sources, `.planner_config`; computed by `harness/arena/overlay_stamp.sh`) and what it was built from in `BUILT_FROM.txt`.
`arena_launch.sh` compares the stamp with both trees before every episode and exits 2 without starting a container (`STALE_OVERLAY`) if
they differ, and also when a package link points outside `$SF` and `$SCOT_TREE` (`OVERLAY_LINK`); Python and harness script edits do not change it. After a checkout that touches build inputs, rerun `build_overlays.sh`. `src/bf_baselines` copies FAPP's `mot_mapping` sources at configure time and
applies `third_party_state/FAPP_rate.patch`, `FAPP_extent.patch` and `FAPP_age.patch` (switches `rate_correct` and `age_fix`, both on
in the experiments); the patch checksums go to `build/bf_baselines/fapp_rate_applied.txt`.

## 6. Model weights and assets

```bash
bash $SF/harness/fetch_assets.sh      # --check only verifies; needs the Arena workspace (section 4) for the skins
```

| asset | used by | source | check |
|---|---|---|---|
| FastSAM-s | SCOT segmentation | the FastSAM authors' release (Google Drive). Ultralytics' file of the same name is different. | sha256 |
| CLIP ViT-B/32 | SCOT | OpenAI | sha256 |
| DINOv2 ViT-S/14 weights and the dinov2 code at `81b2b641` | SCOT appearance | Meta, GitHub | sha256, commit |
| pedestrian skin meshes (93 files) | every episode | release `skins-v2` of this repository (70 MB; sources and licences in its `LICENSES.md`: HuNavSim MIT, Gazebo Fuel Luca CC-BY-4.0, Gazebo Apache-2.0). The six meshes derived from osrf/gazebo_models, which asserts no licence, are not in the archive: `skins/tools/build_man_skins.py` rebuilds them byte for byte from the user's Arena checkout | sha256 of the archive, then `MANIFEST.md5` of the complete tree |
| YOLO weights of DODT-L | DODT-L | shipped with onboard_detector | git commit |

## 7. Mini batch (about ten minutes)

```bash
bash $SF/harness/arena/batch/mini_batch.sh                       # first scene x five front ends, about 10 min
bash $SF/harness/arena/batch/mini_batch.sh --fe gt,scot          # about 4 min
bash $SF/harness/arena/batch/mini_batch.sh --scenes all          # three scenes x five front ends, about 30 min
```

`mini_scenes.txt` holds three scenes of the paper's batch. They were chosen by a rule, not by result: base scene family, lowest test
seed, a scene the ground-truth front end solved in the batch, one scene per tertile of the planning-difficulty score. The episode
arguments are exactly those of the batch. For each episode the script runs the closed loop, computes the metrics (`post_queue.sh`,
`arena_metrics.py`) and the planner coverage (`batch/coverage.py`), and finally prints one row per episode with the value of the same
episode in the paper's batch in brackets (`expected_mini.csv`):

- success = goal reached with zero pedestrian collisions;
- pedestrian collisions and minimum clearance;
- IDF1 of all published tracks against the scripted ground truth;
- coverage = the share of frames with a moving pedestrian in view (87 deg, at most 7 m) in which a planner obstacle lies within 1 m of it.

The times are medians of the paper's batch on an RTX 4070 laptop with `RENDER=gpu`, metrics included (100 s per ground-truth episode,
115 s per SCOT episode). The simulation is not bit-exact between runs: a re-run of the same scene can flip success when the robot passes
a pedestrian at a small margin. A single differing row is therefore not a failed reproduction; the full batch (section 8) averages
over 387 scenes.

One episode by hand (the same arguments; `--frontend gt|v11velrm|dodt|dodtl|fapp`; the SCOT parameters are the launch defaults of the SCOT tree):

```bash
cd $SF/harness/arena
FG=1 ./arena_launch.sh scot my-episode --scene /scripts/scenes/fb/base-M2I10boxlowS1/study1_M2_I10box_low_S1_s3.yaml \
  --map scot_m2_rackhall --floor-z 0.0 --duration 29.95 --seed 3 --start-mode progress --export-level det --ref-path astar \
  --vref 1.2 --lighting lit --frontend gt --no-process
POST_CPUSET=none bash post_queue.sh --once my-episode       # metrics into $RUNS_DIR/my-episode/data/<scene>/<method>/run_3/
```

A run is valid only if the robot moved, the front end published tracks and the planner received obstacles (`valid` in
`planning_metrics.json`). A run that fails before GO with `FATAL: scene spawn failed` or a ROS transport error is retried once (`harness/arena/retry_rule.sh`).

## 8. The paper's batch

The full batch is 387 test scenes x 5 front ends, one episode each, run one at a time (about 60 hours on the machine above). Its
scripts are not part of this repository; this section describes them so that the mini batch can be scaled up.

1. Scenes: the scene families of the study (base set, crowd density N = 4/8/12/16, long static occlusion, crowd copies), test seeds only
   (the two lowest seeds of every cell were used for development). Seeds are ordered round-robin over cells, so a partial batch stays balanced.
2. Driver: as `mini_batch.sh`, one queue line per episode, a start-up failure before GO retried once, metrics after every episode.
3. Episode record: after the metrics only `cmd.txt`, `run.log` and the episode JSONs (planning, tracking, encounters, events, coverage;
   difficulty only for runs with `--difficulty`) are kept and the bag is deleted. An episode is reproduced by re-running its `cmd.txt`.
4. Analysis: the front ends are paired per scene, invalid runs dropped, and success, collisions, coverage and IDF1 reported. The main
   view counts the scenes the ground-truth front end solves, the secondary view all scenes, both per difficulty tertile and on average.
   Baseline parameters are the values frozen after tuning on one real-world recording: the defaults of
   `src/bf_baselines/launch/{fapp_live,dodt_live}.launch`, `config/dodt_frozen.yaml` and `config/dodtl_frozen.yaml`.

### What the batch ran, and how this layout differs

The batch ran on a lab layout with several trees and overlay copies, because experiments continued while the baselines were being
tuned. This repository folds them into one checkout plus the SCOT tree, and one overlay. The table lists what ran and why the
release layout runs the same code.

| part | ran in the batch | in this layout | difference |
|---|---|---|---|
| host launcher, planner, bridges | `$SF` at `96492372` | release commit | the SCOT bridge (`v11_to_scotarray.py`) gained an optional mask radius. It is used only when the front end sets `TrackerDetail.radius`, and the paper's front end does not, so the output is unchanged (inferred from the code). |
| harness inside the container (`/scripts`) | `harness/arena` at `b3f681f2` | release commit | the DODT-L front end was added, plus the comments and the path config of this guide |
| static channel (`umap_extract`) | v2 `umap` of DOA `f75c233e` | `scot_static` of the SCOT tree | verbatim port (package and message names only); output equality to be checked on one replayed scene |
| `pointcloud_generator` | DOA `9fe4cf63` | `src/pointcloud_generator` (copy of DOA `f75c233e`; built against the SCOT `umap` messages, whose `Obstacles` adds fields) | three script shebangs. FAPP starts one of the scripts (`camera_pose.py`, which republishes the camera pose from tf at 60 Hz); it ran under the image's conda Python 3.9 through a compatibility link and now runs under the system Python 3.8. Same rospy and tf code, so no effect on the numbers is expected (inferred). |
| SCOT front end | DOA `ec537db4` (overlay built at `3fb22dfa`; the two differ only in two Python nodes that run from source) | SCOT tree (`trees.lock`; history from DOA `eb27e18`) | NOT the batch's configuration: V_MIN 3 -> 2 and the scaled mask floor (2026-12-03), plus the tuning launch args (empty by default); the SCOT rows of the main table are to be rerun |
| ablation row 1 (box tracker) | DOA `2d743bba` | SCOT tree, `--v11-arg segfirst_tracker:=box` | a launch switch instead of an own tree |
| FAPP, DODT | `src/bf_baselines` at `f670ccd2` | release commit | only the DODT-L launch, YOLO device and real-recording files, none used by FAPP or DODT |
| DODT-L | `src/bf_baselines` at `e54226c1` + `frontend_dodtl.launch` of `5ac5b816`, YOLO on CUDA | release commit | none (XML comment fix included) |
| overlays | GT and SCOT: main overlay + SCOT overlay; FAPP and DODT; DODT-L: copies of the main overlay with the baseline packages of the row above | one overlay (framework + SCOT packages) | layout only |
| images | `scot-arena:noetic` `428c8a7b87a0` on `scot:noetic` `c7228957c001` | rebuilt from the pinned Dockerfiles | to be checked against `harness/docker/lock/` |

## Before a public release

1. Pin the SCOT commit of the release in `harness/trees.lock` (pushed to GitHub SCOT). The DOA commits of the batch stay public (branches
   `paper/v2-umap` and `paper/scot-frontend`).
2. On a clean machine: build both images, compare them with `harness/docker/lock/`, run the quick start, and compare the mini batch with
   `expected_mini.csv`.
3. Fill the baseline rows of `expected_mini.csv` once the batch has run those episodes.
