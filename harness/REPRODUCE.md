# Reproducing the experiments with Docker

This guide covers the closed-loop experiments of the paper: Arena simulation, a robot with a T-MPC planner
among scripted pedestrians, and five perception front ends (camera-limited ground truth, SCOT, DODT, DODT-L, FAPP). Section 7 gives a
mini batch that reproduces a few episodes of the paper's batch in about ten minutes.

Everything runs in two Docker images. The images hold dependencies only; the code, the Arena workspace, the built workspaces and the
model weights are bind-mounted. Every episode writes `cmd.txt` and `run.log` into its run directory. `cmd.txt` records the image ID, the
git revision of every tree, the overlay build stamps and all overrides, so an episode can be traced to the code that produced it.

## Quick start

```bash
git clone <this repo> simulation_framework && cd simulation_framework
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
- Optional: a host X server on the NVIDIA GPU (`RENDER=gpu` in `scot.env` or in the environment, Gazebo cameras rendered on the GPU; the paper's batch used it).
  Without it the harness renders with xvfb/llvmpipe (`RENDER=cpu`), which is slower.
- One simulation at a time, because parallel runs change the planner's solve time: the mini batch and the real-bag replay take a host-wide lock, and a formal queue (`FORMAL=1`) runs one episode at a time.

## 2. Code

| tree | path | revision | contents |
|---|---|---|---|
| this repository | `$SF` | release commit | harness, planner (T-MPC), bridges, ground-truth front end, track messages (`frontend_msgs`), baselines wiring (`src/bf_baselines`, `pointcloud_generator`) |
| SCOT | `$SCOT_TREE` (default `$SCOT_ROOT/SCOT`) | `harness/trees.lock` (line `scot`) | the method: SCOT front end (package `umap`, segmentation-first tracker with re-match; its parameters are the launch defaults of `umap/launch/arena.launch`) and the static channel (package `scot_static`, node `umap_extract`) |
| third-party | `$SF/src/{FAPP,onboard_detector,roadmap}` | `third_party_state/README.md` | FAPP, DODT and DODT-L (onboard_detector), with the recorded patches; `roadmap`, a dependency of the planner packages |
| Arena-Rosnav 3.0 and 13 sibling repos | `$ARENA_WS/src` | `harness/arena/arena_pinned.repos` | simulator, task generator, worlds |

`harness/fetch_trees.sh` checks out the SCOT tree and then runs `harness/docker/fetch_third_party.sh`, which clones the third-party repos at
the recorded commits and applies `third_party_state/<name>.patch` and, for onboard_detector, `onboard_detector_params.patch` (DODT's
hard-coded numbers as parameters, defaults unchanged; the list is in `third_party_state/README.md`). A second run ends in the same
state. The script refuses a third-party directory whose tracked files have other changes (edited by hand, or patched with other patch files, for
example after an update of this repository): delete that directory and run it again. The packages of both trees are built into one
overlay (section 5).

All paths come from `harness/scot.env` (a copy of `scot.env.example`): `SF`, `SCOT_TREE`, `ARENA_WS`, `OVERLAY`, `RUNS_DIR`,
the asset dirs, `IMG`, `RENDER`. Variables set in the environment win over the file.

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

`docker/Dockerfile` pins the base image digest, and both Dockerfiles pin every pip package and FastSAM to the versions in the images the paper used
(`Dockerfile.arena` builds on the local `scot:noetic`).
`harness/docker/lock/` holds the full `pip freeze` of each Python env and the `dpkg` list. apt packages are not version-pinned: compare a
rebuilt image against `lock/dpkg.txt`.

## 4. Arena workspace

```bash
. $SF/harness/scot.env
cd $SF/harness/arena
FG=1 ./arena_launch.sh job arena-fetch  "bash /scripts/fetch_ws.sh"          # vcs import of arena_pinned.repos (arena-rosnav 5de9d38 and 13 more repos, incl. rosnav-rl d9004d3)
FG=1 ./arena_launch.sh job arena-skips  "bash /scripts/apply_skips.sh"       # CATKIN_IGNORE on the unused third-party robot packages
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
in the experiments); the patch checksums go to `build/bf_baselines/fapp_patches_applied.txt`.

## 6. Model weights and assets

```bash
bash $SF/harness/fetch_assets.sh      # --check only verifies; needs the Arena workspace (section 4) for the skins
```

| asset | used by | source | check |
|---|---|---|---|
| FastSAM-s | SCOT segmentation | the FastSAM authors' release (Google Drive). Ultralytics' file of the same name is different. | sha256 |
| DINOv2 ViT-S/14 weights and the dinov2 code at `81b2b641` | SCOT appearance | Meta, GitHub | sha256, commit |
| pedestrian skin meshes (93 files) | every episode | release `skins-v2` of this repository (70 MB; sources and licences in its `LICENSES.md`: HuNavSim MIT, Gazebo Fuel Luca CC-BY-4.0, Gazebo Apache-2.0). The six meshes derived from osrf/gazebo_models, which asserts no licence, are not in the archive: `skins/tools/build_man_skins.py` rebuilds them byte for byte from your Arena checkout. The archive is the output of `skins/tools/build_skins.py` on the mesh sources named in `skins/skins_src.yaml`; a reproduction does not need to run it | sha256 of the archive, then `MANIFEST.md5` of the complete tree |
| YOLO weights of DODT-L | DODT-L | shipped with onboard_detector | git commit |

## 7. Mini batch (about ten minutes)

```bash
bash $SF/harness/arena/batch/mini_batch.sh                       # first scene x five front ends, about 10 min
bash $SF/harness/arena/batch/mini_batch.sh --fe gt,scot          # about 4 min
bash $SF/harness/arena/batch/mini_batch.sh --scenes all          # three scenes x five front ends, about 30 min
```

`mini_scenes.txt` holds three scenes of the paper's batch. They were chosen by a rule, not by result: base scene family, lowest test
seed, a scene the ground-truth front end solved in the batch, one scene from each third of the batch's ranking by planning difficulty
(the ranking is a result of the batch and is not computed by this repository). The episode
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

One episode by hand (the same arguments; `--frontend gt|scot|dodt|dodtl|fapp`; the SCOT parameters are the launch defaults of the SCOT tree):

```bash
cd $SF/harness/arena
FG=1 ./arena_launch.sh scot my-episode --scene /scripts/scenes/fb/base-M2I10boxlowS1/study1_M2_I10box_low_S1_s3.yaml \
  --map scot_m2_rackhall --floor-z 0.0 --duration 29.95 --seed 3 --start-mode progress \
  --vref 1.2 --lighting lit --frontend gt --no-process
POST_CPUSET=none bash post_queue.sh --once my-episode       # metrics into $RUNS_DIR/my-episode/data/<scene>/<method>/run_3/
```

A run is valid only if the robot moved, the front end published tracks and the planner received obstacles (`valid` in
`planning_metrics.json`). A run that fails before GO with `FATAL: scene spawn failed` or a ROS transport error is retried once (`harness/arena/retry_rule.sh`).

## 8. The paper's batch

The full batch is 387 test scenes x 5 front ends, one episode each, run one at a time (about 60 hours on the machine above). Its
queue is printed by `harness/arena/study/make_queue.py --arms gt,scot,dodt,dodtl,fapp` (the default `--arms` has no `dodtl`) and run by
`harness/arena/run_queue_arena_par.sh` (`FORMAL=1`).

1. Scenes: the scene families of the study (base set, crowd density N = 4/8/12/16, long static occlusion, crowd copies), test seeds only
   (the two lowest seeds of every cell were used for development). Seeds are ordered round-robin over cells, so a partial batch stays balanced.
2. Driver: as `mini_batch.sh`, one queue line per episode, a start-up failure before GO retried once, metrics after every episode.
3. Episode record: after the metrics the bag and the ROS logs are deleted (`CLEAN_RUN=1`); `cmd.txt`, `run.log`, the episode JSONs (planning, tracking,
   encounters, events, coverage) and the exported CSV files stay. An episode is reproduced by re-running its `cmd.txt`.
4. Analysis: the front ends are paired per scene, invalid runs dropped, and success, collisions, coverage and IDF1 are taken from the
   episode JSONs. The aggregation into tables is not part of this repository; `arena/batch/mini_summary.py` shows how the episode JSONs are read.
   Baseline parameters are the values tuned on one real-world recording: the defaults of
   `src/bf_baselines/launch/{fapp_live,dodt_live}.launch`, `config/dodt_tuned.yaml` and `config/dodtl_tuned.yaml`.
