# Docker images on omen and what each experiment uses

Updated 2026-12-01. The image holds dependencies only; code and models are mounted. A run is fully described by
image + Arena workspace + overlay workspace + harness scripts dir + SCOT source tree, and `cmd.txt` in each run dir records all five.

## Images

| image | ID | built | from | Dockerfile | used by |
|---|---|---|---|---|---|
| `scot-arena:noetic` (= `scot-arena:noetic-20261107`) | `428c8a7b87a0` | 2026-11-07 | `scot:noetic` | `harness/arena/Dockerfile.arena` | every Arena run (arena_launch.sh default `IMG`), the real-bag replays, all current experiments |
| `scot:noetic` (= `scot:noetic-20261106`) | `c7228957c001` | 2026-11-06 | `osrf/ros:noetic-desktop-full@sha256:7dbfb957...` | `harness/docker/Dockerfile` | base layer of `scot-arena`; on its own only the old v1 hand-crafted-scene runner (`docker/run.sh`) |

`osrf/ros:noetic-desktop-full` and `nvidia/cuda:12.4.1-base-ubuntu22.04` are upstream images (the second is a GPU smoke test).
There is no other image. Both own images have a clean `docker history` (every layer is a Dockerfile step, no `docker commit`), and
every RUN step of the two Dockerfiles in git appears in the image history (checked 2026-12-01).

**Pin.** The image ID is the pin; neither image has been rebuilt since it was built. Do not rebuild or re-tag `scot-arena:noetic`
or `scot:noetic` while an experiment series is running. Installed versions are recorded in `lock/` (pip freeze of the three Python
envs and the system pip, dpkg list, conda and git revisions) and `harness/arena/poetry.arena.lock` (Arena venv lock as re-locked in
the build). The Dockerfiles pin pip packages, CLIP, FastSAM and the base image to those versions (2026-12-01). Not verified by a
rebuild yet (no disk: / and /data are at 96 %); a rebuild must be compared against `lock/` before it replaces the current image.
apt packages are not version-pinned.

Python envs in the image: `$SCOT_PY` = `/opt/conda/envs/scot` (Python 3.9, torch 2.7.1+cu118, perception nodes, YOLO of DODT-L);
`$MPC_PY` = `/opt/conda/envs/mpc_planner` (Python 3.8, T-MPC solver generation, acados c48cf1135); system Python 3.8 (ROS nodes,
casadi 3.5.5); `/opt/arena_venv` (Arena task generator etc., sees system site-packages).

## Mounted, not in the image

| what | host path | container |
|---|---|---|
| Arena workspace (source + build) | `~/SCOT/arena/ws` | `/ws` |
| overlay workspace (SCOT, planner, baselines) | `~/SCOT/arena/scot_overlay_ws_<x>` | `/scot_ws` |
| SCOT v1.1 overlay (segfirst front end) | `~/SCOT/arena/scot_overlay_ws_rm` | `/v11_ws` |
| harness scripts, scenes | e.g. `~/SCOT/scratch/rm/scripts` | `/scripts` |
| SCOT source tree | e.g. `~/SCOT/f_ws` | same path |
| FastSAM weights, CLIP cache, DINOv2/v3 weights, appearance venv, transformers lib | `~/FastSAM/weights`, `~/.cache/clip`, `/data/dinov3_vits16`, `~/SCOT/venvs/appfeat`, `/data/scot_pilot/pylib_tf456` | see arena_launch.sh |

## Full closed-loop batch 2026-11-30 (queue `scratch/fb/queue_fb3.txt`): image `scot-arena:noetic` for every arm

| arm (run ids) | launcher | overlay | scripts | notes |
|---|---|---|---|---|
| GT, SCOT (`-gt-/-scot-20261130`) | `scratch/pl27/pl27_launch.sh` | `scot_overlay_ws_fhb` (+ `_rm` as v1.1 overlay) | `scratch/rm/scripts` | SF tree `f_ws` |
| FAPP, DODT (`-fapp-/-dodt-20261201`) | `scratch/fb/pl30_launch.sh` | `scot_overlay_ws_fhb2`, sfsnap at snapshot 5d3667f1+ (frozen params) | `scratch/rm/scripts` | `bl_params.txt` per run |
| DODT-L (`-dodtl-20261201`) | `scratch/fb/pl31_launch.sh` | `scot_overlay_ws_fhb3` (onboard_detector with params + YOLO `~device` patch; YOLO on CUDA) | `scratch/fb/scripts_dl` | `bl_params.txt` per run |

Only these four overlays exist on omen since 2026-12-01; the 21 older ones were deleted (user decision), their build stamps and the newest
run that used each are in `~/SCOT/arena/DELETED_OVERLAYS_20261201.txt`. Runs made with them can no longer be re-run as they were.

Release layout (2026-12-01, `harness/REPRODUCE.md`): one main overlay (planner, bridges, static channel, GT front end and the three
baselines) and one SCOT front-end overlay, both built by `harness/build_overlays.sh`; host paths from `harness/scot.env`. REPRODUCE.md
lists what the batch ran in the lab layout above and why the release layout runs the same code.
