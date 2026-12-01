# SCOT Docker environment (patrick-omen)

**Images in use and their pins (2026-12-01): see `harness/docker/IMAGES.md`** (which image, Dockerfile, lock files, and which overlay/scripts each experiment arm mounts). Do not rebuild or re-tag `scot:noetic` / `scot-arena:noetic` while an experiment series runs.


Image `scot:noetic` holds dependencies only. Source, FastSAM weights and the CLIP cache are mounted at run time. Master copies of these files are here (laptop, `SCOT_re/docker/`); they are copied to omen `~/SCOT/docker/` with scp. Background and the full operation log: `SCOT_re/.planning/2026-11-06-scot-repro-env/`.

## Files
| File | Use |
|---|---|
| `Dockerfile` | ROS Noetic desktop-full + Gazebo/TB3/jackal deps, acados c48cf1135 (`/opt/acados`), py3.9 env `scot` (`$SCOT_PY`: torch 2.7.1+cu118, CLIP, FastSAM deps), py3.8 env `mpc_planner` (`$MPC_PY`: casadi 3.5.5, acados_template), user `user` uid 1000 |
| `wheels/` (omen only) | torch/torchvision wheels downloaded on the host; needed by `COPY wheels` |
| `run.sh` | interactive container with GPU, X11, mounts |
| `build_ws.sh` | in-container: switch T-MPC pkgs to ROS1, generate solver, `catkin build` |
| `fetch_third_party.sh` | clone FAPP, jackal_simulator, pedsim, onboard_detector at the commits in `third_party_state/` and apply patches |
| `diag_topics.sh`, `diag_topics2.sh` | launch the avoidance pipeline and report rates of key topics |

## Connect
```bash
ssh -i ~/.ssh/omen -o IdentitiesOnly=yes patrick@100.72.37.110      # not the `omen` alias (stale IP)
ssh -t -i ~/.ssh/omen patrick@100.72.37.110 tmux attach -t scot     # watch runs
```

## Build the image
```bash
# on omen, inside tmux session `scot`, one window per build
cd ~/SCOT/docker && docker build -t scot:noetic . 2>&1 | tee build.log
```
If `wheels/` is missing, download first (retry loop; a 2 GB wheel does not survive network resets inside `docker build`):
```bash
~/miniconda3/envs/fastsam/bin/python -m pip download --proxy "" -d wheels --only-binary=:all: --python-version 3.9 \
  --platform manylinux_2_28_x86_64 --platform manylinux2014_x86_64 --platform manylinux_2_17_x86_64 \
  torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu118 --extra-index-url https://pypi.org/simple
```
Put new dependencies in the "Late additions" layer at the end so earlier layers stay cached.

## Build the workspace
```bash
docker run --rm --gpus all -v ~/SCOT/simulation_framework:/ws -v ~/SCOT/docker:/scripts:ro scot:noetic bash /scripts/build_ws.sh
```
Expect "All 55 packages succeeded", 3 skiplisted (`mpc_planner_{dingo,jackal,rosnavigation}`). The solver config is whatever `generate_jackalsimulator_solver.py` selects (v1: LMPCC).

## Code sync: git snapshots (2026-11-06; replaces tar+scp)
```bash
bash ~/SCOT_re/docker/scot_snap.sh -m "what changed"      # laptop: snapshot DOA + SF working trees, push refs/snap/<ts> to omen, check out on omen
bash ~/SCOT_re/docker/scot_snap.sh --no-checkout -m ...    # push only (e.g. while something on the host still uses the tree)
```
- A snapshot is a commit of the whole working tree (tracked + untracked, .gitignore respected) made with a temporary index; branches, index and files on the laptop are untouched. SF's snapshot records the DOA snapshot as its `src/DOA` gitlink.
- Refs `refs/snap/*` go to the compute machines only, never to GitHub.
- On the host `snap_checkout.sh <sha>` refuses a dirty tree; after it the tree is clean and detached at the snapshot, so `cmd.txt` (`sf <sha>`, `doa <sha>`) reproduces the run exactly. `launch_run.sh` warns and writes `WORKTREE_DIRTY` into the run dir otherwise.
- First adoption on omen: `snap_checkout.sh --snap-here` → `refs/snap/host-20261106T213227Z` (sf 601edc9, doa 5f83f97), fetched back to the laptop.
- Rebuild after a checkout as usual (incremental catkin build of the changed packages).

## Run an experiment (always in tmux, with cmd.txt + run.log)
```bash
R=<what>-<YYYYMMDD>-<tag>; L=~/SCOT/runs/$R; mkdir -p $L
CMD="docker run --rm --init --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v $HOME/SCOT/simulation_framework:/ws -v $HOME/SCOT/runs:/runs \
  -v $HOME/FastSAM/weights:/home/user/FastSAM/weights -v $HOME/.cache/clip:/home/user/.cache/clip \
  scot:noetic xvfb-run -a -s '-screen 0 1280x1024x24' \
  bash /ws/src/exp/scripts/run_avoidance_exp.sh --subscene random_multi --method ours_full --repeats 1 \
  --gui false --use-rviz false --out-root /runs/$R/data"
{ echo "$CMD"; git -C ~/SCOT/simulation_framework rev-parse HEAD; git -C ~/SCOT/simulation_framework status --porcelain; } > $L/cmd.txt
tmux new-window -t scot -n $R; tmux set-option -t scot:$R remain-on-exit on
tmux send-keys -t scot:$R "bash -o pipefail -c \"$CMD 2>&1 | tee $L/run.log\"; echo EXIT=\$? | tee -a $L/run.log" C-m
```
Then arm a poll timer (Monitor, ~30–60 s) that reports stage changes, GPU memory and every terminal state.

**Check the result, not the exit code.** EXIT=0 only means the harness finished. Read `planning_metrics.json`: `path_length_m` > 0.5, `rematch_msgs` > 0, `planner_obstacle_msgs` > 0.

## Pitfalls (each cost a run on 2026-11-06)
| Symptom | Cause | Fix |
|---|---|---|
| Container stuck, empty run.log, GPU idle | `xvfb-run` as PID 1 never gets Xvfb's USR1 | `docker run --init` |
| `No module named 'fastsam'`, GPU idle, harness still EXIT=0 | v1 hardcodes `/home/patrick/FastSAM/` | symlink in image (done) |
| No depth images | Gazebo depth camera needs an X context | `xvfb-run` (llvmpipe) or host `DISPLAY=:1` |
| corridor: robot outside walls, static | bottom wall at y=0 = spawn point | v1 scene bug, fix in v2 |
| crossing scenes: robot static | planner `missing Goal Obstacles`, coarse_match silent | v1 bug, investigate in v2 |
| torch download dies mid-build | network reset on 2 GB wheel | host `pip download` into `wheels/` |
| `git clone` refused on 127.0.0.1:10808 | dead global git proxy | `git -c http.proxy= -c https.proxy= ...` |
| `catkin config -q` error | flag does not exist | — |
| nvidia-smi fails after reboot | SecureBoot + unenrolled MOK | key now enrolled; re-enroll only if MOK.der changes |

## Helper scripts (bugfix round, 2026-11-06)
| Script | Use |
|---|---|
| `sync_omen.sh` (laptop) | push `scot-v2` of simulation_framework + DOA to omen over ssh (omen has `receive.denyCurrentBranch updateInstead`), scp docker/ scripts and tests |
| `launch_run.sh exp|job <run-id> ...` (omen) | one tmux window per run, `cmd.txt` (command, sf/doa commits, planner, image) + `run.log` ending in `EXIT=` |
| `run_status.sh <run-id>` | one-line stage + GPU, for Monitor loops |
| `check_runs.py <dir>` | validity table from planning_metrics.json |
| `select_planner.sh lmpcc_goal|lmpcc|tmpc` (in container) | regenerate solver + rebuild planner pkgs; writes `.planner_config`. `WS=<root> BUILD=0` = generate only (Arena overlay flow, tree mounted at its host path; see `arena/README.md`; the copy used there is `~/SCOT/arena/docker/select_planner.sh`) |
| `run_matrix.sh` / `run_matrix_queue.sh` (omen, in tmux) | scenes × planners driver; queue variant waits for a previous matrix and fast-forwards to a staged branch first |
| `diag_*.sh`, `tests/*.cpp` | diagnostics and C++ regression tests (box geometry, cost guard, Munkres NaN hazard) |

Perception overrides: `--perception-overrides perception_lowgate.yaml` (harness) loads an extra rosparam file after DOA `simulation.yaml`; v1 config stays untouched.

More pitfalls:
| Symptom | Cause | Fix |
|---|---|---|
| A driver waits forever after its step finished | tmux panes never "die": send-keys runs inside a live shell | wait for `^EXIT=` in run.log, never `#{pane_dead}` |
| `can't find window`, command never runs | two windows with the same name | `launch_run.sh` targets the window id |
| Second scene of a diag job sees no ROS traffic | next roslaunch attached to the dying master of the previous one | one scene per container |
| gdb cannot attach inside the container | no CAP_SYS_PTRACE | host `sudo gdb -p <host pid>` |
| Changing files under a running matrix | sync updates the checked-out tree | stage on `scot-v2-next`; the queued driver fast-forwards between matrices |

Kept outside the repo (removed from `scot-v2` in 0362e67 so the branch holds only core changes): `tests/test_planning_metrics.py` (run with the workspace's `src/exp/scripts/stats_viz` on PYTHONPATH) and `perception_lowgate.yaml` (use as `--perception-overrides /scripts/perception_lowgate.yaml` inside the container).


## Location (2026-11-07)
These files are tracked in `simulation_framework/harness/docker/`; `SCOT_re/docker/*` are symlinks to them (so `bash ~/SCOT_re/docker/scot_snap.sh` and `sync_omen.sh` still work). The Arena harness is `harness/arena/`. On omen `~/SCOT/docker/` is still a copied directory (image build context with `wheels/`), refresh it with `sync_omen.sh`'s scp part when a script there changes.
