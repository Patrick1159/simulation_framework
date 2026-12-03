# harness/docker: images, code snapshots, run checks

Which image each experiment uses and how it is pinned: [`IMAGES.md`](IMAGES.md). Building the images, the Arena workspace and the
overlays step by step: [`../REPRODUCE.md`](../REPRODUCE.md). The experiments run in `scot-arena:noetic` (Arena dependencies on top of
`scot:noetic`); do not rebuild or re-tag an image that runs were made with.

## Files

| File | Use |
|---|---|
| `Dockerfile` | `scot:noetic`: ROS Noetic desktop-full, Gazebo 11, acados (`/opt/acados`), the perception env (`$SCOT_PY`: torch, CLIP, FastSAM deps) and the planner env (`$MPC_PY`). Source, weights and caches are mounted at run time, never baked in |
| `lock/` | package locks of the image's Python envs (`IMAGES.md`) |
| `fetch_third_party.sh` | clones the third-party repos (onboard_detector, FAPP, pedestrian simulator, ...) at the commits of `third_party_state/` and applies the patches there |
| `select_planner.sh tmpc` | in the container: generates the T-MPC solver (`WS=<tree> BUILD=0` = generate only, as `../build_overlays.sh` does). The `lmpcc*` choices belong to the v1 workspace |
| `scot_snap.sh`, `snap_checkout.sh`, `hosts.conf` | code sync of the framework and SCOT trees to a compute host (below) |
| `check_runs.py <dir>` | verdict per run from `planning_metrics.json` (`VALID` or the `invalid_reasons`) |
| `build_ws.sh` | v1 workspace build (whole tree in `scot:noetic`, LMPCC solver); not used by the Arena harness, which builds `arena/build_ws.sh` + `../build_overlays.sh` |

## Code sync: git snapshots

Code reaches a compute host only as a git snapshot of two trees, simulation_framework (this repository) and SCOT (`../SCOT` next to it
on the laptop; env `SF_TREE` / `SCOT_TREE` override). Never copy files with tar or scp.

```bash
bash harness/docker/scot_snap.sh --host puyuan -m "what changed"            # snapshot both trees, push refs/snap/<ts>, check both out on the host
bash harness/docker/scot_snap.sh --host puyuan --no-checkout -m "..."       # push only, while a job on the host still uses its trees
bash harness/docker/scot_snap.sh --host puyuan --checkout-only scot -m ...  # push both, check out only the SCOT tree
bash harness/docker/scot_snap.sh --host omen --dry-run                      # print every command that would change a repo or the host, run none
```

Hosts are the lines of `hosts.conf` (ssh target, key, remote simulation_framework tree, remote SCOT tree). A host repo that does not exist
yet is created with `git init` on the first push. A snapshot is a commit of the whole working tree (tracked and untracked files,
`.gitignore` respected) made with a temporary index; the laptop's branches, index and files are untouched. A tree with no change against
HEAD gets no new commit: its snapshot is HEAD, so the sha on the host is the sha of `git log` and of `trees.lock`. `refs/snap/*` go to
compute hosts only, never to GitHub. The checkout script (`snap_checkout.sh`) is read from the snapshot and run on the host over ssh; it
refuses a tree with local changes and leaves it clean and detached, so `sf <sha>` and `scot <sha>` in a run's `cmd.txt` name the code that
ran. `--adopt` is the one-time switch from a dirty, tar-synced tree (content must equal the snapshot). `snap_checkout.sh --snap-here <tree>`
snapshots a host tree that holds changes made on the host.

`trees.lock` check: the script compares the SCOT tree's HEAD with the `scot` line of `harness/trees.lock` and warns when they differ, or
when the SCOT tree has local changes on top of the pinned commit. The snapshot is still made; the warning is for whoever starts the run.

Never check out a snapshot while a queue uses the trees (all runs of a queue share its solver and scripts). After a checkout that changes
C/C++ or build files, rebuild the overlays (`../build_overlays.sh`); `arena_launch.sh` refuses to start on a stamp mismatch.

## Pitfalls

| Symptom | Cause | Fix |
|---|---|---|
| container stuck, empty `run.log`, GPU idle | `xvfb-run` as PID 1 never gets Xvfb's USR1 | `docker run --init` (`arena_launch.sh` does) |
| no depth images | Gazebo's depth camera needs an X context | xvfb (CPU) or the host display `:1` (`RENDER=gpu`) |
| a 2 GB torch wheel dies during `docker build` | network reset | `pip download` the wheels on the host first, `COPY wheels` |
| `git clone` refused on 127.0.0.1:10808 | dead global git proxy | `git -c http.proxy= -c https.proxy= ...` per command |
| a driver waits forever after its step | a tmux pane never dies (send-keys runs in a live shell) | wait for `^EXIT=` in `run.log`, not for `#{pane_dead}` |
| gdb cannot attach inside the container | no CAP_SYS_PTRACE | `sudo gdb -p <host pid>` on the host |
| run says EXIT=0 but did nothing useful | EXIT only means the harness finished | read the metrics (`check_runs.py`), never the exit code |
