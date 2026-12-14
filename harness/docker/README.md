# harness/docker: images and run checks

Building the images, the Arena workspace and the overlay step by step: [`../REPRODUCE.md`](../REPRODUCE.md). The experiments run in
`scot-arena:noetic` (Arena dependencies on top of `scot:noetic`). An image holds dependencies only; code, weights and caches are mounted
at run time.

## Files

| File | Use |
|---|---|
| `Dockerfile` | `scot:noetic`: ROS Noetic desktop-full, Gazebo 11, acados (`/opt/acados`), the perception env (`$SCOT_PY`: torch, FastSAM dependencies) and the planner env (`$MPC_PY`) |
| `lock/` | package locks of the image's Python envs and its `dpkg` list |
| `fetch_third_party.sh` | clones the third-party repos (onboard_detector, FAPP, pedestrian simulator, ...) at the commits of `third_party_state/` and applies the patches there |
| `select_planner.sh tmpc` | in the container: generates the T-MPC solver (`WS=<tree> BUILD=0` = generate only, as `../build_overlays.sh` does) |
| `check_runs.py <dir>` | verdict per run from `planning_metrics.json` (`VALID` or the `invalid_reasons`) |

After a change of C/C++ or build files, rebuild the overlay (`../build_overlays.sh`); `arena_launch.sh` refuses to start on a build-stamp
mismatch.

## Pitfalls

| Symptom | Cause | Fix |
|---|---|---|
| container stuck, empty `run.log`, GPU idle | `xvfb-run` as PID 1 never gets Xvfb's USR1 | `docker run --init` (`arena_launch.sh` does) |
| no depth images | Gazebo's depth camera needs an X context | xvfb (CPU) or the host display `:1` (`RENDER=gpu`) |
| a 2 GB torch wheel dies during `docker build` | network reset | `pip download` the wheels on the host first, `COPY wheels` |
| a driver waits forever after its step | a tmux pane never dies (send-keys runs in a live shell) | wait for `^EXIT=` in `run.log`, not for `#{pane_dead}` |
| gdb cannot attach inside the container | no CAP_SYS_PTRACE | `sudo gdb -p <host pid>` on the host |
| run says EXIT=0 but did nothing useful | EXIT only means the harness finished | read the metrics (`check_runs.py`), never the exit code |
