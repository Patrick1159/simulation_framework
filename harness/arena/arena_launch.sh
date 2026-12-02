#!/usr/bin/env bash
# Launch a job in tmux session `scot`, one window per run, with cmd.txt + run.log in ~/SCOT/runs/<run-id>/.
#   arena_launch.sh host <run-id> <command...>   # command on the host (e.g. docker build), cwd ~/SCOT/arena/docker
#   arena_launch.sh job  <run-id> <command...>   # command inside scot-arena:noetic (cwd /ws), no X
#   arena_launch.sh xjob <run-id> <command...>   # same, wrapped in xvfb-run (Gazebo cameras need an X context)
#   arena_launch.sh scot <run-id> <arena_scot_run.sh args...>   # SCOT closed loop in Arena (xvfb), --out-root /runs/<run-id>/data is appended
#       world/map/lighting: ... --map arena_corridor [--world NAME|PATH] [--lighting arena_default|dark|lit|lit_shadows] [--scenario-json PATH]
#       RENDER=gpu (env, scot mode): Gazebo cameras render on the host GPU through the host X server (GPU_DISPLAY=:1, GPU_XAUTH=cookie file;
#       a wildcard-host COPY of the cookie is made in the run dir and removed afterwards; nothing on the host is reconfigured); default RENDER=cpu = xvfb/llvmpipe (the parallel driver defaults to gpu for non-formal queues). If the host display is unavailable RENDER=gpu falls back to cpu; the run dir's render.txt says which.
#       (all recorded in cmd.sh/cmd.txt and in the run dir: world_info.json, map_check.json, planning_metrics.json)
# Inside the container: workspace /ws (~/SCOT/arena/ws), SCOT overlay workspace /scot_ws (~/SCOT/arena/scot_overlay_ws, extends /ws/devel), runs /runs, these scripts /scripts (= ~/SCOT/arena/docker -> the tree's harness/arena, flat names are relative symlinks inside it; select_planner.sh -> ../docker/ = /docker, the tree's harness/docker mounted read-only), RUN_DIR=/runs/<run-id>.
# The simulation_framework git tree is mounted at its HOST path ($SF = ~/SCOT/simulation_framework; the overlay's src/* are symlinks into it,
# SYSTEM_CONFIG_PATH(__FILE__) resolves there): read-only for `scot` runs, read-write for job/xjob/host (solver generation, overlay build) unless SF_MODE=ro|rw.
# Env overrides (defaults = the main tree, unchanged; all recorded in cmd.txt): SF=<simulation_framework tree> (default ~/SCOT/simulation_framework),
#   OVERLAY=<overlay workspace> (default ~/SCOT/arena/scot_overlay_ws; must have been built from SF), SCRIPTS=<harness/arena dir mounted at /scripts>
#   (default ~/SCOT/arena/docker; modes scot/job/xjob refuse to start unless it is $SF/harness/arena, exit 2). Used to test a code snapshot in a separate worktree + overlay (e.g. SF=~/SCOT/hs_ws OVERLAY=~/SCOT/arena/scot_overlay_ws_hs
#   SCRIPTS=~/SCOT/hs_ws/harness/arena) without touching the main tree. CPUSET=<cpu list>: docker --cpuset-cpus. FG=1: run in the foreground
#   (no tmux window; the caller owns the window, e.g. post_queue.sh): blocks until the container ends, exit status = the job's.
#   OVERLAY_V11=<overlay workspace of SCOT v1.1> (only for `arena_scot_run.sh --frontend v11`; also for `job` containers that build it): mounted at /v11_ws; its src/umap is a symlink
#   into the v1.1 DOA git tree (e.g. ~/SCOT/arena/scot_overlay_ws_v11/src/umap -> ~/SCOT/v11_ws/src/DOA/src/umap), which is mounted read-only at its host path (plus its git dir for the build
#   stamp). /scot_ws (OVERLAY, v2 umap + mpc_nav with the bridge + planner) stays the base; /v11_ws is sourced on top only by the v1.1 roslaunch. Recorded in cmd.txt.
#   Build: `OVERLAY_V11=... arena_launch.sh job <id> 'OV=/v11_ws bash /scripts/build_overlay.sh'`.
#   RUNS_DIR=<dir> (default ~/SCOT/runs): where the run dir (cmd.txt, run.log, the run's data/) lives and what is mounted at /runs. The pilot uses RUNS_DIR=/data/scot_pilot/runs (the root disk of
#   omen is ~99% full). When RUNS_DIR is not the default, the container's scratch also goes under its sibling tmp/: SCOT_TMP_ROOT (default $(dirname RUNS_DIR)/tmp)/<run id>/{tmp,gazebo,ros}
#   is mounted at /tmp, ~/.gazebo and ~/.ros of the container (gzserver logs, rosbag temp, ROS home), so nothing large is written to the docker overlay on `/`; removed after the run.
#   VIDEOS_ROOT (default $(dirname RUNS_DIR)/videos for a non-default RUNS_DIR, else /data/scot_pilot/videos): mp4s of `--videos`.
# Every run dir gets t_launch.txt (epoch seconds when cmd.sh started; phase_times.json key docker_launch) and cpuset.txt.
set -euo pipefail
MODE=$1; R=$2; shift 2
# Host paths (2026-12-01): harness/scot.env (copy of harness/scot.env.example) or the file named by SCOT_ENV; variables already in the environment win.
# Without the file every default below is the lab layout (~/SCOT/...) that the paper's batch used.
CFG=${SCOT_ENV:-$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)/scot.env}; if [ -f "$CFG" ]; then . "$CFG"; fi
RUNS_DIR=${RUNS_DIR:-$HOME/SCOT/runs}; A=${ARENA_ROOT:-$HOME/SCOT/arena}; ARENA_WS=${ARENA_WS:-$A/ws}; L=$RUNS_DIR/$R; IMG=${IMG:-scot-arena:noetic}; RENDER=${RENDER:-cpu}
GD=${GPU_DISPLAY:-:1}; GX=${GPU_XAUTH:-/run/user/$(id -u)/gdm/Xauthority}
SF=${SF:-$HOME/SCOT/simulation_framework}; OVERLAY=${OVERLAY:-$A/scot_overlay_ws}; SCRIPTS=${SCRIPTS:-$A/docker}; [ "$MODE" = scot ] && SFM=${SF_MODE:-ro} || SFM=${SF_MODE:-rw}
# Provenance (A2): scot/job/xjob run only the scripts of the git tree that is mounted as SF. A copied scripts dir cannot be traced to a commit.
if [ "$MODE" != host ] && [ "$(readlink -f "$SCRIPTS")" != "$(readlink -f "$SF/harness/arena")" ]; then
  echo "REFUSED: SCRIPTS=$SCRIPTS ($(readlink -f "$SCRIPTS")) is not the harness/arena of SF=$SF ($(readlink -f "$SF/harness/arena")); runs start only from the git tree (unset SCRIPTS, or set it to \$SF/harness/arena)" >&2; exit 2
fi
[ -e "$L" ] && { echo "run dir exists: $L" >&2; exit 1; }
mkdir -p "$L"
# RENDER=gpu needs the host X server: if it (socket, cookie, connection) is unavailable fall back to cpu and say so (render.txt in the run dir)
RENDER_REQ=$RENDER; RENDER_WHY=""
if [ "$RENDER" = gpu ]; then
  if [ ! -S "/tmp/.X11-unix/X${GD#:}" ]; then RENDER_WHY="no X socket /tmp/.X11-unix/X${GD#:}"
  elif [ -z "$(XAUTHORITY=$GX xauth nlist $GD 2>/dev/null)" ]; then RENDER_WHY="no X cookie for $GD in $GX"
  elif ! XAUTHORITY=$GX DISPLAY=$GD timeout 10 xdpyinfo >/dev/null 2>&1; then RENDER_WHY="X server $GD does not accept the connection"; fi
  [ -n "$RENDER_WHY" ] && { RENDER=cpu; echo "RENDER=gpu unavailable ($RENDER_WHY): falling back to CPU render (xvfb/llvmpipe)" >&2; }
fi
{ echo "render=$RENDER"; echo "render_requested=$RENDER_REQ"; echo "gpu_display=$GD"; [ -n "$RENDER_WHY" ] && echo "fallback_reason=$RENDER_WHY"; true; } > "$L/render.txt"
XOPTS=""; [ "$RENDER" = gpu ] && XOPTS="-v /tmp/.X11-unix:/tmp/.X11-unix -v $L/.xauth:/tmp/.xauth:ro -e DISPLAY=$GD -e XAUTHORITY=/tmp/.xauth -e QT_X11_NO_MITSHM=1 -e SCOT_RENDER=gpu"
CMDQ=$(printf '%q ' "$@")
# CPUSET=<cpu list> (env): pin the container (docker --cpuset-cpus); default unset = no pinning (all CPUs). Recorded in cmd.txt via cmd.sh and in cpuset.txt.
CPUSET=${CPUSET:-}; CPUOPT=""; [ -n "$CPUSET" ] && CPUOPT="--cpuset-cpus $CPUSET"
echo "cpuset=${CPUSET:-all}" > "$L/cpuset.txt"
# A tree that is a git worktree (SF/.git and SF/src/DOA/.git are files pointing into the main repo's .git) needs that repo mounted (read-only, same host path)
# for the git calls inside the container (build stamp, tree_state.txt).
GITOPTS=""; for g in $SF $SF/src/DOA; do if [ -f "$g/.git" ]; then c=$(git -C $g rev-parse --git-common-dir 2>/dev/null || true); [ -n "$c" ] && [ -d "$c" ] && GITOPTS="$GITOPTS -v $c:$c:ro"; fi; done
# SCOT v1.1 overlay (OVERLAY_V11): overlay at /v11_ws, the v1.1 DOA tree (target of its src/umap symlink) read-only at its host path, its git dir too when the tree is a worktree
V11OPT=""; V11T=""
if [ -n "${OVERLAY_V11:-}" ] && [ -e "$OVERLAY_V11/src/umap" ]; then   # (not yet linked = not mounted: lets `job` build the main overlay first)
  V11T=$(git -C "$(readlink -f $OVERLAY_V11/src/umap)" rev-parse --show-toplevel)
  V11OPT="-v $OVERLAY_V11:/v11_ws -v $V11T:$V11T:ro -e V11_TREE=$V11T"
  if [ -f "$V11T/.git" ]; then c=$(git -C $V11T rev-parse --git-common-dir 2>/dev/null || true); [ -n "$c" ] && [ -d "$c" ] && V11OPT="$V11OPT -v $c:$c:ro"; fi
  # masktrack_node (switch 1) and the backbone dump (--v11-dump): FastSAM-s weights (the image's /home/patrick/FastSAM -> /home/user/FastSAM has no weights), transformers 4.56 (PYTHONPATH is set
  # only inside the v1.1 roslaunch, arena_scot_run.sh), DINOv3 weights, the appearance venv (dinov2 repo / weights, resnet50). Mounted only when the host dir exists (docker -v would create it as root).
  FW=${FASTSAM_WEIGHTS:-$HOME/FastSAM/weights}; [ -d "$FW" ] && V11OPT="$V11OPT -v $FW:/home/user/FastSAM/weights:ro"
  PL=${PYLIB_TF-/data/scot_pilot/pylib_tf456}; [ -n "$PL" ] && [ -d "$PL" ] && V11OPT="$V11OPT -v $PL:/pylib:ro"
  D3=${DINOV3_DIR-/data/dinov3_vits16}; [ -n "$D3" ] && [ -d "$D3" ] && V11OPT="$V11OPT -v $D3:/models/dinov3_vits16:ro"
  AV=${APPFEAT_VENV:-$HOME/SCOT/venvs/appfeat}; [ -d "$AV" ] && V11OPT="$V11OPT -v $AV:/venvs:ro"
fi
# skin meshes (not in git): host ~/SCOT/assets/skins -> /assets/skins read-only (skins/install_skins.sh); only when the dir exists (docker -v would create it as root)
SK=${SKINS_DIR:-$HOME/SCOT/assets/skins}; ASSETOPT=""; [ -d "$SK" ] && ASSETOPT="-v $SK:/assets/skins:ro"
# container scratch on the data disk when the runs are there (see the header)
TMPOPT=""; TMPD=""
if [ "$RUNS_DIR" != "$HOME/SCOT/runs" ] && [ "$MODE" != host ]; then
  TMPD=${SCOT_TMP_ROOT:-$(dirname "$RUNS_DIR")/tmp}/$R; mkdir -p "$TMPD/tmp" "$TMPD/gazebo" "$TMPD/ros" || { echo "cannot create $TMPD" >&2; exit 1; }
  TMPOPT="-v $TMPD/tmp:/tmp -v $TMPD/gazebo:/home/user/.gazebo -v $TMPD/ros:/home/user/.ros"
fi
# videos (arena_scot_run.sh --videos): host $VIDEOS_ROOT (default /data/scot_pilot_videos, NOT the small root disk) -> /videos; the run writes /videos/<run id>/{overview,robot}.mp4. Created as the user (docker -v would create it as root); recorded in cmd.txt.
VIDOPT=""; VIDEOS_ROOT=${VIDEOS_ROOT:-/data/scot_pilot/videos}
if [ "$MODE" = scot ] && [[ " $* " == *" --videos "* ]]; then mkdir -p "$VIDEOS_ROOT" && VIDOPT="-v $VIDEOS_ROOT:/videos" || { echo "cannot create $VIDEOS_ROOT" >&2; exit 1; }; fi
DOCKER="docker run --rm --init --name $R $CPUOPT $GITOPTS --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all -e RUN_DIR=/runs/$R \
 -v $ARENA_WS:/ws -v $OVERLAY:/scot_ws -v $SF:$SF:$SFM -e SF=$SF -e PYTHONDONTWRITEBYTECODE=1 -e VIDEOS_HOST_ROOT=$VIDEOS_ROOT -v $RUNS_DIR:/runs -v $SCRIPTS:/scripts:ro -v $SF/harness/docker:/docker:ro -v ${CLIP_CACHE:-$HOME/.cache/clip}:/home/user/.cache/clip:ro $ASSETOPT $V11OPT $VIDOPT $TMPOPT -w /ws $XOPTS $IMG"
case $MODE in
  host) printf '#!/usr/bin/env bash\ncd %s\nbash -c %q\n' "$SCRIPTS" "$*" > "$L/cmd.sh" ;;
  job)  printf '#!/usr/bin/env bash\n%s bash -c %q\n' "$DOCKER" "$*" > "$L/cmd.sh" ;;
  xjob) printf '#!/usr/bin/env bash\n%s xvfb-run -a -s "-screen 0 1280x1024x24" bash -c %q\n' "$DOCKER" "$*" > "$L/cmd.sh" ;;
  scot) if [ "$RENDER" = gpu ]; then
          printf '#!/usr/bin/env bash\n# RENDER=gpu: host X server %s (NVIDIA GLX), cookie copy with wildcard host\nXAUTHORITY=%s xauth nlist %s | sed -e "s/^..../ffff/" | XAUTHORITY= xauth -f %s/.xauth nmerge - ; chmod 600 %s/.xauth\n%s bash /scripts/arena_scot_run.sh %s --out-root /runs/%s/data\nRC=$?; rm -f %s/.xauth; exit $RC\n' "$GD" "$GX" "$GD" "$L" "$L" "$DOCKER" "$*" "$R" "$L" > "$L/cmd.sh"
        else
          printf '#!/usr/bin/env bash\n%s xvfb-run -a -s "-screen 0 1280x1024x24" bash /scripts/arena_scot_run.sh %s --out-root /runs/%s/data\n' "$DOCKER" "$*" "$R" > "$L/cmd.sh"
        fi ;;
  *) echo "mode must be host|job|xjob|scot" >&2; exit 2 ;;
esac
AR=$ARENA_WS/src/arena/arena-rosnav
DOA=$SF/src/DOA
{ cat "$L/cmd.sh"; echo "arena-rosnav $(git -C $AR rev-parse HEAD 2>/dev/null)";
  echo "image $(docker images -q $IMG 2>/dev/null)";
  echo "sf $(git -C $SF rev-parse HEAD 2>/dev/null) doa $(git -C $DOA rev-parse HEAD 2>/dev/null) planner $(cat $SF/.planner_config 2>/dev/null) sf_mount=$SFM";
  echo "--- git status --porcelain (simulation_framework tree, the code that is built and run)"; git -C $SF status --porcelain 2>/dev/null; echo "--- git status --porcelain (DOA submodule)"; git -C $DOA status --porcelain 2>/dev/null;
  echo "runs_dir: $RUNS_DIR (run dir $L; container /runs)"; [ -n "$TMPD" ] && echo "container scratch (/tmp, ~/.gazebo, ~/.ros): $TMPD (removed after the run)";
  [ -n "$VIDOPT" ] && echo "videos: $VIDEOS_ROOT/$R/{overview,robot}.mp4 (+ .csv frame/sim time; run dir videos.txt)";
  echo "overrides: SF=$SF OVERLAY=$OVERLAY SCRIPTS=$SCRIPTS CPUSET=${CPUSET:-all} FG=${FG:-0} RENDER=$RENDER IMG=$IMG OVERLAY_V11=${OVERLAY_V11:-}";
  if [ -n "$V11T" ]; then echo "--- SCOT v1.1 tree $V11T: $(git -C $V11T rev-parse HEAD) status:"; git -C $V11T status --porcelain; echo "--- v1.1 overlay BUILT_FROM.txt"; cat $OVERLAY_V11/BUILT_FROM.txt 2>/dev/null || echo "MISSING"; fi;
  echo "--- overlay BUILT_FROM.txt (what the overlay binaries were built from)"; cat $OVERLAY/BUILT_FROM.txt 2>/dev/null || echo "MISSING";
  echo "--- harness = $SF/harness at the sf sha above (/scripts = $SCRIPTS -> $(readlink -f $SCRIPTS))"; echo "--- git status --porcelain (arena-rosnav)"; git -C $AR status --porcelain 2>/dev/null; } > "$L/cmd.txt"
# scot mode: the overlay binaries must have been built from the build inputs (C/C++ sources, CMake, msgs, generated solver, planner config) as they are now.
# Python nodes and the harness scripts run live from the tree and are not part of the stamp. Mismatch: exit 2 before docker starts.
if [ "$MODE" = scot ]; then
  STAMP_SH=$SCRIPTS/overlay_stamp.sh
  CUR=$(SF=$SF bash "$STAMP_SH" "$OVERLAY") || { echo "overlay_stamp.sh failed for $OVERLAY" >&2; exit 2; }
  BUILT="$(sed -n 's/^stamp: //p' $OVERLAY/BUILT_FROM.txt 2>/dev/null || true)"
  if [ "$CUR" != "$BUILT" ]; then
    echo "STALE_OVERLAY: build inputs of $OVERLAY are [$CUR], overlay was built from [$BUILT]" | tee "$L/STALE_OVERLAY" >&2
    echo "rebuild: bash $SF/harness/build_overlays.sh   (or: arena_launch.sh job <id> 'cd /scot_ws && bash /scripts/build_overlay.sh')" >&2; { cat "$L/STALE_OVERLAY"; echo "EXIT=2"; } > "$L/run.log"; exit 2
  fi
  if [ -n "$V11T" ]; then
    CUR11=$(env -u SF bash "$STAMP_SH" "$OVERLAY_V11") || { echo "overlay_stamp.sh failed for $OVERLAY_V11" >&2; exit 2; }
    BUILT11="$(sed -n 's/^stamp: //p' $OVERLAY_V11/BUILT_FROM.txt 2>/dev/null || true)"
    if [ "$CUR11" != "$BUILT11" ]; then
      echo "STALE_OVERLAY_V11: build inputs of $OVERLAY_V11 are [$CUR11], overlay was built from [$BUILT11]" | tee "$L/STALE_OVERLAY_V11" >&2
      echo "rebuild: bash $SF/harness/build_overlays.sh   (or: OVERLAY_V11=$OVERLAY_V11 arena_launch.sh job <id> 'OV=/v11_ws bash /scripts/build_overlay.sh')" >&2; { cat "$L/STALE_OVERLAY_V11"; echo "EXIT=2"; } > "$L/run.log"; exit 2
    fi
  fi
fi
[ -n "$(git -C $SF status --porcelain; git -C $DOA status --porcelain)" ] && echo "WORKTREE_DIRTY" > "$L/WORKTREE_DIRTY"
sed -i "1a date +%s.%N > $L/t_launch.txt" "$L/cmd.sh"
[ -n "$TMPD" ] && sed -i "1a trap 'rm -rf $TMPD' EXIT   # container scratch of this run (created by arena_launch.sh)" "$L/cmd.sh"   # epoch of the container launch (phase_times.json docker_launch)
if [ "${FG:-0}" = 1 ]; then   # foreground: no tmux window, same cmd.txt + run.log
  set +e; bash -o pipefail -c "bash $L/cmd.sh 2>&1 | tee $L/run.log"; RC=$?; echo EXIT=$RC | tee -a "$L/run.log"; exit $RC
fi
TS=${TMUX_SESSION:-scot}; tmux has-session -t "$TS" 2>/dev/null || tmux new-session -d -s "$TS" -n idle
W=$(tmux new-window -d -P -F '#{window_id}' -t "$TS:" -n "$R"); tmux set-option -t "$W" remain-on-exit on
tmux send-keys -t "$W" "cd $L; bash -o pipefail -c 'bash $L/cmd.sh 2>&1 | tee $L/run.log'; echo EXIT=\$? | tee -a $L/run.log" C-m
echo "launched $R (window $W)"
