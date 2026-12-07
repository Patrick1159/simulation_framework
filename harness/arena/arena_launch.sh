#!/usr/bin/env bash
# Launch a job in the tmux session $TMUX_SESSION (scot.env), one window per run, with cmd.txt + run.log in $RUNS_DIR/<run-id>/.
#   arena_launch.sh host <run-id> <command...>   # command on the host (e.g. docker build), cwd $SF/harness/arena
#   arena_launch.sh job  <run-id> <command...>   # command inside scot-arena:noetic (cwd /ws), no X
#   arena_launch.sh xjob <run-id> <command...>   # same, wrapped in xvfb-run (Gazebo cameras need an X context)
#   arena_launch.sh scot <run-id> <arena_scot_run.sh args...>   # SCOT closed loop in Arena (xvfb), --out-root /runs/<run-id>/data is appended
#       world/map/lighting: ... --map arena_corridor [--lighting arena_default|dark|lit|lit_shadows]
#       RENDER=gpu (env, scot mode): Gazebo cameras render on the host GPU through the host X server (GPU_DISPLAY=:1, GPU_XAUTH=cookie file;
#       a wildcard-host COPY of the cookie is made in the run dir and removed afterwards; nothing on the host is reconfigured); default RENDER=cpu = xvfb/llvmpipe (the parallel driver defaults to gpu for non-formal queues). If the host display is unavailable RENDER=gpu falls back to cpu; the run dir's render.txt says which.
#       (recorded in cmd.sh/cmd.txt and in the run dir: world_info.json, map_check.json, planning_metrics.json)
# Host paths come from harness/scot.env (copy of harness/scot.env.example) or the file named by SCOT_ENV; it is REQUIRED (no built-in defaults), variables
# already in the environment win. Inside the container: workspace /ws ($ARENA_WS), the ONE overlay workspace /scot_ws ($OVERLAY, extends /ws/devel), runs /runs
# ($RUNS_DIR), these scripts /scripts (= $SF/harness/arena of the mounted tree, read-only), harness/docker =
# /docker, the tree's harness/docker mounted read-only), RUN_DIR=/runs/<run-id>.
# The simulation_framework git tree is mounted at its HOST path ($SF; the overlay's src/* are symlinks into it, SYSTEM_CONFIG_PATH(__FILE__) resolves there):
# read-only for `scot` runs, read-write for job/xjob/host (solver generation, overlay build) unless SF_MODE=ro|rw. Runs start only from the git tree ($SF/harness/arena).
# To test a code snapshot in a separate tree: SF=<tree> OVERLAY=<overlay built from it> (all recorded in cmd.txt). CPUSET=<cpu list>: docker --cpuset-cpus. FG=1: run in the
# foreground (no tmux window; the caller owns the window, e.g. post_queue.sh): blocks until the container ends, exit status = the job's.
#   SCOT_TREE=<SCOT tree> (scot.env, required): the method (packages umap = SCOT front end, scot_static = static channel), mounted READ-ONLY at its host path in
#   every mode (the overlay's src/umap and src/scot_static are symlinks into it; every front end uses scot_static's umap_extract), plus its git dir when it is
#   a worktree; -e SCOT_TREE. Its sha and dirty state go into cmd.txt (`scot <sha>`, next to the trees.lock commit). The FastSAM weights and the appearance
#   venv (SCOT front end) are mounted when their host dirs exist. OVERLAY_V11 / SCOT_FE (the separate SCOT overlay until 2026-12-03) still set: exit 2.
#   scot mode refuses an overlay with a link outside $SF and $SCOT_TREE (it would dangle in the container: rebuild with build_overlays.sh).
#   RUNS_DIR: where the run dir (cmd.txt, run.log, the run's data/) lives and what is mounted at /runs. The container's scratch goes under the sibling tmp/ ($(dirname RUNS_DIR)/tmp/<run id>/{tmp,gazebo,ros},
#   mounted at /tmp, ~/.gazebo and ~/.ros of the container: gzserver logs, rosbag temp, ROS home), so nothing large is written to the docker overlay on `/`; removed after the run.
#   VIDEOS_ROOT: mp4s of `--videos`.
# Every run dir gets t_launch.txt (epoch seconds when cmd.sh started; phase_times.json key docker_launch) and cpuset.txt.
set -euo pipefail
MODE=$1; R=$2; shift 2
CFG=${SCOT_ENV:-$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)/scot.env}
[ -f "$CFG" ] || { echo "missing $CFG: copy harness/scot.env.example to harness/scot.env and edit (or set SCOT_ENV)" >&2; exit 2; }
. "$CFG"
[ -n "${OVERLAY_V11:-}${SCOT_FE:-}" ] && { echo "OVERLAY_V11 / SCOT_FE were removed on 2026-12-03 (one overlay, one SCOT tree): delete them from $CFG and set SCOT_TREE (see harness/scot.env.example)" >&2; exit 2; }
SCOT_TREE=${SCOT_TREE:?SCOT_TREE (scot.env)}; [ -d "$SCOT_TREE/src" ] || { echo "SCOT_TREE=$SCOT_TREE is not a SCOT tree (no src/): harness/fetch_trees.sh" >&2; exit 2; }
RUNS_DIR=${RUNS_DIR:?RUNS_DIR (scot.env)}; ARENA_WS=${ARENA_WS:?ARENA_WS (scot.env)}; IMG=${IMG:?IMG (scot.env)}; RENDER=${RENDER:?RENDER (scot.env)}; L=$RUNS_DIR/$R
SF=${SF:?SF (scot.env)}; OVERLAY=${OVERLAY:?OVERLAY (scot.env)}; SCRIPTS=$SF/harness/arena; [ "$MODE" = scot ] && SFM=${SF_MODE:-ro} || SFM=${SF_MODE:-rw}
if [ "$RENDER" = gpu ]; then GD=${GPU_DISPLAY:?GPU_DISPLAY (scot.env, RENDER=gpu)}; GX=${GPU_XAUTH:?GPU_XAUTH (scot.env, RENDER=gpu)}; else GD=${GPU_DISPLAY:-}; GX=${GPU_XAUTH:-}; fi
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
# A tree that is a git worktree (SF/.git or SCOT_TREE/.git is a file pointing into the main repo's .git) needs that repo mounted (read-only, same host path)
# for the git calls inside the container (BUILT_FROM.txt, tree_state.txt).
GITOPTS=""; for g in $SF $SCOT_TREE; do if [ -f "$g/.git" ]; then c=$(git -C $g rev-parse --git-common-dir 2>/dev/null || true); [ -n "$c" ] && [ -d "$c" ] && GITOPTS="$GITOPTS -v $c:$c:ro"; fi; done
# the SCOT tree (target of the overlay's umap / scot_static links) read-only at its host path; its git dir is in GITOPTS above
SCOTOPT="-v $SCOT_TREE:$SCOT_TREE:ro -e SCOT_TREE=$SCOT_TREE"
# SCOT front end (masktrack_node): FastSAM-s weights (the image's /home/patrick/FastSAM -> /home/user/FastSAM has no weights), the appearance venv (dinov2 repo / weights, resnet50).
# Mounted only when the host dir exists (docker -v would create it as root).
FW=${FASTSAM_WEIGHTS:?FASTSAM_WEIGHTS (scot.env)}; [ -d "$FW" ] && SCOTOPT="$SCOTOPT -v $FW:/home/user/FastSAM/weights:ro"
AV=${APPFEAT_VENV:?APPFEAT_VENV (scot.env)}; [ -d "$AV" ] && SCOTOPT="$SCOTOPT -v $AV:/venvs:ro"
# skin meshes (not in git): host $SKINS_DIR -> /assets/skins read-only (skins/install_skins.sh); only when the dir exists (docker -v would create it as root)
SK=${SKINS_DIR:?SKINS_DIR (scot.env)}; ASSETOPT=""; [ -d "$SK" ] && ASSETOPT="-v $SK:/assets/skins:ro"
# real-robot bags (harness/realbag): host $REALBAG_DIR (<bag>.bag + gt/) -> /bags read-only; only when set and the dir exists
RB=${REALBAG_DIR:-}; [ -n "$RB" ] && [ -d "$RB" ] && ASSETOPT="$ASSETOPT -v $RB:/bags:ro"
# container scratch next to the runs (see the header)
TMPOPT=""; TMPD=""
if [ "$MODE" != host ]; then
  TMPD=$(dirname "$RUNS_DIR")/tmp/$R; mkdir -p "$TMPD/tmp" "$TMPD/gazebo" "$TMPD/ros" || { echo "cannot create $TMPD" >&2; exit 1; }
  TMPOPT="-v $TMPD/tmp:/tmp -v $TMPD/gazebo:/home/user/.gazebo -v $TMPD/ros:/home/user/.ros"
  # Python bytecode cache shared by all runs (the source trees are mounted read-only, and most packages of the image carry no bytecode: without it every
  # process compiles what it imports, 0.4 s for the metrics alone). A module is recompiled when its source changes (mtime, size).
  PYC=$(dirname "$RUNS_DIR")/pycache; mkdir -p "$PYC" && TMPOPT="$TMPOPT -v $PYC:/pycache -e PYTHONPYCACHEPREFIX=/pycache"
fi
# videos (arena_scot_run.sh --videos): host $VIDEOS_ROOT -> /videos; the run writes /videos/<run id>/{overview,robot}.mp4. Created as the user (docker -v would create it as root); recorded in cmd.txt.
VIDOPT=""
if [ "$MODE" = scot ] && [[ " $* " == *" --videos "* ]]; then VIDEOS_ROOT=${VIDEOS_ROOT:?VIDEOS_ROOT (scot.env)}; mkdir -p "$VIDEOS_ROOT" && VIDOPT="-v $VIDEOS_ROOT:/videos" || { echo "cannot create $VIDEOS_ROOT" >&2; exit 1; }; fi
DOCKER="docker run --rm --init --name $R $CPUOPT $GITOPTS --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all -e RUN_DIR=/runs/$R \
 -v $ARENA_WS:/ws -v $OVERLAY:/scot_ws -v $SF:$SF:$SFM -e SF=$SF -e VIDEOS_HOST_ROOT=${VIDEOS_ROOT:-} -v $RUNS_DIR:/runs -v $SCRIPTS:/scripts:ro -v $SF/harness/docker:/docker:ro -v ${CLIP_CACHE:?CLIP_CACHE (scot.env)}:/home/user/.cache/clip:ro $ASSETOPT $SCOTOPT $VIDOPT $TMPOPT -w /ws $XOPTS $IMG"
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
SCOT_LOCK=$(awk '$1=="scot"{print $3}' $SF/harness/trees.lock 2>/dev/null)
{ cat "$L/cmd.sh"; echo "arena-rosnav $(git -C $AR rev-parse HEAD 2>/dev/null)";
  echo "image $(docker images -q $IMG 2>/dev/null)";
  echo "sf $(git -C $SF rev-parse HEAD 2>/dev/null) scot $(git -C $SCOT_TREE rev-parse HEAD 2>/dev/null) planner $(cat $SF/.planner_config 2>/dev/null) sf_mount=$SFM";
  echo "scot_tree $SCOT_TREE (trees.lock scot ${SCOT_LOCK:-none})";
  echo "--- git status --porcelain (simulation_framework tree, the code that is built and run)"; git -C $SF status --porcelain 2>/dev/null; echo "--- git status --porcelain (SCOT tree)"; git -C $SCOT_TREE status --porcelain 2>/dev/null;
  echo "runs_dir: $RUNS_DIR (run dir $L; container /runs)"; [ -n "$TMPD" ] && echo "container scratch (/tmp, ~/.gazebo, ~/.ros): $TMPD (removed after the run)";
  [ -n "$VIDOPT" ] && echo "videos: $VIDEOS_ROOT/$R/{overview,robot}.mp4 (+ .csv frame/sim time; run dir videos.txt)";
  echo "overrides: SF=$SF OVERLAY=$OVERLAY SCRIPTS=$SCRIPTS CPUSET=${CPUSET:-all} FG=${FG:-0} RENDER=$RENDER IMG=$IMG SCOT_TREE=$SCOT_TREE REALBAG_DIR=${REALBAG_DIR:-}";
  echo "--- overlay BUILT_FROM.txt (what the overlay binaries were built from)"; cat $OVERLAY/BUILT_FROM.txt 2>/dev/null || echo "MISSING";
  echo "--- harness = $SF/harness at the sf sha above (/scripts = $SCRIPTS -> $(readlink -f $SCRIPTS))"; echo "--- git status --porcelain (arena-rosnav)"; git -C $AR status --porcelain 2>/dev/null; } > "$L/cmd.txt"
# scot mode: the overlay binaries must have been built from the build inputs (C/C++ sources, CMake, msgs, generated solver, planner config) of both trees as they
# are now. Python nodes and the harness scripts run live from the trees and are not part of the stamp. Mismatch: exit 2 before docker starts.
if [ "$MODE" = scot ]; then
  for l in "$OVERLAY"/src/*; do   # every package link must point into one of the two mounted trees (else it dangles in the container)
    t=$(readlink "$l" || true)
    case $t in "$SF"/*|"$SCOT_TREE"/*) ;; *) echo "OVERLAY_LINK: $l -> ${t:-not a link} is outside SF=$SF and SCOT_TREE=$SCOT_TREE; rebuild: bash $SF/harness/build_overlays.sh" | tee "$L/OVERLAY_LINK" >&2
        { cat "$L/OVERLAY_LINK"; echo "EXIT=2"; } > "$L/run.log"; exit 2;; esac
  done
  STAMP_SH=$SCRIPTS/overlay_stamp.sh
  CUR=$(SF=$SF bash "$STAMP_SH" "$OVERLAY") || { echo "overlay_stamp.sh failed for $OVERLAY" >&2; exit 2; }
  BUILT="$(sed -n 's/^stamp: //p' $OVERLAY/BUILT_FROM.txt 2>/dev/null || true)"
  if [ "$CUR" != "$BUILT" ]; then
    echo "STALE_OVERLAY: build inputs of $OVERLAY are [$CUR], overlay was built from [$BUILT]" | tee "$L/STALE_OVERLAY" >&2
    echo "rebuild: bash $SF/harness/build_overlays.sh   (or: arena_launch.sh job <id> 'cd /scot_ws && bash /scripts/build_overlay.sh')" >&2; { cat "$L/STALE_OVERLAY"; echo "EXIT=2"; } > "$L/run.log"; exit 2
  fi
fi
sed -i "1a date +%s.%N > $L/t_launch.txt" "$L/cmd.sh"
[ -n "$TMPD" ] && sed -i "1a trap 'rm -rf $TMPD' EXIT   # container scratch of this run (created by arena_launch.sh)" "$L/cmd.sh"   # epoch of the container launch (phase_times.json docker_launch)
if [ "${FG:-0}" = 1 ]; then   # foreground: no tmux window, same cmd.txt + run.log
  set +e; bash -o pipefail -c "bash $L/cmd.sh 2>&1 | tee $L/run.log"; RC=$?; echo EXIT=$RC | tee -a "$L/run.log"; exit $RC
fi
TS=${TMUX_SESSION:-scot}; tmux has-session -t "$TS" 2>/dev/null || tmux new-session -d -s "$TS" -n idle
W=$(tmux new-window -d -P -F '#{window_id}' -t "$TS:" -n "$R"); tmux set-option -t "$W" remain-on-exit on
tmux send-keys -t "$W" "cd $L; bash -o pipefail -c 'bash $L/cmd.sh 2>&1 | tee $L/run.log'; echo EXIT=\$? | tee -a $L/run.log" C-m
echo "launched $R (window $W)"
