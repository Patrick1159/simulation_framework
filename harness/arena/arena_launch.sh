#!/usr/bin/env bash
# Launch a job in tmux session `scot`, one window per run, with cmd.txt + run.log in ~/SCOT/runs/<run-id>/.
#   arena_launch.sh host <run-id> <command...>   # command on the host (e.g. docker build), cwd ~/SCOT/arena/docker
#   arena_launch.sh job  <run-id> <command...>   # command inside scot-arena:noetic (cwd /ws), no X
#   arena_launch.sh xjob <run-id> <command...>   # same, wrapped in xvfb-run (Gazebo cameras need an X context)
#   arena_launch.sh scot <run-id> <arena_scot_run.sh args...>   # SCOT closed loop in Arena (xvfb), --out-root /runs/<run-id>/data is appended
#       world/map/lighting: ... --map arena_corridor [--world NAME|PATH] [--lighting arena_default|dark|lit|lit_shadows] [--scenario-json PATH]
#       (all recorded in cmd.sh/cmd.txt and in the run dir: world_info.json, map_check.json, planning_metrics.json)
# Inside the container: workspace /ws (~/SCOT/arena/ws), SCOT overlay workspace /scot_ws (~/SCOT/arena/scot_overlay_ws, extends /ws/devel), runs /runs, these scripts /scripts (= ~/SCOT/arena/docker -> the tree's harness/arena, flat names are relative symlinks inside it; select_planner.sh -> ../docker/ = /docker, the tree's harness/docker mounted read-only), RUN_DIR=/runs/<run-id>.
# The simulation_framework git tree is mounted at its HOST path ($SF = ~/SCOT/simulation_framework; the overlay's src/* are symlinks into it,
# SYSTEM_CONFIG_PATH(__FILE__) resolves there): read-only for `scot` runs, read-write for job/xjob/host (solver generation, overlay build) unless SF_MODE=ro|rw.
set -euo pipefail
MODE=$1; R=$2; shift 2
A=$HOME/SCOT/arena; L=$HOME/SCOT/runs/$R; IMG=${IMG:-scot-arena:noetic}
SF=$HOME/SCOT/simulation_framework; [ "$MODE" = scot ] && SFM=${SF_MODE:-ro} || SFM=${SF_MODE:-rw}
[ -e "$L" ] && { echo "run dir exists: $L" >&2; exit 1; }
mkdir -p "$L"
CMDQ=$(printf '%q ' "$@")
DOCKER="docker run --rm --init --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all -e RUN_DIR=/runs/$R \
 -v $A/ws:/ws -v $A/scot_overlay_ws:/scot_ws -v $SF:$SF:$SFM -e SF=$SF -e PYTHONDONTWRITEBYTECODE=1 -v $HOME/SCOT/runs:/runs -v $A/docker:/scripts:ro -v $SF/harness/docker:/docker:ro -v $HOME/.cache/clip:/home/user/.cache/clip:ro -w /ws $IMG"
case $MODE in
  host) printf '#!/usr/bin/env bash\ncd %s/docker\nbash -c %q\n' "$A" "$*" > "$L/cmd.sh" ;;
  job)  printf '#!/usr/bin/env bash\n%s bash -c %q\n' "$DOCKER" "$*" > "$L/cmd.sh" ;;
  xjob) printf '#!/usr/bin/env bash\n%s xvfb-run -a -s "-screen 0 1280x1024x24" bash -c %q\n' "$DOCKER" "$*" > "$L/cmd.sh" ;;
  scot) printf '#!/usr/bin/env bash\n%s xvfb-run -a -s "-screen 0 1280x1024x24" bash /scripts/arena_scot_run.sh %s --out-root /runs/%s/data\n' "$DOCKER" "$*" "$R" > "$L/cmd.sh" ;;
  *) echo "mode must be host|job|xjob|scot" >&2; exit 2 ;;
esac
AR=$A/ws/src/arena/arena-rosnav
DOA=$SF/src/DOA
{ cat "$L/cmd.sh"; echo "arena-rosnav $(git -C $AR rev-parse HEAD 2>/dev/null)";
  echo "image $(docker images -q $IMG 2>/dev/null)";
  echo "sf $(git -C $SF rev-parse HEAD 2>/dev/null) doa $(git -C $DOA rev-parse HEAD 2>/dev/null) planner $(cat $SF/.planner_config 2>/dev/null) sf_mount=$SFM";
  echo "--- git status --porcelain (simulation_framework tree, the code that is built and run)"; git -C $SF status --porcelain 2>/dev/null; echo "--- git status --porcelain (DOA submodule)"; git -C $DOA status --porcelain 2>/dev/null;
  echo "--- overlay BUILT_FROM.txt (what the overlay binaries were built from)"; cat $A/scot_overlay_ws/BUILT_FROM.txt 2>/dev/null || echo "MISSING";
  echo "--- harness = $SF/harness at the sf sha above (~/SCOT/arena/docker -> $(readlink $A/docker))"; echo "--- git status --porcelain (arena-rosnav)"; git -C $AR status --porcelain 2>/dev/null; } > "$L/cmd.txt"
# the overlay must have been built from exactly the tree that is mounted now
CUR="$(git -C $SF rev-parse HEAD) $(git -C $DOA rev-parse HEAD) $( (git -C $SF status --porcelain; git -C $DOA status --porcelain) | md5sum | cut -c1-12)"
BUILT="$(sed -n 's/^stamp: //p' $A/scot_overlay_ws/BUILT_FROM.txt 2>/dev/null || true)"
if [ "$MODE" = scot ] && [ "$CUR" != "$BUILT" ]; then echo "STALE_OVERLAY: tree is [$CUR], overlay built from [$BUILT]" | tee "$L/STALE_OVERLAY" >&2; echo "(rebuild: arena_launch.sh job <id> 'bash /scripts/build_overlay.sh'; run continues)" >&2; fi
[ -n "$(git -C $SF status --porcelain; git -C $DOA status --porcelain)" ] && echo "WORKTREE_DIRTY" > "$L/WORKTREE_DIRTY"
tmux has-session -t scot 2>/dev/null || tmux new-session -d -s scot -n idle
W=$(tmux new-window -d -P -F '#{window_id}' -t scot -n "$R"); tmux set-option -t "$W" remain-on-exit on
tmux send-keys -t "$W" "cd $L; bash -o pipefail -c 'bash $L/cmd.sh 2>&1 | tee $L/run.log'; echo EXIT=\$? | tee -a $L/run.log" C-m
echo "launched $R (window $W)"
