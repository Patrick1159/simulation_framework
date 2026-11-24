#!/usr/bin/env bash
# Launch a container job in tmux session `scot`, one window per run, with cmd.txt + run.log in ~/SCOT/runs/<run-id>/.
#   launch_run.sh exp <run-id> <run_avoidance_exp.sh args...>   # experiment harness (headless, xvfb)
#   launch_run.sh job <run-id> <command...>                     # any command inside the container (cwd /ws)
# Inside the container: workspace /ws, runs /runs, these scripts /scripts, RUN_DIR=/runs/<run-id>.
set -euo pipefail
MODE=$1; R=$2; shift 2
WS=$HOME/SCOT/simulation_framework; L=$HOME/SCOT/runs/$R
[ -e "$L" ] && { echo "run dir exists: $L" >&2; exit 1; }
mkdir -p "$L"
if [ -n "$(git -C $WS status --porcelain --ignore-submodules=all)$(git -C $WS/src/DOA status --porcelain)" ]; then
  echo "WARNING: $WS has uncommitted changes; the sha in cmd.txt does not reproduce this run. Sync code with scot_snap.sh." >&2
  echo "dirty" > "$L/WORKTREE_DIRTY"
fi
DOCKER="docker run --rm --init --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all -e RUN_DIR=/runs/$R \
 -v $WS:/ws -v $HOME/SCOT/runs:/runs -v $HOME/SCOT/docker:/scripts:ro \
 -v $HOME/FastSAM/weights:/home/user/FastSAM/weights -v $HOME/.cache/clip:/home/user/.cache/clip -w /ws scot:noetic"
case $MODE in
  exp) INNER="xvfb-run -a -s '-screen 0 1280x1024x24' bash /ws/src/exp/scripts/run_avoidance_exp.sh $* --gui false --use-rviz false --out-root /runs/$R/data" ;;
  job) INNER="xvfb-run -a -s '-screen 0 1280x1024x24' bash -c '$*'" ;;
  *) echo "mode must be exp or job" >&2; exit 2 ;;
esac
printf '#!/usr/bin/env bash\n%s %s\n' "$DOCKER" "$INNER" > "$L/cmd.sh"
{ cat "$L/cmd.sh"; echo "sf  $(git -C $WS rev-parse HEAD) $(git -C $WS branch --show-current)";
  echo "doa $(git -C $WS/src/DOA rev-parse HEAD)"; echo "planner $(cat $WS/.planner_config 2>/dev/null || echo lmpcc_goal-v1)";
  echo "image $(docker images -q scot:noetic)"; echo "--- git status"; git -C $WS status --porcelain; } > "$L/cmd.txt"
tmux has-session -t scot 2>/dev/null || tmux new-session -d -s scot -n idle
# Target the new window by its unique id (window names can repeat across runs).
W=$(tmux new-window -d -P -F '#{window_id}' -t scot: -n "$R"); tmux set-option -t "$W" remain-on-exit on
tmux send-keys -t "$W" "bash -o pipefail -c 'bash $L/cmd.sh 2>&1 | tee $L/run.log'; echo EXIT=\$? | tee -a $L/run.log" C-m
echo "launched $R"
