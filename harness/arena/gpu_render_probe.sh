#!/usr/bin/env bash
# gpu_render_probe.sh (host side, omen): bring up ONE Arena world (arena_world_probe.sh: Gazebo + scot_disc RGB-D, two static test pedestrians,
# no SCOT stack) with a chosen Gazebo render backend and record, per camera-subscription phase, RTF, image rates, container CPU cores, GPU
# util / memory (host sampler, joined by wall time in render_probe_report.py), plus the raw RGB / depth frame (rgb.npy / depth.npy).
#   gpu_render_probe.sh <run-id> cpu|gpu [--map M] [--scene /scripts/scenes/S.yaml] [--lighting P] [--phase-secs N]
# cpu = xvfb-run (llvmpipe, what every run used so far).  gpu = the host's own X server (default DISPLAY :1, the NVIDIA GLX server of the
#   desktop session of this user) reached through /tmp/.X11-unix + a COPY of its cookie made wildcard-host (so the container's other hostname
#   is accepted); no X/driver configuration is changed, the cookie copy is deleted when the container ends. Gazebo's ogre render window is
#   then a GLX context of the NVIDIA driver (libGLX_nvidia injected by the nvidia container runtime), not llvmpipe.
#   GPU_DISPLAY=:1  GPU_XAUTH=/run/user/1000/gdm/Xauthority  override the display / cookie.
# Env: TREE=<dir mounted as /scripts> (default ~/SCOT/arena/docker); IMG=scot-arena:noetic.
# Output: ~/SCOT/runs/<run-id>/{cmd.txt,cmd.sh,run.log,sampler.csv,gpu_procs.txt,data/probe_<map>_<lighting>/{probe.json,rgb.npy,depth.npy,...}}
set -euo pipefail
R=$1; BACKEND=$2; shift 2
case $BACKEND in cpu|gpu) ;; *) echo "backend must be cpu|gpu" >&2; exit 2;; esac
MAP=arena_hospital_small; SCENE=/scripts/scenes/arena_cross_arena_hospital_small_v1.2_A.yaml; LIGHT=lit; PHASE=10
while [[ $# -gt 0 ]]; do case "$1" in --map) MAP=$2; shift 2;; --scene) SCENE=$2; shift 2;; --lighting) LIGHT=$2; shift 2;; --phase-secs) PHASE=$2; shift 2;; *) echo "unknown arg $1" >&2; exit 2;; esac; done
A=$HOME/SCOT/arena; L=$HOME/SCOT/runs/$R; IMG=${IMG:-scot-arena:noetic}; SF=$HOME/SCOT/simulation_framework; TREE=${TREE:-$A/docker}
GD=${GPU_DISPLAY:-:1}; GX=${GPU_XAUTH:-/run/user/$(id -u)/gdm/Xauthority}
[ -e "$L" ] && { echo "run dir exists: $L" >&2; exit 1; }
mkdir -p "$L"
BASE="docker run --rm --init --name $R --gpus all --ipc=host -e NVIDIA_DRIVER_CAPABILITIES=all -e RUN_DIR=/runs/$R -v $A/ws:/ws -v $A/scot_overlay_ws:/scot_ws \
 -v $SF:$SF:ro -e SF=$SF -e PYTHONDONTWRITEBYTECODE=1 -v $HOME/SCOT/runs:/runs -v $TREE:/scripts:ro -v $SF/harness/docker:/docker:ro -w /ws"
PROBE="bash /scripts/arena_world_probe.sh --scene $SCENE --map $MAP --lighting $LIGHT --phase-secs $PHASE --save-raw --out-root /runs/$R/data"
if [ "$BACKEND" = cpu ]; then
  RUN="$BASE $IMG xvfb-run -a -s '-screen 0 1280x1024x24' $PROBE"; PRE=":"; POST=":"
else
  PRE="XAUTHORITY=$GX xauth nlist $GD | sed -e 's/^..../ffff/' | XAUTHORITY= xauth -f $L/.xauth nmerge - ; chmod 600 $L/.xauth"
  POST="rm -f $L/.xauth"
  RUN="$BASE -v /tmp/.X11-unix:/tmp/.X11-unix -v $L/.xauth:/tmp/.xauth:ro -e DISPLAY=$GD -e XAUTHORITY=/tmp/.xauth -e QT_X11_NO_MITSHM=1 $IMG $PROBE"
fi
cat > "$L/cmd.sh" <<SH
#!/usr/bin/env bash
# backend=$BACKEND map=$MAP lighting=$LIGHT scene=$SCENE phase=$PHASE tree=$TREE
$PRE
( echo "t_wall,gpu_util,gpu_mem_mib,cpu_cores,host_load1"; while :; do
    g=\$(nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader,nounits | tr -d ' ')
    c=\$(docker stats --no-stream --format '{{.CPUPerc}}' $R 2>/dev/null | tr -d '%')
    echo "\$(date +%s.%N),\$g,\$(awk -v c="\${c:-0}" 'BEGIN{printf "%.2f", c/100}'),\$(cut -d' ' -f1 /proc/loadavg)"; sleep 1; done ) > $L/sampler.csv &
SAMP=\$!
$RUN
RC=\$?
nvidia-smi > $L/gpu_procs.txt 2>&1
kill \$SAMP 2>/dev/null
$POST
exit \$RC
SH
{ cat "$L/cmd.sh"; echo "image $(docker images -q $IMG)"; echo "sf $(git -C $SF rev-parse HEAD)"; echo "load $(cat /proc/loadavg)"; } > "$L/cmd.txt"
tmux has-session -t scot 2>/dev/null || tmux new-session -d -s scot -n idle
W=$(tmux new-window -d -P -F '#{window_id}' -t scot -n "$R"); tmux set-option -t "$W" remain-on-exit on
tmux send-keys -t "$W" "cd $L; bash -o pipefail -c 'bash $L/cmd.sh 2>&1 | tee $L/run.log'; echo EXIT=\$? | tee -a $L/run.log" C-m
echo "launched $R (window $W)"
