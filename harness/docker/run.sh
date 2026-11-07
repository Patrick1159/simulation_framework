#!/usr/bin/env bash
# Usage: ./run.sh [command...]   (no command = interactive bash)
# GUI: needs DISPLAY and `xhost +local:docker` on the host. Headless: run the command under `xvfb-run -a`.
set -euo pipefail
WS=${WS:-$HOME/SCOT/simulation_framework}
FASTSAM_WEIGHTS=${FASTSAM_WEIGHTS:-$HOME/FastSAM/weights}
CLIP_CACHE=${CLIP_CACHE:-$HOME/.cache/clip}
IMAGE=${IMAGE:-scot:noetic}
exec docker run --rm -it --init --gpus all --net=host --ipc=host \
  -e DISPLAY="${DISPLAY:-}" -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$WS":/ws \
  -v "$FASTSAM_WEIGHTS":/home/user/FastSAM/weights \
  -v "$CLIP_CACHE":/home/user/.cache/clip \
  "$IMAGE" "${@:-bash}"
