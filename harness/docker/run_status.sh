#!/usr/bin/env bash
# One-line status of a run: last harness stage / error, EXIT, GPU memory. Usage: run_status.sh <run-id>
f=$HOME/SCOT/runs/$1/run.log
[ -f "$f" ] || { echo "no log"; exit 0; }
s=$(grep -aE "^\[exp\]|\[FATAL\]|process has died|^EXIT=|^STAGE " "$f" | tail -1 | cut -c1-140)
echo "$s | gpu $(nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader)"
