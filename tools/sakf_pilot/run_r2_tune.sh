#!/usr/bin/env bash
# round 2 step 1 (in scot:noetic): FastSAM grid on the occlusion bag. usage: bash run_r2_tune.sh <out_dir> <r4_dir (detections.csv)>
set -uo pipefail
source /opt/ros/noetic/setup.bash
OUT=$1; R4=$2; T=/ws/tools/sakf_pilot; mkdir -p $OUT
PYTHONNOUSERSITE=1 $SCOT_PY $T/sakf_tune.py /data/rosbag_rerun/raw_data/occlusion.bag $R4/occlusion/detections.csv $T/r2_inputs/occlusion_matched_boxes.csv $OUT
echo TUNEDONE
