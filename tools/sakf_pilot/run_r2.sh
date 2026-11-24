#!/usr/bin/env bash
# round 2 step 2 (in scot:noetic): FastSAM masks with the tuned config for all 3 bags, detections reused from round 1.
# usage: SAM_SIZE=.. SAM_CONF=.. SAM_IOU=.. SAM_MODE=.. bash run_r2.sh <out_root> <r4_dir>
set -uo pipefail
source /opt/ros/noetic/setup.bash
OUT=$1; R4=$2; T=/ws/tools/sakf_pilot
for b in pure_transverse_1 occlusion multi_2; do
  echo "=== $b"; mkdir -p $OUT/$b
  cp $R4/$b/detections.csv $OUT/$b/detections.csv
  MEAS_NAME=meas_r2.csv PYTHONNOUSERSITE=1 $SCOT_PY $T/sakf_masks.py /data/rosbag_rerun/raw_data/$b.bag $OUT/$b/detections.csv $OUT/$b 1 || echo "MASK_FAIL $b"
done
echo ALLDONE
