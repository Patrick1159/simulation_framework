#!/usr/bin/env bash
# inside scot:noetic. usage: bash /ws/tools/appearance_feat/run_extract.sh <out_dir> <matches_dir>
set -uo pipefail
OUT=$1; MT=$2; PD=/runs/sakfpilot-20261120-r4/data; V=/venvs
for b in pure_transverse_1 occlusion multi_2; do
  echo "=== $b"; PYTHONNOUSERSITE=1 $SCOT_PY /ws/tools/appearance_feat/extract_all.py /data/rosbag_rerun/raw_data/$b.bag $PD/$b/detections.csv $MT/$b/matches.csv $OUT/feats_$b.npz $V/models $V/dinov2 || echo "EXTRACT_FAIL $b"
done
echo ALLDONE
