#!/usr/bin/env bash
# SAKF pilot driver (inside scot:noetic): build sakf_detect, then per bag detect + FastSAM masks.
# usage (in container): bash /ws/tools/sakf_pilot/run_pilot.sh <out_root> [stride]
set -uo pipefail
source /opt/ros/noetic/setup.bash
OUT=$1; STRIDE=${2:-1}
T=/ws/tools/sakf_pilot; UMAP=/ws/src/DOA/src/umap
g++ -std=c++14 -O2 -I$UMAP/include -I/opt/ros/noetic/include $(pkg-config --cflags opencv4) $T/sakf_detect.cpp -o $OUT/sakf_detect \
  -L/opt/ros/noetic/lib -lrosbag -lrosbag_storage -lroscpp_serialization -lrostime -lcpp_common -lconsole_bridge -lboost_system -lboost_filesystem \
  $(pkg-config --libs opencv4) -Wl,-rpath,/opt/ros/noetic/lib || { echo BUILD_FAIL; exit 1; }
for b in pure_transverse_1 occlusion multi_2; do
  echo "=== $b"; mkdir -p $OUT/$b
  $OUT/sakf_detect /data/rosbag_rerun/raw_data/$b.bag $OUT/$b || echo "DETECT_FAIL $b"
  PYTHONNOUSERSITE=1 $SCOT_PY $T/sakf_masks.py /data/rosbag_rerun/raw_data/$b.bag $OUT/$b/detections.csv $OUT/$b $STRIDE || echo "MASK_FAIL $b"
done
echo ALLDONE
