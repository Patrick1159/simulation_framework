#!/usr/bin/env bash
# F3: stage-II throughput. Usage (in container): diag_f3.sh <dynamic_scene> <config> [gui_off_extra_args]
source /ws/devel/setup.bash
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=$1 config_file:=/ws/src/exp/configs/$2 \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch.log 2>&1 &
sleep 20; echo "STAGE measure scene=$1"
T="/tracker/dynamic_obstacles /model_output/obstacles_sam /model_output/obstacles_clip /model_output/obstacles /rematch/tracker_details /doa_obstacles_tmpc /mpc/status"
timeout -s INT 30 rosbag record -q -O /tmp/b.bag $T >/dev/null 2>&1 & sleep 12
echo "  gpu: $(nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader)"
top -b -n1 -o %CPU | sed -n 8,16p | awk '{printf "  cpu %6s %s\n", $9, $12}'
wait %2 2>/dev/null; sleep 20; rosbag info /tmp/b.bag 2>&1 | grep -E "^duration|^ +/|^topics" | sed 's/^topics://' | awk '{print "  "$1, $2, $3}'
stat() { grep -aoE "$1" /tmp/launch.log | grep -oE "[0-9]+\.[0-9]+" | awk -v n="$2" '{s+=$1; if($1>m)m=$1; c++} END{if(c) printf "  %-28s n=%d mean=%.3fs max=%.3fs\n", n, c, s/c, m; else printf "  %-28s n=0\n", n}'; }
stat "SAM: total=[0-9.]+" "SAM total per callback"
stat "SAM cb: extract\+vis\+pub total=[0-9.]+" "SAM cb (extract+vis+pub)"
stat "CLIP: total=[0-9.]+" "CLIP total per callback"
stat "CLIP: total=[0-9.]+s +model=[0-9.]+" "CLIP model part"
stat "completed: [0-9]+ ROIs in [0-9.]+" "FastSAM batch"
echo "  device lines:"; grep -aiE "device|cuda" /tmp/launch.log | sort -u | head -4 | cut -c1-160
echo "  interpreter of perception nodes:"; ps -eo args | grep -E "para_(sam|clip|aggregate)" | grep -v grep | awk '{print "   ", $1, $2}' | head -3
kill -INT %1; sleep 6
