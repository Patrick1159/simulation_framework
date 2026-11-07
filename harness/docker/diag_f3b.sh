#!/usr/bin/env bash
source /ws/devel/setup.bash
roslaunch sup_exp avoidance_exp.launch method:=ours_full dynamic_scene:=$1 config_file:=/ws/src/exp/configs/$2 \
  use_rviz:=false gui:=false enable_navigation:=true scene_seed:=-1 > /tmp/launch.log 2>&1 &
sleep 20; echo "STAGE scene=$1"
timeout -s INT 30 rosbag record -q -O /tmp/b.bag /tracker/dynamic_obstacles /model_output/obstacles_sam /model_output/obstacles_clip /model_output/obstacles /rematch/tracker_details /doa_obstacles_tmpc /mpc/status /cmd_vel >/dev/null 2>&1
echo "  cpu: $(top -b -n1 -o %CPU | sed -n 8,11p | awk '{printf "%s=%s ", $12, $9}')  gzclient_running=$(pgrep -c gzclient)"
python3 /scripts/diag_f3b.py /tmp/b.bag
echo "  planner not-ready lines: $(grep -ac 'Data is not ready' /tmp/launch.log)  last: $(grep -a 'Data is not ready' /tmp/launch.log | tail -1 | grep -oE 'missing .*' | cut -c1-60)"
echo "  coarse nonfinite: $(grep -aoE 'nonfinite=[1-9][0-9]*' /tmp/launch.log | wc -l)  umap skipped nonphysical warns: $(grep -aci 'non-physical\|nonphysical' /tmp/launch.log)"
kill -INT %1; sleep 6
