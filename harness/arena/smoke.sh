#!/usr/bin/env bash
# Arena smoke test, in container under xvfb (cwd /ws): hospital world + scenario pedestrians (pedsim) + Jackal with RGB-D, 20 s rosbag, rates, load.
# env: SCEN (scenario file in worlds/<MAP>/scenarios, default default.json; task_generator.yaml is patched and restored on exit), NOCAM=1 (no image topics in the bag)
# env: MAP (default arena_hospital_small), SCEN (scenario name, default default.json), NWAIT (s to wait for pedestrians), BAGLEN (s)
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /opt/arena_venv/bin/activate
export JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf
OUT=${RUN_DIR:-/runs/smoke}; mkdir -p $OUT/bag $OUT/frames
export ROS_LOG_DIR=$OUT/roslog; mkdir -p $ROS_LOG_DIR
MAP=${MAP:-arena_hospital_small}; BAGLEN=${BAGLEN:-20}
if [ -n "$SCEN" ]; then
  TG=/ws/src/arena/arena-rosnav/arena_bringup/configs/task_generator.yaml; cp $TG $OUT/task_generator.yaml.orig
  trap 'cp $OUT/task_generator.yaml.orig $TG' EXIT
  sed -i "0,/file: default.json/s//file: $SCEN/" $TG; grep -n "file:" $TG
fi
st() { echo "STAGE $(date +%T) $*"; }
roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=jackal local_planner:=teb \
  map_file:=$MAP tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false > $OUT/roslaunch.log 2>&1 &
LP=$!
st "launched, waiting for /jackal/odom and rgbd topics"
for i in $(seq 1 60); do sleep 5; rostopic list 2>/dev/null | grep -q "^/jackal/rgbd/rgb/image_raw$" && rostopic list 2>/dev/null | grep -q "^/jackal/odom$" && break; done
rostopic list 2>/dev/null > $OUT/topics_all.txt; st "topics: $(wc -l < $OUT/topics_all.txt)"
for i in $(seq 1 30); do sleep 6; python3 /scripts/smoke_probe.py 2>&1 | tee $OUT/probe_last.txt | head -5; grep -q "simulated_agents: n=\(1[0-9]\|[2-9][0-9]\)" $OUT/probe_last.txt && break; st "waiting for >=10 pedestrians ($i)"; done
python3 /scripts/smoke_probe.py > $OUT/probe_ready.txt 2>&1; cat $OUT/probe_ready.txt
st "rate/RTF/bag window: ${BAGLEN}s"
T0=$(date +%s.%N); C0=$(timeout 5 rostopic echo -n1 /clock/clock/secs 2>/dev/null | head -1)
if [ -n "$NOCAM" ]; then IMGT=""; else IMGT="/jackal/rgbd/rgb/image_raw /jackal/rgbd/rgb/camera_info /jackal/rgbd/depth/image_raw /jackal/rgbd/depth/camera_info"; fi
rosbag record -O $OUT/bag/smoke.bag --duration=$BAGLEN $IMGT \
  /tf /tf_static /jackal/odom /pedsim_simulator/simulated_agents /gazebo/model_states /clock > $OUT/rosbag.log 2>&1 &
BP=$!
for t in /jackal/rgbd/rgb/image_raw /jackal/rgbd/depth/image_raw /jackal/odom /pedsim_simulator/simulated_agents /gazebo/model_states /tf /clock; do
  (timeout $((BAGLEN-3)) rostopic hz -w 50 $t 2>&1 | grep -E "average rate" | tail -1 | sed "s#^#HZ $t #") > $OUT/hz_$(echo $t | tr / _).txt &
done
(for k in 1 2 3; do sleep 5; top -bn1 | head -15 | tail -9 >> $OUT/top.txt; nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader >> $OUT/gpu.txt; done) &
(timeout $((BAGLEN-2)) rostopic echo /gazebo/performance_metrics 2>/dev/null | grep -E "real_time_factor" | tail -12 > $OUT/rtf.txt) &
wait $BP
sleep 3
C1=$(timeout 5 rostopic echo -n1 /clock/clock/secs 2>/dev/null | head -1); T1=$(date +%s.%N)
python3 -c "import sys; c0,c1,t0,t1=map(float,sys.argv[1:]); print('CLOCK_START=%s CLOCK_END=%s WALL=%.1f RTF_clock_over_whole_window=%.2f' % (c0,c1,t1-t0,(c1-c0)/(t1-t0)))" "$C0" "$C1" "$T0" "$T1" | tee $OUT/rtf_clock.txt
cat $OUT/hz_*.txt | tee $OUT/hz_all.txt; cat $OUT/rtf.txt
rosbag info $OUT/bag/smoke.bag | tee $OUT/bag_info.txt
st "bag done"
rosnode list > $OUT/nodes.txt; python3 /scripts/smoke_probe.py > $OUT/probe_end.txt 2>&1
kill -INT $LP; sleep 8
/usr/bin/python3 /scripts/extract_frames.py $OUT/bag/smoke.bag $OUT/frames $([ -n "$NOCAM" ] && echo 0 || echo 3) 2>&1 | tail -20
st "done"
