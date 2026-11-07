#!/usr/bin/env bash
# exploration of Arena map_empty + Jackal for the SCOT closed loop (in container under xvfb)
source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash; source /opt/arena_venv/bin/activate
export JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf
OUT=${RUN_DIR:-/runs/explore}; mkdir -p $OUT; export ROS_LOG_DIR=$OUT/roslog; mkdir -p $ROS_LOG_DIR
SD=/ws/src/arena/simulation-setup/worlds/map_empty/scenarios
cat > $SD/scot_explore.json <<'J'
{"robots":[{"start":[14.0,5.0,1.5708],"goal":[3.0,20.0,0.0]}],"obstacles":{"static":[],"dynamic":[]}}
J
TG=/ws/src/arena/arena-rosnav/arena_bringup/configs/task_generator.yaml; cp $TG $OUT/task_generator.yaml.orig
trap 'cp $OUT/task_generator.yaml.orig $TG' EXIT
sed -i "0,/file: default.json/s//file: scot_explore.json/" $TG
roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=jackal local_planner:=teb \
  map_file:=map_empty tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false > $OUT/roslaunch.log 2>&1 &
LP=$!
for i in $(seq 1 60); do sleep 5; rosparam get /task_generator_setup_finished 2>/dev/null | grep -q True && break; echo "wait $i"; done
sleep 5
{ rosnode list; echo ---; rostopic list; } > $OUT/ros_graph.txt 2>&1
rostopic echo -n1 /jackal/odom > $OUT/odom1.txt 2>&1
rostopic echo -n1 /jackal/rgbd/depth/camera_info > $OUT/caminfo.txt 2>&1
rostopic echo -n1 /jackal/rgbd/depth/image_raw/header > $OUT/depth_header.txt 2>&1
rostopic echo -n1 /pedsim_simulator/simulated_agents > $OUT/agents1.txt 2>&1
rostopic info /jackal/cmd_vel > $OUT/cmdvel_info.txt 2>&1
rostopic info /jackal/move_base_simple/goal >> $OUT/cmdvel_info.txt 2>&1
rosrun tf tf_monitor > $OUT/tf_monitor.txt 2>&1 & TM=$!; sleep 6; kill $TM
rosrun tf view_frames >/dev/null 2>&1; cp frames.pdf $OUT/ 2>/dev/null
for f in odom base_link jackal/base_link rgbd_camera_optical_frame map world; do echo "== $f"; timeout 4 rosrun tf tf_echo odom $f 2>&1 | head -6; done > $OUT/tf_echo.txt
rosnode kill /jackal/move_base_flex /jackal/mbf_cmd_vel_relay /jackal/move_base_legacy_relay > $OUT/kill.txt 2>&1
sleep 5; rosnode list > $OUT/nodes_after_kill.txt; rostopic info /jackal/cmd_vel >> $OUT/cmdvel_info.txt
rosparam get /gazebo/... >/dev/null 2>&1
rostopic echo -n1 /gazebo/model_states/name > $OUT/model_names.txt 2>&1
kill -INT $LP; sleep 8; echo done
