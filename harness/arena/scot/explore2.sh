#!/usr/bin/env bash
# which scenario does the task generator use after the task_generator.yaml patch? (in container, xvfb)
source /opt/ros/noetic/setup.bash; source /scot_ws/devel/setup.bash
export JACKAL_URDF_EXTRAS=/scripts/jackal_rgbd.urdf
OUT=${RUN_DIR:-/runs/explore2}; mkdir -p $OUT; export ROS_LOG_DIR=$OUT/roslog; mkdir -p $ROS_LOG_DIR
SD=/ws/src/arena/simulation-setup/worlds/map_empty/scenarios
cat > $SD/scot_explore2.json <<'J'
{"robots":[{"start":[14.0,6.0,1.5708],"goal":[3.0,21.0,0.0]}],"obstacles":{"static":[],"dynamic":[]}}
J
TG=/ws/src/arena/arena-rosnav/arena_bringup/configs/task_generator.yaml
trap 'sed -i "0,/file: [^ ]*json/s//file: default.json/" $TG; rm -f $SD/scot_explore2.json' EXIT
sed -i "0,/file: [^ ]*json/s//file: scot_explore2.json/" $TG; head -3 $TG
( source /opt/arena_venv/bin/activate; exec roslaunch arena_bringup start_arena.launch simulator:=gazebo entity_manager:=pedsim model:=jackal local_planner:=teb \
  map_file:=map_empty tm_robots:=scenario tm_obstacles:=scenario headless:=2 show_rviz:=false timeout:=-1 ) > $OUT/roslaunch.log 2>&1 &
LP=$!
probe() { echo "--- $1 sim=$(timeout 5 rostopic echo -n1 /clock/clock/secs 2>/dev/null | head -1)"; rosparam get /task_generator_server/SCENARIO_file; rosparam get /task_generator_server/timeout; head -3 $TG | tail -2
  timeout 5 rostopic echo -n1 /jackal/odom/pose/pose/position 2>/dev/null | head -3; timeout 5 rostopic echo -n1 /pedsim_simulator/simulated_agents/agent_states[0]/id 2>/dev/null; }
for i in $(seq 1 60); do sleep 4; rosparam get /task_generator_setup_finished 2>/dev/null | grep -qi true && break; done
probe ready
sed -i "0,/file: [^ ]*json/s//file: default.json/" $TG
sleep 15; probe after_restore_15s
rosnode kill /jackal/move_base_flex >/dev/null 2>&1
sleep 70; probe after_70s
kill -INT $LP; sleep 8; echo done
