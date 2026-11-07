#!/usr/bin/env bash
# In container: find python packages missing for the task_generator node imports (installs into the container only; bake results into Dockerfile.arena).
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /opt/arena_venv/bin/activate
# stub the heavy rosnav_rl/__init__ (torch, sb3, wandb...): register an empty package that only points at the source dir
echo "import sys,types; m=types.ModuleType('rosnav_rl'); m.__path__=['/ws/src/planners/rosnav/rosnav_rl']; sys.modules['rosnav_rl']=m" > /opt/arena_venv/lib/python3.8/site-packages/rosnav_rl.pth
roscore >/dev/null 2>&1 &
sleep 5
rosparam set /robot_model jackal; rosparam set /simulator gazebo; rosparam set /entity_manager pedsim
for i in $(seq 1 25); do
  out=$(python -c "import task_generator.task_generator_node" 2>&1); rc=$?
  if [ $rc -eq 0 ]; then echo "IMPORT OK after $((i-1)) installs"; break; fi
  m=$(echo "$out" | grep -oP "No module named '\K[^'.]+" | tail -1)
  if [ -z "$m" ]; then echo "$out" | tail -15; break; fi
  case $m in yaml) spec=PyYAML;; cv2) spec=opencv-python-headless;; *) spec=$m;; esac
  echo "missing $m -> pip install $spec"; echo "$out" | tail -4
  pip install -q $spec 2>&1 | tail -2
done
pip list 2>/dev/null | grep -iE "^(gym|shimmy|pydantic|shapely|numpy|setuptools|wheel) "
