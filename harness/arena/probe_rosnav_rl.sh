#!/usr/bin/env bash
# In container: find which python packages `import rosnav_rl.states.simulation` needs (task_generator imports it at start-up).
source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; source /opt/arena_venv/bin/activate

export PYTHONPATH=/ws/src/planners/rosnav:$PYTHONPATH

for i in $(seq 1 25); do
  out=$(python -c "import rosnav_rl.states.simulation" 2>&1); rc=$?
  if [ $rc -eq 0 ]; then echo "IMPORT OK after $((i-1)) installs"; break; fi
  m=$(echo "$out" | grep -oP "No module named '\K[^'.]+" | tail -1)
  if [ -z "$m" ]; then echo "$out" | tail -15; break; fi
  case $m in torch) spec="torch==2.4.1 --index-url https://download.pytorch.org/whl/cpu";; yaml) spec=PyYAML;; cv2) spec=opencv-python-headless;; *) spec=$m;; esac
  echo "missing $m -> pip install $spec"
  pip install -q $spec 2>&1 | tail -2
done
pip list 2>/dev/null | grep -iE "torch|stable|gym|shimmy|sb3|numpy|jax|dreamer|opencv|ruamel|matplotlib|pillow"
