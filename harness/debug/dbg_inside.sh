#!/usr/bin/env bash
# Runs INSIDE the scot-arena container (started by scot_debug.sh via docker exec / docker run). Not an entry point.
#   dbg_inside.sh windows <stage-dir>   live run: wait for Gazebo, then start gzclient / viz node / rviz (env GZ_GUI, RVIZ)
#   dbg_inside.sh replay  <stage-dir>   replay: roscore + viz node + rviz + `rosbag play --clock` in the foreground (env BAG, RATE, START, RVIZ)
MODE=$1; STAGE=$2
set +u
source /opt/ros/noetic/setup.bash
source /scot_ws/devel/setup.bash 2>/dev/null
[ -f /v11_ws/devel/setup.bash ] && source /v11_ws/devel/setup.bash 2>/dev/null   # replays of runs recorded before 2026-12-03 (two overlays); since then /scot_ws holds the SCOT packages
export PYTHONUNBUFFERED=1 DISABLE_ROS1_EOL_WARNINGS=1
log() { printf '[dbg_inside %s] %s\n' "$(date +%T)" "$*" >> "$STAGE/dbg_inside.log"; }

case "$MODE" in
windows)
  # Gazebo model / plugin paths are set by arena_scot_run.sh only for its own processes: copy them from the running gzserver
  for i in $(seq 1 240); do PID=$(pgrep -x gzserver | head -1); [ -n "$PID" ] && break; sleep 1; done
  if [ -n "$PID" ] && [ -r /proc/$PID/environ ]; then
    while IFS= read -r -d '' kv; do
      case "$kv" in GAZEBO_*|ROS_MASTER_URI=*|ROS_PACKAGE_PATH=*|LD_LIBRARY_PATH=*|PYTHONPATH=*) export "$kv";; esac
    done < /proc/$PID/environ
  fi
  for i in $(seq 1 240); do timeout 5 rostopic list 2>/dev/null | grep -qx /clock && break; sleep 1; done
  log "ros up (gzserver pid ${PID:-none}); GZ_GUI=$GZ_GUI RVIZ=$RVIZ"
  if [ "$GZ_GUI" = true ]; then
    mkdir -p "$HOME/.gazebo"; printf '[geometry]\nx=1710\ny=30\nwidth=850\nheight=1350\n' > "$HOME/.gazebo/gui.ini"   # right third of a 2560x1440 screen; rviz takes the left 1700 px
    setsid nohup gzclient > "$STAGE/gzclient.log" 2>&1 < /dev/null &
    # top-down overview of the hall (pose x y z roll pitch yaw); change in the GUI as you like
    ( sleep 15; gz camera -c gzclient_camera --pose "11,10.5,24,0,1.5708,1.5708" > "$STAGE/gzcamera.log" 2>&1 ) > /dev/null 2>&1 < /dev/null &
  fi
  setsid nohup python3 "$STAGE/scot_debug_viz.py" > "$STAGE/viz.log" 2>&1 < /dev/null &
  if [ "$RVIZ" = true ]; then setsid nohup rviz -d "$STAGE/scot_debug.rviz" > "$STAGE/rviz.log" 2>&1 < /dev/null & fi
  sleep 2; log "started"
  ;;
replay)
  roscore > "$STAGE/roscore.log" 2>&1 &
  for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
  rosparam set use_sim_time true
  python3 "$STAGE/scot_debug_viz.py" > "$STAGE/viz.log" 2>&1 &
  [ "$RVIZ" = true ] && { rviz -d "$STAGE/scot_debug.rviz" > "$STAGE/rviz.log" 2>&1 & }
  sleep 4
  echo "replaying $BAG (rate $RATE, start $START s). space = pause/resume, s = step (while paused), Ctrl-C = stop."
  rosbag play --clock -r "$RATE" -s "$START" "$BAG"
  echo "bag finished. Close this window with Ctrl-C (rviz stays open until then)."
  while true; do sleep 3600; done
  ;;
*) echo "bad mode $MODE" >&2; exit 2;;
esac
