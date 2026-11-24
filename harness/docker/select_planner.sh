#!/usr/bin/env bash
# Run inside the scot:noetic container: regenerate the MPC solver for one config and rebuild
# only the mpc_planner packages that consume the generated code.
# Usage: select_planner.sh <lmpcc_goal|lmpcc|tmpc|tmpc_nostatic>
# Env: WS=<workspace root> (default /ws; the Arena overlay flow mounts the tree at its host path and sets
#      WS=$HOME/SCOT/simulation_framework so absolute paths in the generated code are the host paths),
#      BUILD=0 generates the solver only (the Arena overlay is built by arena/build_overlay.sh).
set -eo pipefail
CFG="$1"
case "$CFG" in
  lmpcc_goal|lmpcc|tmpc|tmpc_nostatic) ;;
  *) echo "usage: $0 <lmpcc_goal|lmpcc|tmpc|tmpc_nostatic>" >&2; exit 2 ;;
esac
[[ -n "${MPC_PY:-}" ]] || { echo "MPC_PY not set (run inside the scot:noetic container)" >&2; exit 2; }
source /opt/ros/noetic/setup.bash
WS=${WS:-/ws}; BUILD=${BUILD:-1}
cd $WS/src/mpc_planner
MPC_CONFIG="$CFG" $MPC_PY mpc_planner_jackalsimulator/scripts/generate_jackalsimulator_solver.py 2>&1 | tail -15 \
  || { echo "solver generation failed" >&2; exit 1; }
[[ "$BUILD" == 1 ]] || { echo "solver generated (BUILD=0, no catkin build); planner config: $(cat $WS/.planner_config)"; exit 0; }
cd $WS
catkin config --skiplist mpc_planner_dingo mpc_planner_jackal mpc_planner_rosnavigation >/dev/null
catkin build --no-status --summarize mpc_planner_solver mpc_planner_modules mpc_planner mpc_planner_jackalsimulator
echo "planner config: $(cat $WS/.planner_config)"
