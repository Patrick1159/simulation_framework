#!/usr/bin/env bash
# In container (cwd /ws): mark workspace parts we do not build with CATKIN_IGNORE, then list the rosdep apt commands.
set -u
cd /ws
# robot packages for tiago/youbot/cob4/ridgeback: unresolved rosdep keys (pal_*, urdf_test, orocos_kdl) and not needed (we use jackal from extern/jackal)
touch src/arena/utils/3rd-party-robot-packages/CATKIN_IGNORE
# RViz plugin of pedsim (Arena's own Dockerfile deletes it as well); not needed headless
find src/arena/utils/pedsim_ros -type d -name spencer_tracking_rviz_plugin -exec touch {}/CATKIN_IGNORE \;
echo "--- rosdep (simulate)"
rosdep install --from-paths src --ignore-src -r -y --simulate 2>&1 | grep -v "does not follow the naming" | tee /ws/rosdep_simulate.txt
