cmake_minimum_required(VERSION 3.0.2)
project(scot_bench)

find_package(catkin REQUIRED)

catkin_python_setup()

catkin_package()

catkin_install_python(PROGRAMS
  scripts/scripted_pedestrians.py
  scripts/bag_to_csv.py
  scripts/render_run.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
