cmake_minimum_required(VERSION 3.0.2)
project(mpc_nav)

# Scripts (started by roslaunch from the source space) plus one message: MPCStatus, published by the T-MPC node (mpc_planner_jackalsimulator) on /mpc/status.
find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation nav_msgs rospy std_msgs tf2_geometry_msgs tf2_ros visualization_msgs)

add_message_files(FILES MPCStatus.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS geometry_msgs message_generation nav_msgs rospy std_msgs tf2_geometry_msgs tf2_ros visualization_msgs message_runtime)
