cmake_minimum_required(VERSION 3.8)
project(mpc_planner_modules)

add_compile_options(-std=c++17)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(OpenMP)

if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
else()
  message(WARNING "Compiling without OPENMP")
endif()

set(DEPENDENCIES
  mpc_planner_types
  mpc_planner_util
  mpc_planner_solver
  ros_tools
)

include(modules.cmake)
# decomp_util (DecompUtil) is a header-only plain CMake package (no catkin_package): it cannot be a catkin component /
# CATKIN_DEPENDS. Its package.xml <depend> still orders the build; the include dirs come from its Config file.
if("decomp_util" IN_LIST MODULE_DEPENDENCIES)
  list(REMOVE_ITEM MODULE_DEPENDENCIES decomp_util)
  find_package(decomp_util REQUIRED)
  find_package(Eigen3 REQUIRED)
  include_directories(${DECOMP_UTIL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
endif()
list(APPEND DEPENDENCIES ${MODULE_DEPENDENCIES})

find_package(catkin REQUIRED COMPONENTS
  ${DEPENDENCIES}
)

catkin_package(
  CATKIN_DEPENDS ${DEPENDENCIES}
  INCLUDE_DIRS include ${DECOMP_UTIL_INCLUDE_DIRS}
  LIBRARIES ${PROJECT_NAME}
)

# # BUILD ###
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME} SHARED
  ${MODULE_SOURCES}
)
add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})

add_definitions(-DMPC_PLANNER_ROS)
add_definitions(-DDECOMP_OLD)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  PATTERN ".svn" EXCLUDE
)