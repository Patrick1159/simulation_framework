cmake_minimum_required(VERSION 3.0.2)
project(bf_baselines)

# Offline replay loggers for the NATIVE DODT and FAPP pipelines.  No third-party file is edited:
#  * dodt_logger links the onboard_detector library built from the pinned commit + local patches.
#  * fapp_logger compiles FAPP's own mot_mapping sources (mapping_manger.cpp, Hungarian.cpp) into one executable
#    with the build flags of mot_mapping/CMakeLists.txt, plus our hook TU (compiled with -fno-access-control to read
#    the private tracker state; the class layout is unchanged).
#  * fapp_live is the same hook TU linked against a PATCHED COPY of those FAPP sources (third_party_state/FAPP_rate.patch + FAPP_extent.patch + FAPP_age.patch, applied at
#    configure time into the build dir; the vendored tree is never edited).  The patch adds the ~rate_correct param and is a no-op
#    with rate_correct:=false.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS roscpp rospy sensor_msgs nav_msgs cv_bridge message_filters pcl_conversions
  onboard_detector obj_state_msgs umap)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenMP QUIET)

catkin_package()

# ---- build flags of FAPP's mot_mapping/CMakeLists.txt (copied) ----
# the package may be a symlink (overlay workspace): resolve it first, '..' is otherwise folded lexically by CMake
get_filename_component(BF_REAL_DIR ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)
set(FAPP_DIR ${BF_REAL_DIR}/../FAPP/src/mot_mapping)
if(NOT EXISTS ${FAPP_DIR}/src/mapping_manger.cpp)
  message(FATAL_ERROR "FAPP sources not found at ${FAPP_DIR} (run fetch_third_party.sh)")
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -pthread -fexceptions ${OpenMP_CXX_FLAGS}")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)")
  include(ProcessorCount)
  ProcessorCount(N)
  if(N GREATER 4)
    set(FAPP_MP -DMP_EN -DMP_PROC_NUM=3)
  elseif(N GREATER 3)
    set(FAPP_MP -DMP_EN -DMP_PROC_NUM=2)
  else()
    set(FAPP_MP -DMP_PROC_NUM=1)
  endif()
else()
  set(FAPP_MP -DMP_PROC_NUM=1)
endif()
message(STATUS "bf_baselines: FAPP build flags ${FAPP_MP} (CPU count ${N})")

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

# ---- DODT ----
add_executable(dodt_logger src/dodt_logger.cpp)
set_source_files_properties(src/dodt_logger.cpp PROPERTIES COMPILE_FLAGS "-fno-access-control")
target_link_libraries(dodt_logger ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(dodt_logger ${catkin_EXPORTED_TARGETS})

# ---- FAPP ----
add_executable(fapp_logger
  src/fapp_logger.cpp
  ${FAPP_DIR}/src/mapping_manger.cpp
  ${FAPP_DIR}/src/Hungarian.cpp)
target_include_directories(fapp_logger PRIVATE ${FAPP_DIR}/include)
target_compile_definitions(fapp_logger PRIVATE ROOT_DIR="${FAPP_DIR}/" ${FAPP_MP})
set_source_files_properties(src/fapp_logger.cpp PROPERTIES COMPILE_FLAGS "-fno-access-control")
target_link_libraries(fapp_logger ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(fapp_logger ${catkin_EXPORTED_TARGETS})

# ---- FAPP live (rate-correctable): patched copy of FAPP's mot_mapping sources ----
get_filename_component(TPS_DIR ${BF_REAL_DIR}/../../third_party_state REALPATH)
set(FAPP_RATE_PATCH ${TPS_DIR}/FAPP_rate.patch)
if(NOT EXISTS ${FAPP_RATE_PATCH})
  message(FATAL_ERROR "FAPP rate patch not found at ${FAPP_RATE_PATCH}")
endif()
find_program(PATCH_EXE patch)
if(NOT PATCH_EXE)
  message(FATAL_ERROR "'patch' not found: needed to apply third_party_state/FAPP_rate.patch to a build-dir copy of the FAPP sources")
endif()
set(FAPP_RATE_SRC ${CMAKE_CURRENT_BINARY_DIR}/fapp_rate_src)
file(REMOVE_RECURSE ${FAPP_RATE_SRC})
file(COPY ${FAPP_DIR}/src ${FAPP_DIR}/include DESTINATION ${FAPP_RATE_SRC})
execute_process(COMMAND ${PATCH_EXE} -d ${FAPP_RATE_SRC} -p3 -i ${FAPP_RATE_PATCH}
  RESULT_VARIABLE PATCH_RC OUTPUT_VARIABLE PATCH_OUT ERROR_VARIABLE PATCH_ERR)
if(NOT PATCH_RC EQUAL 0)
  message(FATAL_ERROR "applying ${FAPP_RATE_PATCH} failed (rc ${PATCH_RC}): ${PATCH_OUT} ${PATCH_ERR}")
endif()
# second patch (per-tracker cluster extent, for the live front end's per-obstacle radius), applied on top of the rate patch
set(FAPP_EXTENT_PATCH ${TPS_DIR}/FAPP_extent.patch)
if(NOT EXISTS ${FAPP_EXTENT_PATCH})
  message(FATAL_ERROR "FAPP extent patch not found at ${FAPP_EXTENT_PATCH}")
endif()
execute_process(COMMAND ${PATCH_EXE} -d ${FAPP_RATE_SRC} -p3 -i ${FAPP_EXTENT_PATCH}
  RESULT_VARIABLE PATCH2_RC OUTPUT_VARIABLE PATCH2_OUT ERROR_VARIABLE PATCH2_ERR)
if(NOT PATCH2_RC EQUAL 0)
  message(FATAL_ERROR "applying ${FAPP_EXTENT_PATCH} failed (rc ${PATCH2_RC}): ${PATCH2_OUT} ${PATCH2_ERR}")
endif()
# third patch (2026-11-30, user decision: fix FAPP's per-detection tracker ageing; param ~age_fix, default false = native)
set(FAPP_AGE_PATCH ${TPS_DIR}/FAPP_age.patch)
if(NOT EXISTS ${FAPP_AGE_PATCH})
  message(FATAL_ERROR "FAPP age patch not found at ${FAPP_AGE_PATCH}")
endif()
execute_process(COMMAND ${PATCH_EXE} -d ${FAPP_RATE_SRC} -p3 -i ${FAPP_AGE_PATCH}
  RESULT_VARIABLE PATCH3_RC OUTPUT_VARIABLE PATCH3_OUT ERROR_VARIABLE PATCH3_ERR)
if(NOT PATCH3_RC EQUAL 0)
  message(FATAL_ERROR "applying ${FAPP_AGE_PATCH} failed (rc ${PATCH3_RC}): ${PATCH3_OUT} ${PATCH3_ERR}")
endif()
file(MD5 ${FAPP_AGE_PATCH} FAPP_AGE_PATCH_MD5)
file(MD5 ${FAPP_EXTENT_PATCH} FAPP_EXTENT_PATCH_MD5)
file(MD5 ${FAPP_RATE_PATCH} FAPP_RATE_PATCH_MD5)
file(MD5 ${FAPP_DIR}/src/mapping_manger.cpp FAPP_SRC_MD5)
file(MD5 ${FAPP_RATE_SRC}/src/mapping_manger.cpp FAPP_PATCHED_MD5)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/fapp_rate_applied.txt
  "FAPP_rate.patch md5 ${FAPP_RATE_PATCH_MD5}\nFAPP_extent.patch md5 ${FAPP_EXTENT_PATCH_MD5}\nFAPP_age.patch md5 ${FAPP_AGE_PATCH_MD5}\nvendored mapping_manger.cpp md5 ${FAPP_SRC_MD5}\npatched copy md5 ${FAPP_PATCHED_MD5}\n${PATCH_OUT}${PATCH2_OUT}${PATCH3_OUT}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${FAPP_RATE_PATCH} ${FAPP_EXTENT_PATCH} ${FAPP_AGE_PATCH} ${FAPP_DIR}/src/mapping_manger.cpp
  ${FAPP_DIR}/include/mapping_manager.h)
add_executable(fapp_live
  src/fapp_logger.cpp
  ${FAPP_RATE_SRC}/src/mapping_manger.cpp
  ${FAPP_RATE_SRC}/src/Hungarian.cpp)
target_include_directories(fapp_live BEFORE PRIVATE ${FAPP_RATE_SRC}/include)
target_compile_definitions(fapp_live PRIVATE ROOT_DIR="${FAPP_DIR}/" ${FAPP_MP} BF_FAPP_EXTENT)   # BF_FAPP_EXTENT: the hook reads tracker_extent_xy_ (FAPP_extent.patch)
set_source_files_properties(src/fapp_logger.cpp PROPERTIES COMPILE_FLAGS "-fno-access-control")
target_link_libraries(fapp_live ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(fapp_live ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS scripts/dummy_color.py scripts/track_dump.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
