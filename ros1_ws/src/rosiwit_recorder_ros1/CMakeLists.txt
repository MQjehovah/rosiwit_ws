cmake_minimum_required(VERSION 3.0.2)
project(rosiwit_recorder_ros1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp roslib topic_tools std_srvs sensor_msgs cv_bridge)

# Ubuntu 18.04 / Melodic ships an lz4 too old for mcap's writer macros and a
# zstd 1.3.3 without ZSTD_compress2. Default to lz4; override the zstd flag on
# a target that has zstd >= 1.4.
set(ROSIWIT_RECORDER_USE_VENDORED_LZ4 ON CACHE BOOL "" FORCE)
if(NOT DEFINED ROSIWIT_RECORDER_ENABLE_ZSTD)
  set(ROSIWIT_RECORDER_ENABLE_ZSTD OFF CACHE BOOL
      "Enable zstd (requires zstd >= 1.4)" FORCE)
endif()
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_recorder
                 ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_recorder_core)

catkin_package(
  CATKIN_DEPENDS roscpp roslib topic_tools std_srvs sensor_msgs cv_bridge)

add_executable(rosiwit_recorder_node src/recorder_node_ros1.cpp)
target_include_directories(rosiwit_recorder_node PRIVATE
  ${catkin_INCLUDE_DIRS})
target_link_libraries(rosiwit_recorder_node
  rosiwit_recorder_core ${catkin_LIBRARIES})
add_dependencies(rosiwit_recorder_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS rosiwit_recorder_node
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
