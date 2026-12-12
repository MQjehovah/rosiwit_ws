cmake_minimum_required(VERSION 3.10)
project(rosiwit_recorder_ros2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(cv_bridge REQUIRED)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_recorder
                 ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_recorder_core)

add_executable(rosiwit_recorder_node src/recorder_node_ros2.cpp)
target_link_libraries(rosiwit_recorder_node rosiwit_recorder_core)
ament_target_dependencies(rosiwit_recorder_node
  rclcpp std_srvs sensor_msgs ament_index_cpp cv_bridge)

install(TARGETS rosiwit_recorder_node
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

ament_package()
