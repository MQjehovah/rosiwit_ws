cmake_minimum_required(VERSION 3.0.2)
project(rosiwit_camera_ros1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
    roscpp roslib sensor_msgs std_msgs cv_bridge)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
    CATKIN_DEPENDS roscpp roslib sensor_msgs std_msgs cv_bridge
    DEPENDS OpenCV)

# ROS-agnostic MEI model, shared from the repo core.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_camera
                 ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_camera_core)

add_executable(usb_fisheye_camera_node
    src/usb_fisheye_camera_node.cpp
    src/camera_config.cpp)
target_include_directories(usb_fisheye_camera_node PRIVATE
    include
    ${catkin_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR})
target_link_libraries(usb_fisheye_camera_node
    rosiwit_camera ${catkin_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(usb_fisheye_camera_node
    ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS usb_fisheye_camera_node
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS test/test_camera_node_synthetic.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/record_fisheye.sh
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
    find_package(rostest REQUIRED)
    add_rostest(test/camera_node_synthetic.test)
endif()
