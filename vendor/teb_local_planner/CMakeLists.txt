# ============================================================================
# teb_local_planner (vendored, 上游 0.8.4)
#
# 这里只是**构建片段**，由宿主 catkin 包
#   ros1_ws/src/rosiwit_navigation_ros1/CMakeLists.txt
# 通过 add_subdirectory 引入。因此本文件：
#   * 不调用 project() / catkin_package()  (同一个 project 只能有一个)
#   * 不生成 msg / dynamic_reconfigure  (都由宿主包生成, 命名空间才是宿主的)
#   * 不构建 ROS 插件节点 (teb_local_planner_ros.cpp 已移除)
#
# 代码本身保持上游原样, 只改了 4 处 include/类型指向宿主包生成的
# 消息/配置头 (见 README.md)。
# ============================================================================

set(TEB_VENDOR_DIR ${CMAKE_CURRENT_SOURCE_DIR})

# G2O / SUITESPARSE 的 Find 脚本随仓库放在 cmake_modules/
list(APPEND CMAKE_MODULE_PATH ${TEB_VENDOR_DIR}/cmake_modules)

find_package(Eigen3 QUIET)
if(NOT EIGEN3_INCLUDE_DIRS)
    # ROS Melodic / Ubuntu 18.04 的 FindEigen3 不一定导出变量
    if(TARGET Eigen3::Eigen)
        get_target_property(EIGEN3_INCLUDE_DIRS Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
    else()
        set(EIGEN3_INCLUDE_DIRS /usr/include/eigen3)
    endif()
endif()
find_package(Boost REQUIRED COMPONENTS system thread graph)
find_package(SUITESPARSE REQUIRED)
find_package(G2O REQUIRED)

add_library(teb_local_planner
    ${TEB_VENDOR_DIR}/src/timed_elastic_band.cpp
    ${TEB_VENDOR_DIR}/src/optimal_planner.cpp
    ${TEB_VENDOR_DIR}/src/obstacles.cpp
    ${TEB_VENDOR_DIR}/src/visualization.cpp
    ${TEB_VENDOR_DIR}/src/recovery_behaviors.cpp
    ${TEB_VENDOR_DIR}/src/teb_config.cpp
    ${TEB_VENDOR_DIR}/src/homotopy_class_planner.cpp
    ${TEB_VENDOR_DIR}/src/graph_search.cpp)

target_include_directories(teb_local_planner PUBLIC
    ${TEB_VENDOR_DIR}/include
    ${EIGEN3_INCLUDE_DIRS}
    ${SUITESPARSE_INCLUDE_DIRS}
    ${G2O_INCLUDE_DIR}
    ${catkin_INCLUDE_DIRS})

target_link_libraries(teb_local_planner PUBLIC
    ${SUITESPARSE_LIBRARIES}
    ${G2O_LIBRARIES}
    ${catkin_LIBRARIES}
    ${Boost_LIBRARIES})

# 宿主包生成的消息/配置头必须先就绪
if(TARGET ${PROJECT_NAME}_generate_messages_cpp)
    add_dependencies(teb_local_planner ${PROJECT_NAME}_generate_messages_cpp)
endif()
if(TARGET ${PROJECT_NAME}_gencfg)
    add_dependencies(teb_local_planner ${PROJECT_NAME}_gencfg)
endif()
