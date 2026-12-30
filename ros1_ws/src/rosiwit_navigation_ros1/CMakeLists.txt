# ============================================================================
# rosiwit_navigation_ros1 — ROS1 薄接口包 (与 rosiwit_navigation_ros2 等价)
#   仅包含 ROS1 节点; 算法核心由 ../../../src/rosiwit_navigation 内联构建 (源码共享)。
# ============================================================================
cmake_minimum_required(VERSION 3.0.2)
project(rosiwit_navigation_ros1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
    roscpp nav_msgs geometry_msgs sensor_msgs std_msgs
    tf tf2 tf2_ros tf2_geometry_msgs std_srvs visualization_msgs
    actionlib actionlib_msgs pluginlib xzrobot_ros_dependency
    base_local_planner costmap_converter dynamic_reconfigure message_generation)

# ---- TEB (vendored): 源码在 vendor/teb_local_planner ----
#   本包不再依赖外部 ros 包 teb_local_planner, 而是把它的代码内联进来构建。
#   msg / dynamic_reconfigure 在本包生成, 因此命名空间是 rosiwit_navigation_ros1。
set(TEB_VENDOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../vendor/teb_local_planner)

add_message_files(FILES CoveragePermit.msg MotionFeedback.msg KinematicRequest.msg)
add_message_files(
    DIRECTORY ${TEB_VENDOR_DIR}/msg
    FILES
    TrajectoryPointMsg.msg
    TrajectoryMsg.msg
    FeedbackMsg.msg)

generate_messages(
    DEPENDENCIES
    geometry_msgs std_msgs costmap_converter)

generate_dynamic_reconfigure_options(
    ${TEB_VENDOR_DIR}/cfg/TebLocalPlannerReconfigure.cfg)

catkin_package(
    CATKIN_DEPENDS roscpp nav_msgs geometry_msgs sensor_msgs std_msgs
                   tf tf2 tf2_ros tf2_geometry_msgs std_srvs visualization_msgs
                   actionlib actionlib_msgs pluginlib xzrobot_ros_dependency
                   base_local_planner costmap_converter dynamic_reconfigure message_runtime)

# ==================== 算法核心 (源码共享, 独立开发, 此处内联构建) ====================
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation
                 ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_navigation_core)

# ==================== TEB (vendored 源码, 构建片段) ====================
#   代码在 vendor/teb_local_planner, 这里只做 add_subdirectory。
#   目标名仍是 teb_local_planner, 下游的 link/include 不用改。
add_subdirectory(${TEB_VENDOR_DIR} ${CMAKE_CURRENT_BINARY_DIR}/teb_vendor)

# ==================== ROS1 节点 (薄) ====================
# 接口层源文件:
#   movebase_protocol.cpp  — robot_movebase action 报文解析 (纯 C++, 可单测)
#   movebase_interface.cpp — action 服务端 + 旧话题适配 (ROS 侧)
# 行为状态机不在这里, 在算法核心 core::ActionTask。
add_library(water_pickup_constraint SHARED src/water_pickup_plugin.cpp)
target_include_directories(water_pickup_constraint PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/plugins
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
    ${catkin_INCLUDE_DIRS})
target_link_libraries(water_pickup_constraint ${catkin_LIBRARIES})
install(TARGETS water_pickup_constraint LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(FILES kinematic_plugins.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

add_executable(rosiwit_navigation_ros1_node
    src/rosiwit_navigation_ros1_node.cpp
    src/teb_local_controller.cpp
    src/movebase_protocol.cpp
    src/movebase_interface.cpp
    src/crash_handler.cpp)
# 源码内联的算法核心头文件必须优先于 /opt/ros 里可能存在的旧安装头文件,
# 否则 add_subdirectory 用的是新库, 头文件却是旧的.
target_include_directories(rosiwit_navigation_ros1_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
    ${catkin_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}/src)
# -g + -rdynamic: 保留优化但带上符号表, 崩溃时 backtrace 能落成函数名+行号
# (现场排查用; 体积代价很小, 对运行时性能无影响)
target_compile_options(rosiwit_navigation_ros1_node PRIVATE -pipe -pthread -g)
# ---- 可选: ThreadSanitizer (排查并发缺陷; 默认关闭, 不影响正常构建) ----
#   catkin_make -DNAV_SANITIZE=thread
option(NAV_SANITIZE "Build nav node with a sanitizer (thread/address)" OFF)
if(NAV_SANITIZE)
    message(STATUS "rosiwit_navigation_ros1: sanitizer = ${NAV_SANITIZE}")
    # TSan 在 PIE 可执行文件上会 "unexpected memory mapping" 直接退出,
    # 所以 sanitizer 构建必须关掉 PIE (-fno-pie / -no-pie)
    target_compile_options(rosiwit_navigation_ros1_node PRIVATE
        -fsanitize=${NAV_SANITIZE} -fno-omit-frame-pointer -fno-pie -g -O1)
    target_link_libraries(rosiwit_navigation_ros1_node -fsanitize=${NAV_SANITIZE} -no-pie)
    set_target_properties(rosiwit_navigation_ros1_node PROPERTIES
        LINK_FLAGS "-no-pie")
endif()
set_target_properties(rosiwit_navigation_ros1_node PROPERTIES
    ENABLE_EXPORTS ON
    LINK_FLAGS "-rdynamic")
target_link_libraries(rosiwit_navigation_ros1_node
    ${catkin_LIBRARIES}
    teb_local_planner
    rosiwit_navigation)                # 核心库 (规划器/控制器/路径平滑/任务状态机)
add_executable(rear_inspection_node src/rear_inspection_node.cpp)
target_include_directories(rear_inspection_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(rear_inspection_node ${catkin_LIBRARIES} rosiwit_navigation)
install(TARGETS rear_inspection_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# movebase_interface.h 直接 include 了 xzrobot_ros_dependency 生成的头文件
# (action: NaviCmdActionAction.h). 没有下面这行时, 并行构建 (-j) 不保证
# "先由 xzrobot_ros_dependency 生成头文件、再编译本节点", 干净构建会偶发
# fatal error: xzrobot_ros_dependency/NaviCmdActionAction.h: No such file or directory
add_dependencies(rosiwit_navigation_ros1_node water_pickup_constraint ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# TEB vendored 的头文件直接 include 宿主包生成的消息/配置头, 必须先就绪
add_dependencies(rosiwit_navigation_ros1_node ${PROJECT_NAME}_generate_messages_cpp ${PROJECT_NAME}_gencfg)

# Deliberately separate, never installed or included in a default build.
set(nav_stall_target rosiwit_navigation_stall_test_node)
get_target_property(nav_sources rosiwit_navigation_ros1_node SOURCES)
add_executable(${nav_stall_target} EXCLUDE_FROM_ALL ${nav_sources})
target_compile_definitions(${nav_stall_target} PRIVATE ROSIWIT_NAV_STALL_TEST)
foreach(prop INCLUDE_DIRECTORIES COMPILE_OPTIONS LINK_FLAGS ENABLE_EXPORTS)
    get_target_property(value rosiwit_navigation_ros1_node ${prop})
    set_property(TARGET ${nav_stall_target} PROPERTY ${prop} "${value}")
endforeach()
get_target_property(nav_libs rosiwit_navigation_ros1_node LINK_LIBRARIES)
target_link_libraries(${nav_stall_target} ${nav_libs})
add_dependencies(${nav_stall_target} ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp ${PROJECT_NAME}_gencfg)

install(TARGETS rosiwit_navigation_ros1_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY scripts DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
    USE_SOURCE_PERMISSIONS)

# ==================== 接口协议单测 (纯 C++, 无需 ROS 运行时) ====================
if(CATKIN_ENABLE_TESTING)
    catkin_add_gtest(test_movebase_protocol
        test/test_movebase_protocol.cpp
        src/movebase_protocol.cpp)
    if(TARGET test_movebase_protocol)
        target_include_directories(test_movebase_protocol PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_link_libraries(test_movebase_protocol rosiwit_navigation)
    endif()

    catkin_add_gtest(test_planner_config test/test_planner_config.cpp)
    if(TARGET test_planner_config)
        target_include_directories(test_planner_config PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src)
    endif()

    # navi_cmd=3 多段: 段起始朝向 / 连接路径拼接去重
    catkin_add_gtest(test_follow_path_sequence
        test/test_follow_path_sequence.cpp)
    if(TARGET test_follow_path_sequence)
        target_include_directories(test_follow_path_sequence PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
            ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_link_libraries(test_follow_path_sequence rosiwit_navigation)
    endif()

    # ---- 核心逻辑单测 (catkin 自带 gtest, 不需要系统 libgtest-dev) ----
    # 这两个用例覆盖: 车身排除 / 前进-后退-旋转三套 STOP 区 / trigger-release 滞回 /
    # 速度整形(加速度/deadband/超时回零).
    set(CORE_TEST_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/test)
    catkin_add_gtest(test_safety_monitor ${CORE_TEST_DIR}/test_safety_monitor.cpp)
    if(TARGET test_safety_monitor)
        target_include_directories(test_safety_monitor PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_safety_monitor rosiwit_navigation)
    endif()
    # 精确欧氏距离变换: 与暴力解逐格比对 (替换曼哈顿 BFS 后必须证明是欧氏)
    catkin_add_gtest(test_distance_field ${CORE_TEST_DIR}/test_distance_field.cpp)
    if(TARGET test_distance_field)
        target_include_directories(test_distance_field PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_distance_field rosiwit_navigation)
    endif()
    # 任务状态机: 卡死看门狗 + noteMotion (恢复动作也算在动, 并解除 FAILED_STUCK 锁存)
    catkin_add_gtest(test_action_task ${CORE_TEST_DIR}/test_action_task.cpp)
    if(TARGET test_action_task)
        target_include_directories(test_action_task PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_action_task rosiwit_navigation)
    endif()
    catkin_add_gtest(test_velocity_shaper ${CORE_TEST_DIR}/test_velocity_shaper.cpp)
    if(TARGET test_velocity_shaper)
        target_include_directories(test_velocity_shaper PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_velocity_shaper rosiwit_navigation)
    endif()
    # 定位退化 -> 限速的判定: matching==0(建图)不能被当成退化
    catkin_add_gtest(test_localization_health ${CORE_TEST_DIR}/test_localization_health.cpp)
    if(TARGET test_localization_health)
        target_include_directories(test_localization_health PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_localization_health rosiwit_navigation)
    endif()
    # TEB: 块三对角求解器 (自研 GN/LM 核心)
    catkin_add_gtest(test_banded_solver ${CORE_TEST_DIR}/test_banded_solver.cpp)
    if(TARGET test_banded_solver)
        target_include_directories(test_banded_solver PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_banded_solver rosiwit_navigation)
    endif()
    catkin_add_gtest(test_path_centering ${CORE_TEST_DIR}/test_path_centering.cpp)
    if(TARGET test_path_centering)
        target_include_directories(test_path_centering PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_link_libraries(test_path_centering rosiwit_navigation)
    endif()
    catkin_add_gtest(test_rpp_alignment ${CORE_TEST_DIR}/test_rpp_alignment.cpp)
    if(TARGET test_rpp_alignment)
        target_include_directories(test_rpp_alignment PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/src/algorithms/local_planner)
        target_link_libraries(test_rpp_alignment rosiwit_navigation)
    endif()
    catkin_add_gtest(test_door075_passage ${CORE_TEST_DIR}/test_door075_passage.cpp)
    if(TARGET test_door075_passage)
        target_include_directories(test_door075_passage PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/src/algorithms/local_planner)
        target_link_libraries(test_door075_passage rosiwit_navigation)
    endif()
    catkin_add_gtest(test_confined_navigation ${CORE_TEST_DIR}/test_confined_navigation.cpp)
    if(TARGET test_confined_navigation)
        target_include_directories(test_confined_navigation PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_compile_definitions(test_confined_navigation PRIVATE ROSIWIT_TEST_OWN_MAIN)
        target_link_libraries(test_confined_navigation rosiwit_navigation)
    endif()
    catkin_add_gtest(test_rgbd_obstacle_filter ${CORE_TEST_DIR}/test_rgbd_obstacle_filter.cpp)
    if(TARGET test_rgbd_obstacle_filter)
        target_include_directories(test_rgbd_obstacle_filter PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_compile_definitions(test_rgbd_obstacle_filter PRIVATE ROSIWIT_TEST_OWN_MAIN)
        target_link_libraries(test_rgbd_obstacle_filter rosiwit_navigation)
    endif()
    catkin_add_gtest(test_charger_detector ${CORE_TEST_DIR}/test_charger_detector.cpp)
    if(TARGET test_charger_detector)
        target_include_directories(test_charger_detector PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_compile_definitions(test_charger_detector PRIVATE ROSIWIT_TEST_OWN_MAIN)
        target_link_libraries(test_charger_detector rosiwit_navigation)
    endif()
    catkin_add_gtest(test_docking_controller ${CORE_TEST_DIR}/test_docking_controller.cpp)
    if(TARGET test_docking_controller)
        target_include_directories(test_docking_controller PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_navigation/include)
        target_compile_definitions(test_docking_controller PRIVATE ROSIWIT_TEST_OWN_MAIN)
        target_link_libraries(test_docking_controller rosiwit_navigation)
    endif()
endif()
