# ============================================================================
# rosiwit_slam_ros1 — ROS1 薄接口包 (与 rosiwit_slam_ros2 等价)
#   仅包含 ROS1 节点与 srv; 算法核心由 ../../src/rosiwit_slam 内联构建 (源码共享)。
# ============================================================================
cmake_minimum_required(VERSION 3.0.2)
project(rosiwit_slam_ros1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
    roscpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs
    tf tf2 tf2_ros pcl_conversions pcl_ros visualization_msgs
    rosbag
    xzrobot_ros_dependency)


# 生成 map.jpg / thumb.png 要用 OpenCV (核心已依赖它; 这里显式声明, 供薄层直接用)
find_package(OpenCV REQUIRED)
# GTSAM/Ceres 的 imported target 会引用 Boost::timer；CMake 3.10 环境需要显式创建该 target，
# 否则在 51.19 这类机器上 add_library 会报 "Boost::timer not found"。
find_package(Boost REQUIRED COMPONENTS timer)

# 本包是纯接口层(仅一个可执行 + 一个内部静态库), 不对外导出头文件, 因此不声明 INCLUDE_DIRS
catkin_package(
    CATKIN_DEPENDS roscpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs
                   tf tf2 tf2_ros pcl_conversions visualization_msgs
                   xzrobot_ros_dependency)

# ==================== Ceres 兼容垫片 (薄层专属, 不改核心) ====================
# Ubuntu 18.04 / melodic 的 libceres-dev 是 1.13.0: 其 CeresConfig.cmake 只定义了
# 无命名空间的 IMPORTED 目标 `ceres` 与变量 CERES_INCLUDE_DIRS/CERES_LIBRARIES,
# 而带命名空间的 `Ceres::ceres` 自 Ceres 1.14 才有。核心 CMakeLists 用的是 Ceres::ceres,
# 所以这里在 add_subdirectory 之前补一个等价目标。
# Ceres >= 1.14 时 NOT TARGET 为假 -> 整段自动跳过, 无副作用。
find_package(Ceres QUIET)
if(Ceres_FOUND AND NOT TARGET Ceres::ceres)
    # Ceres 1.13 的 CeresConfig.cmake 只导出无命名空间的 IMPORTED 目标 `ceres`,
    # 且它不是 GLOBAL 的(因此不能直接 add_library(... ALIAS ...))。
    # 这里补一个 GLOBAL 的 INTERFACE 目标桥接过去:
    #   INTERFACE_LINK_LIBRARIES 里的 `ceres` 会解析到上面那个导入目标
    #   (解析不到时退化为 -lceres, /usr/lib/libceres.so 存在, 同样可用)。
    add_library(Ceres::ceres INTERFACE IMPORTED GLOBAL)
    set_target_properties(Ceres::ceres PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${CERES_INCLUDE_DIRS}"
        INTERFACE_LINK_LIBRARIES "${CERES_LIBRARIES}")
    message(STATUS "rosiwit_slam_ros1: shimmed Ceres::ceres (Ceres ${CERES_VERSION}, CERES_LIBRARIES='${CERES_LIBRARIES}')")
endif()

# ==================== 算法核心 (源码共享, 独立开发, 此处内联构建) ====================
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam
                 ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_slam_core)

# ==================== 通用并发基础层 (ROS 无关, 源码共享) ====================
#   Channel / CancelToken / Thread / PeriodicThread / ThreadPool / SnapshotSlot
#   约定: 业务层不创建线程, 只声明 lane 与任务; 详见 src/rosiwit_common/README.md
#   核心库已经 link rosiwit_common, 它会在自己的构建树里 add_subdirectory 一次;
#   这里用 TARGET 守卫, 保证两种构建顺序都不会重复定义同名目标。
if(NOT TARGET rosiwit_common)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_common
                     ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_common)
endif()

# ==================== 接口层静态库 (便于 gtest 直接链接) ====================
set(ROSIWIT_ROS1_LIB_SOURCES
    src/interface/realtime_grid.cpp
    src/interface/planar_constraint.cpp
    src/interface/amcl_step.cpp
    src/interface/mode_state.cpp
    src/interface/subscribers.cpp
    src/interface/internal.cpp
    src/monitor/lost_monitor.cpp
    src/engine/slam_algorithm.cpp
    src/engine/config_bridge.cpp
    src/engine/mount_frames.cpp
    src/engine/cloud_utils.cpp
    src/engine/core_gateway.cpp
    src/engine/input_pipeline.cpp
    src/node/slam_ros_node.cpp
    src/interface/outputs.cpp
    src/interface/convert.cpp
    src/interface/assembly.cpp
    src/interface/cloud_publisher.cpp
    src/interface/publish_jobs.cpp
    src/interface/pose_publisher.cpp
    src/interface/warning.cpp
    src/interface/services.cpp
    src/io/xzmap_reader.cpp
    src/io/xzmap_writer.cpp
    src/io/map_adapter.cpp
    # T6 追加 src/legacy_subscribers.cpp 等
)
add_library(rosiwit_slam_ros1_lib ${ROSIWIT_ROS1_LIB_SOURCES})
target_include_directories(rosiwit_slam_ros1_lib PUBLIC
    src src/config src/engine src/interface src/monitor src/io
    ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_compile_options(rosiwit_slam_ros1_lib PRIVATE -pipe -pthread)
target_link_libraries(rosiwit_slam_ros1_lib PUBLIC ${catkin_LIBRARIES} rosiwit_slam rosiwit_common ${OpenCV_LIBS})
add_dependencies(rosiwit_slam_ros1_lib ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS rosiwit_slam_ros1_lib
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# ==================== ROS1 节点 (薄) ====================
add_executable(rosiwit_slam_ros1_node src/main.cpp)
target_compile_options(rosiwit_slam_ros1_node PRIVATE -pipe -pthread)
target_link_libraries(rosiwit_slam_ros1_node rosiwit_slam_ros1_lib)
add_dependencies(rosiwit_slam_ros1_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# 历史地图兼容工具: 从 map.xzmap 重新生成带 unknown 的 PGM
add_executable(repair_map_grid src/tools/repair_map_grid.cpp)
target_link_libraries(repair_map_grid rosiwit_slam_ros1_lib)
add_dependencies(repair_map_grid ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS repair_map_grid RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(bench_matcher src/tools/bench_matcher.cpp)
target_link_libraries(bench_matcher rosiwit_slam_ros1_lib)

# 离线确定性建图基准: bag -> 核心 (与节点同一个核心、同一份点云转换), 不依赖墙钟时序.
# 开发工具, 不安装.
add_executable(bench_mapping src/tools/bench_mapping.cpp)
target_link_libraries(bench_mapping rosiwit_slam_ros1_lib ${catkin_LIBRARIES})
add_dependencies(bench_mapping ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# 离线回环链路验证 (开发工具, 不安装): 用导出的关键帧回放入图/检测/优化全流程,
# 代码与在线一致 (ScanContextLoopClosure + CeresBackend), 不需要重跑建图.
add_executable(offline_loop_test src/tools/offline_loop_test.cpp)
target_link_libraries(offline_loop_test rosiwit_slam)

# 批量回环 + 位姿图精化 (开发工具, 不安装): 对导出的全部关键帧两两做 2D 近距匹配,
# 只在强可观测方向建约束, 鲁棒求解并剔除不自洽回环.
add_executable(batch_loop_refine src/tools/batch_loop_refine.cpp)
target_link_libraries(batch_loop_refine rosiwit_slam)

# 单对关键帧的 2D 匹配诊断 (开发工具, 不安装)
add_executable(match_probe src/tools/match_probe.cpp)
target_link_libraries(match_probe rosiwit_slam)

add_executable(map_cleanup src/tools/map_cleanup.cpp)
target_link_libraries(map_cleanup rosiwit_slam_ros1_lib)
add_dependencies(map_cleanup ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS map_cleanup RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# 工作图格式迁移: 旧图 intensity=w -> 新图 intensity=反射率 + w/flags 独立字段
add_executable(map_convert src/tools/map_convert.cpp)
target_link_libraries(map_convert rosiwit_slam_ros1_lib)
add_dependencies(map_convert ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS map_convert RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# 离线拼图: 用 bag 内已知轨迹把点云拼成地图 (pcd/xzmap/pgm/yaml), 供无 SLAM 源码复建
add_executable(bag_stitch_map src/tools/bag_stitch_map.cpp)
target_link_libraries(bag_stitch_map rosiwit_slam_ros1_lib ${catkin_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(bag_stitch_map ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS bag_stitch_map RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# RGB-D 视觉里程计 (相对观测源; 2026-12-02). 不启动时对定位零影响。
add_executable(vo_rgbd_node src/tools/vo_rgbd_node.cpp)
target_link_libraries(vo_rgbd_node rosiwit_slam_ros1_lib ${catkin_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(vo_rgbd_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
install(TARGETS vo_rgbd_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# ==================== 测试 ====================
if(CATKIN_ENABLE_TESTING)
    # ---- rosiwit_common 基础层单测 ----
    set(COMMON_TEST_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_common/test)
    foreach(ctest_name test_channel test_executor test_thread test_snapshot)
        catkin_add_gtest(${ctest_name} ${COMMON_TEST_DIR}/${ctest_name}.cpp)
        if(TARGET ${ctest_name})
            target_link_libraries(${ctest_name} rosiwit_common)
        endif()
    endforeach()

    # ---- 核心算法库 (src/rosiwit_slam) 的单测 ----
    # 以前只在核心的 STANDALONE 构建里跑 (需要单独 cmake), catkin_make run_tests 看不到。
    # 这里接入与工作图 / 定位流水线相关的单测。
    foreach(slam_test test_slam_base_sync test_slam_pipeline test_map_store test_pcd_map_manager test_working_map_io test_map_model test_grid_map_io test_map_policy test_w_channel test_map_evidence test_lidar_beams test_ray_surface test_view_voting test_unit_settlement test_observation_ledger test_working_map_visits test_change_learning test_stable_structure_verifier test_bridge_controller test_voxel_trace test_body_fixed_guard)
        catkin_add_gtest(${slam_test}
            ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/${slam_test}.cpp)
        if(TARGET ${slam_test})
            target_link_libraries(${slam_test} rosiwit_slam_ros1_lib)
        endif()
    endforeach()

    # 建图会话的物理合理性 (纯计算): 里程计发散锁存 + 关键帧轨迹判据
    catkin_add_gtest(test_mapping_sanity ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_mapping_sanity.cpp)
    if(TARGET test_mapping_sanity)
        target_link_libraries(test_mapping_sanity rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-09: 安装外参 / 地图目录只从标准位置读 (global.extrinsics / mapping.map_manager.directory)
    catkin_add_gtest(test_extrinsic_config_location ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_extrinsic_config_location.cpp)
    if(TARGET test_extrinsic_config_location)
        target_link_libraries(test_extrinsic_config_location rosiwit_slam_ros1_lib)
    endif()

    # /slam/debug/state 的 JSON 写入器 (纯计算)
    catkin_add_gtest(test_debug_json ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_debug_json.cpp)
    if(TARGET test_debug_json)
        target_link_libraries(test_debug_json rosiwit_slam_ros1_lib)
    endif()

    # 现场配置覆盖 (机器自带的配置叠在出厂默认上)
    catkin_add_gtest(test_site_config test/test_site_config.cpp)
    if(TARGET test_site_config)
        target_link_libraries(test_site_config rosiwit_slam_ros1_lib)
        target_compile_definitions(test_site_config PRIVATE
            ROSIWIT_ROS1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    # /slam/debug/state 的 localization 段: 人可读、开关报实际生效值
    catkin_add_gtest(test_localization_debug_state ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_localization_debug_state.cpp)
    if(TARGET test_localization_debug_state)
        target_link_libraries(test_localization_debug_state rosiwit_slam_ros1_lib)
        target_compile_definitions(test_localization_debug_state PRIVATE
            ROSIWIT_ROS1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    # /slam/debug/state 顶层文档的组装
    catkin_add_gtest(test_debug_state test/test_debug_state.cpp)
    if(TARGET test_debug_state)
        target_link_libraries(test_debug_state rosiwit_slam_ros1_lib)
    endif()

    # 切图规则 (2026-12-25 E03): 跨层不复用旧图位姿/种子, 纯头文件逻辑
    catkin_add_gtest(test_map_switch_rules test/test_map_switch_rules.cpp)
    if(TARGET test_map_switch_rules)
        target_include_directories(test_map_switch_rules PRIVATE src/interface)
        target_link_libraries(test_map_switch_rules ${catkin_LIBRARIES})
    endif()

    catkin_add_gtest(test_realtime_grid test/test_realtime_grid.cpp)
    if(TARGET test_realtime_grid)
        target_link_libraries(test_realtime_grid rosiwit_slam_ros1_lib)
        # 本包 config 目录以宏传入, 不依赖测试进程的 CWD
        target_compile_definitions(test_realtime_grid PRIVATE
            ROSIWIT_ROS1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    catkin_add_gtest(test_lost_monitor test/test_lost_monitor.cpp)
    if(TARGET test_lost_monitor)
        target_link_libraries(test_lost_monitor rosiwit_slam_ros1_lib)
    endif()

    # 跟踪线程健康度 (纯计算): 打爆判据 + 等/忙/CPU 统计
    catkin_add_gtest(test_tracking_health test/test_tracking_health.cpp)
    if(TARGET test_tracking_health)
        target_link_libraries(test_tracking_health rosiwit_slam_ros1_lib)
    endif()

    # 后台线程的优先级与名字 (从 /proc 读回)
    catkin_add_gtest(test_thread_priority test/test_thread_priority.cpp)
    if(TARGET test_thread_priority)
        target_link_libraries(test_thread_priority rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_calibration_controller ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_calibration_controller.cpp)
    if(TARGET test_calibration_controller)
        target_link_libraries(test_calibration_controller rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_online_calibrator ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_online_calibrator.cpp)
    if(TARGET test_online_calibrator)
        target_link_libraries(test_online_calibrator rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_convert test/test_convert.cpp)
    if(TARGET test_convert)
        target_link_libraries(test_convert rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_gicp_matcher_guard test/test_gicp_matcher_guard.cpp)
    if(TARGET test_gicp_matcher_guard)
        target_link_libraries(test_gicp_matcher_guard rosiwit_slam_ros1_lib)
    endif()

    # 2026-11-28: 求解器时间预算契约 (不设/极小/极大/迭代上限)
    catkin_add_gtest(test_gicp_time_limit test/test_gicp_time_limit.cpp)
    if(TARGET test_gicp_time_limit)
        target_link_libraries(test_gicp_time_limit rosiwit_slam_ros1_lib)
    endif()

    # 2026-11-29: fitness_base 后台探测 (执行器 / 兼容线程 / 析构安全 / 未定位不投递)
    catkin_add_gtest(test_fitness_base_background test/test_fitness_base_background.cpp)
    if(TARGET test_fitness_base_background)
        target_link_libraries(test_fitness_base_background rosiwit_slam_ros1_lib rosiwit_common)
    endif()

    catkin_add_gtest(test_reloc_disambig test/test_reloc_disambig.cpp)
    if(TARGET test_reloc_disambig)
        target_link_libraries(test_reloc_disambig rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_ekf_prior test/test_ekf_prior.cpp)
    if(TARGET test_ekf_prior)
        target_link_libraries(test_ekf_prior rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_pose_fusion test/test_pose_fusion.cpp)
    if(TARGET test_pose_fusion)
        target_link_libraries(test_pose_fusion rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-06: 建图前端的轮速量测 (里程计位姿 -> 沿行进方向的速度标量 / 停车零速)
    catkin_add_gtest(test_wheel_odometry ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_wheel_odometry.cpp)
    if(TARGET test_wheel_odometry)
        target_link_libraries(test_wheel_odometry rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-06: IESKF 沿给定方向的速度标量量测 (轮速速度观测进 EKF)
    catkin_add_gtest(test_ieskf_wheel_speed ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_ieskf_wheel_speed.cpp)
    if(TARGET test_ieskf_wheel_speed)
        target_link_libraries(test_ieskf_wheel_speed rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-06: 激光量测噪声按后验方差因子定标 (协方差自洽)
    catkin_add_gtest(test_ieskf_noise_scaling ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_ieskf_noise_scaling.cpp)
    if(TARGET test_ieskf_noise_scaling)
        target_link_libraries(test_ieskf_noise_scaling rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-06: 建图前端配置键 (mapping.odom_mode / wheel_* / scale_lidar_noise_by_residuals)
    catkin_add_gtest(test_mapping_frontend_config ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_mapping_frontend_config.cpp)
    if(TARGET test_mapping_frontend_config)
        target_link_libraries(test_mapping_frontend_config rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-07: GenZ 混合量测 —— 非平面点的点到点残差按 GenZ-LIO 定权 (自适应切换不设开关)
    catkin_add_gtest(test_lidar_genz_p2p ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_lidar_genz_p2p.cpp)
    if(TARGET test_lidar_genz_p2p)
        target_link_libraries(test_lidar_genz_p2p rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-08: 同一帧的 IEKF 多轮迭代复用对应关系 (kNN/平面度), 残差按当前位姿重算
    catkin_add_gtest(test_lidar_reuse_correspondences ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_lidar_reuse_correspondences.cpp)
    if(TARGET test_lidar_reuse_correspondences)
        target_link_libraries(test_lidar_reuse_correspondences rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-07: 地面量测 (脚下地面的平面 -> 法向 + 离地高度) 与它在建图前端里的接线
    catkin_add_gtest(test_ground_estimator ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_ground_estimator.cpp)
    if(TARGET test_ground_estimator)
        target_link_libraries(test_ground_estimator rosiwit_slam_ros1_lib)
    endif()
    catkin_add_gtest(test_lidar_ground ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_lidar_ground.cpp)
    if(TARGET test_lidar_ground)
        target_link_libraries(test_lidar_ground rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-07: 轮速量测在激光更新之后施加 (之前会与地图入图形成只朝后转的棘轮)
    catkin_add_gtest(test_lidar_wheel_fusion ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_lidar_wheel_fusion.cpp)
    if(TARGET test_lidar_wheel_fusion)
        target_link_libraries(test_lidar_wheel_fusion rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-04: 低分帧的接收仲裁 (预测位姿本身已被地图解释时保留预测位姿)
    catkin_add_gtest(test_accept_arbitration ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_accept_arbitration.cpp)
    if(TARGET test_accept_arbitration)
        target_link_libraries(test_accept_arbitration rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-04: 初始化阶段的锁定判定 (强/弱证据, 舱内切图后能重新锁定)
    catkin_add_gtest(test_acquisition ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_acquisition.cpp)
    if(TARGET test_acquisition)
        target_link_libraries(test_acquisition rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-05: AMCL 自实现 (电梯期间用 2D 激光对栅格维持定位)
    catkin_add_gtest(test_amcl_localizer ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_amcl_localizer.cpp)
    if(TARGET test_amcl_localizer)
        target_link_libraries(test_amcl_localizer rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-05: 绝对强锚 —— 3D 匹配失效的帧由可信绝对观测支撑 (流水线级)
    catkin_add_gtest(test_absolute_anchor ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_absolute_anchor.cpp)
    if(TARGET test_absolute_anchor)
        target_link_libraries(test_absolute_anchor rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-05: 电梯期间 2D 定位的开关 (应用层 lift_type 协议, 含 3D 接管的交接)
    catkin_add_gtest(test_elevator_gate ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_elevator_gate.cpp)
    if(TARGET test_elevator_gate)
        target_link_libraries(test_elevator_gate rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-21: 电梯 2D 定位 ndt 试验模式 — 压扁 3D 点云 + 2D NDT 配准 (algorithms/localization/ndt2d)
    catkin_add_gtest(test_ndt2d_localizer ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_ndt2d_localizer.cpp)
    if(TARGET test_ndt2d_localizer)
        target_link_libraries(test_ndt2d_localizer rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_overlay_map_maintainer ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_overlay_map_maintainer.cpp)
    if(TARGET test_overlay_map_maintainer)
        target_link_libraries(test_overlay_map_maintainer rosiwit_slam_ros1_lib)
    endif()
    # 工作图落盘端到端 (2026-11-26): 落盘线程 + 跟踪线程分片标注的两线程交接
    catkin_add_gtest(test_working_map_save test/test_working_map_save.cpp)
    if(TARGET test_working_map_save)
        target_link_libraries(test_working_map_save rosiwit_slam_ros1_lib)
    endif()
    # 2026-12-27: 写图用的光束表 —— 接口层在抽稀之前从 PointCloud2 取坐标、线号、时间 (beam_extract.h)
    catkin_add_gtest(test_beam_extract test/test_beam_extract.cpp)
    if(TARGET test_beam_extract)
        target_link_libraries(test_beam_extract rosiwit_slam_ros1_lib ${catkin_LIBRARIES})
    endif()
    # 地图更新线程 (2026-11-27): 账本写入挪出跟踪线程 —— 队列契约 + 账本的加锁读视图
    catkin_add_gtest(test_map_update_worker ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_map_update_worker.cpp)
    if(TARGET test_map_update_worker)
        target_link_libraries(test_map_update_worker rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_planar_constraint ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_planar_constraint.cpp)
    if(TARGET test_planar_constraint)
        target_link_libraries(test_planar_constraint rosiwit_slam_ros1_lib)
    endif()

    catkin_add_gtest(test_session_map ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_session_map.cpp)
    if(TARGET test_session_map)
        target_link_libraries(test_session_map rosiwit_slam_ros1_lib)
    endif()

    # 2026-12-02: 工作图/底图新旧判断 (header-only, 不依赖库; 链接库只是为了测试环境一致)
    catkin_add_gtest(test_map_files ${CMAKE_CURRENT_SOURCE_DIR}/../../../src/rosiwit_slam/test/test_map_files.cpp)
    if(TARGET test_map_files)
        target_link_libraries(test_map_files rosiwit_slam_ros1_lib)
    endif()
endif()

install(TARGETS rosiwit_slam_ros1_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# 校验脚本与它的 golden 放同一个目录, 这样脚本里用 "$(dirname $0)" 就能找到 golden
install(PROGRAMS scripts/check_legacy_interface.sh
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(FILES scripts/legacy_interface.golden
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(PROGRAMS scripts/smoke_legacy.sh
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(PROGRAMS scripts/test_localization_roundtrip.sh
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
# 合成数据发布器装在 bin, 这样 `rosrun rosiwit_slam_ros1 synthetic_publisher.py` 在
# devel 与 install 两种布局下都能找到
install(PROGRAMS test/synthetic_publisher.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# 仿真/实机通用: 启动时载入已保存地图并切定位模式 (catkin_install_python 才会生成 devel 包装)
catkin_install_python(PROGRAMS scripts/load_saved_map.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# T1 反光板绝对定位节点: rosrun rosiwit_slam_ros1 reflector_absolute_node.py
catkin_install_python(PROGRAMS scripts/reflector_absolute_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# 反光板对观测插件 (独立节点 + 纯逻辑库): 不 import 核心, 关掉对 SLAM 零影响。
# reflector_pairs.py 必须与节点装在同一目录, 节点用 __file__ 同目录 import。
catkin_install_python(PROGRAMS scripts/reflector_pairs.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# 反光贴按地图加载的公共配置解析 (节点同目录 import).
catkin_install_python(PROGRAMS scripts/reflector_map_config.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
catkin_install_python(PROGRAMS scripts/reflector_observe_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# 下视地面平面 3DoF VO (独立节点 + 纯逻辑库): 只观测发布, 不耦合核心。
catkin_install_python(PROGRAMS scripts/planar_vo.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
catkin_install_python(PROGRAMS scripts/vo_ground_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
catkin_install_python(PROGRAMS scripts/vo_fisheye_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
