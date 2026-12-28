# ============================================================================
# rosiwit_slam — 算法核心 (ROS 无关)
#   独立开发/测试/验证:  cd src/rosiwit_slam && cmake -S . -B build && cmake --build build && ctest --test-dir build
#   ROS 接口包(rosiwit_slam_ros1 / rosiwit_slam_ros2) 以 add_subdirectory 内联复用本库, 保持薄接口且等价。
#   本目录含 COLCON_IGNORE, 不被 colcon 单独构建 (由接口包内联构建)。
# ============================================================================
# 3.10 而不是 3.16: 本仓库的 ROS1 目标机 (Ubuntu 18.04 / melodic, 如机器人 192.168.51.19)
# 自带 cmake 只有 3.10.2, 而核心并没有用到 3.10 之后才有的 CMake 功能 —— 已在实机上
# 把本值降到 3.10 后全量编译通过 (2026-10-16, aarch64)。3.16 那个限制会让目标机必须
# 自行升级 cmake (实测 apt/github/cmake.org 在机器人上都走不通), 纯属无谓门槛。
cmake_minimum_required(VERSION 3.10)
project(rosiwit_slam VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# 独立构建(顶层)时为 ON: 额外构建测试与离线工具; 被 ROS 包 add_subdirectory 时为 OFF
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(ROSIWIT_SLAM_STANDALONE ON)
else()
    set(ROSIWIT_SLAM_STANDALONE OFF)
endif()

# ---- 依赖 ----
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration segmentation sample_consensus features)
find_package(OpenCV REQUIRED)
find_package(Sophus QUIET)
if(NOT Sophus_FOUND)
    # ROS1 Melodic ships Sophus as headers only (no SophusConfig.cmake).
    find_path(SOPHUS_INCLUDE_DIR sophus/so3.hpp
        HINTS /opt/ros/$ENV{ROS_DISTRO}/include /usr/local/include /usr/include)
    if(SOPHUS_INCLUDE_DIR)
        set(Sophus_FOUND TRUE)
        set(Sophus_INCLUDE_DIRS ${SOPHUS_INCLUDE_DIR})
    endif()
endif()
find_package(Ceres QUIET)
find_package(GTSAM QUIET)
find_package(octomap QUIET)
find_package(yaml-cpp QUIET)
find_package(OpenMP QUIET)
# fast_gicp 已 vendor (vendor/fast_gicp), 不再依赖 ros1_ws 里的 ROS 包
set(ROSIWIT_FAST_GICP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../vendor/fast_gicp)

# ---- 通用并发基础层 (Channel / Thread / ThreadPool / Snapshot), ROS 无关 ----
#   与 ROS 包内联复用时由外层先 add_subdirectory, 这里用 TARGET 守卫避免重复定义。
if(NOT TARGET rosiwit_common)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../rosiwit_common
                     ${CMAKE_CURRENT_BINARY_DIR}/rosiwit_common)
endif()

# ---- 源文件 ----
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
if(NOT octomap_FOUND)
    list(FILTER CORE_SOURCES EXCLUDE REGEX "octomap_grid_map\\.cpp$")
endif()

# ---- 内置 fast_gicp (vendor 原样代码, 见 vendor/fast_gicp/README.md) ----
#   只保留 CPU 版 FastGICP + LsqRegistration; CUDA / ROS 节点 / python 绑定已剔除。
#   不在 src/ 下, GLOB 收不到, 必须显式列出。
list(APPEND CORE_SOURCES
    ${ROSIWIT_FAST_GICP_DIR}/src/fast_gicp.cpp
    ${ROSIWIT_FAST_GICP_DIR}/src/lsq_registration.cpp)

# ---- FASTER-LIO core (已私有化: ROS 解耦, 放进算法目录) ----
# 只加入激光建图核心; pointcloud_preprocess.cc 是 Livox/ROS 参考实现, Phase 1 不构建。
# 上游 -march=native 从未移植到本仓库, 这里保持关闭 (不添加该选项)。
set(FASTER_LIO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/algorithms/faster_lio)
set(FASTER_LIO_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR}/include/algorithms/faster_lio)
list(APPEND CORE_SOURCES
    ${FASTER_LIO_DIR}/laser_mapping.cc
    ${FASTER_LIO_DIR}/options.cc
    ${FASTER_LIO_DIR}/utils.cc)

# 上游 glog 用法很少 (LOG/CHECK/DLOG/VLOG)。优先使用系统 glog 并显式链接;
# 找不到时退回本地 shim (vendor/include/glog/), 保证 GCC 7.5 自包含构建。
# 头文件与链接必须一致: 有系统 glog 时让系统头优先 (Ceres 也需要它的
# DCHECK*/CHECK_* 宏) 并链接 libglog; 没有时让 shim 头优先, 不链接 glog。
find_package(glog QUIET)
if(NOT glog_FOUND)
    find_path(GLOG_INCLUDE_DIR glog/logging.h)
    find_library(GLOG_LIBRARY NAMES glog)
    if(GLOG_INCLUDE_DIR AND GLOG_LIBRARY)
        set(glog_FOUND TRUE)
    endif()
endif()

# ---- 核心库 ----
add_library(rosiwit_slam ${CORE_SOURCES})
target_include_directories(rosiwit_slam PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/algorithms
    ${CMAKE_CURRENT_SOURCE_DIR}/src/algorithms/fast_livo2
    ${CMAKE_CURRENT_SOURCE_DIR}/src/algorithms/fast_livo2/vikit/include
    ${ROSIWIT_FAST_GICP_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src/algorithms/fast_lio2
    ${CMAKE_CURRENT_SOURCE_DIR}/src/algorithms/fast_lio2/map_builder
    ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
if(glog_FOUND)
    message(STATUS "faster_lio: using system glog (${GLOG_LIBRARY})")
    target_compile_options(rosiwit_slam PUBLIC -idirafter ${FASTER_LIO_INCLUDE})
else()
    message(STATUS "faster_lio: system glog not found -> local glog shim")
    target_compile_options(rosiwit_slam PUBLIC -I ${FASTER_LIO_INCLUDE})
endif()
target_compile_definitions(rosiwit_slam PUBLIC EIGEN_MPL2_ONLY)
target_compile_options(rosiwit_slam PRIVATE -pipe -pthread)
target_link_libraries(rosiwit_slam PUBLIC ${PCL_LIBRARIES} ${OpenCV_LIBS} rosiwit_common)
if(glog_FOUND)
    if(TARGET glog::glog)
        target_link_libraries(rosiwit_slam PUBLIC glog::glog)
    elseif(GLOG_LIBRARIES)
        target_link_libraries(rosiwit_slam PUBLIC ${GLOG_LIBRARIES})
    elseif(GLOG_LIBRARY)
        target_link_libraries(rosiwit_slam PUBLIC ${GLOG_LIBRARY})
    endif()
endif()
# fast_gicp 恒定可用 (已内置为源码, 不再是可选外部包)
target_compile_definitions(rosiwit_slam PRIVATE ROSIWIT_USE_FAST_GICP)

if(Sophus_FOUND)
    target_compile_definitions(rosiwit_slam PUBLIC SOPHUS_USE_BASIC_LOGGING)
    target_include_directories(rosiwit_slam PUBLIC ${Sophus_INCLUDE_DIRS})
    if(TARGET Sophus::Sophus)
        target_link_libraries(rosiwit_slam PUBLIC Sophus::Sophus)
    endif()
endif()
if(yaml-cpp_FOUND)
    target_include_directories(rosiwit_slam PRIVATE ${yaml-cpp_INCLUDE_DIRS})
    target_link_libraries(rosiwit_slam PUBLIC yaml-cpp)
else()
    target_compile_definitions(rosiwit_slam PRIVATE YAML_CPP_DISABLED)
endif()
if(Ceres_FOUND)
    target_include_directories(rosiwit_slam PRIVATE ${CERES_INCLUDE_DIRS})
    # Ceres 1.13/1.14 的 config 在 CMake 3.10 下不一定提供 Ceres::ceres
    # (有时只有 ceres 导入目标, 或只有 CERES_LIBRARIES), 防御式链接.
    if(TARGET Ceres::ceres)
        target_link_libraries(rosiwit_slam PUBLIC Ceres::ceres)
    elseif(TARGET ceres)
        target_link_libraries(rosiwit_slam PUBLIC ceres)
    elseif(CERES_LIBRARIES)
        target_link_libraries(rosiwit_slam PUBLIC ${CERES_LIBRARIES})
    else()
        target_link_libraries(rosiwit_slam PUBLIC ceres)
    endif()
endif()
if(GTSAM_FOUND)
    target_compile_definitions(rosiwit_slam PRIVATE USE_GTSAM)
    target_include_directories(rosiwit_slam PRIVATE ${GTSAM_INCLUDE_DIRS})
    find_library(GTSAM_UNSTABLE_LIBRARY NAMES gtsam_unstable
        HINTS "${GTSAM_INCLUDE_DIR}/../lib/${CMAKE_LIBRARY_ARCHITECTURE}" "${GTSAM_INCLUDE_DIR}/../lib")
    if(GTSAM_UNSTABLE_LIBRARY)
        target_link_libraries(rosiwit_slam PUBLIC gtsam ${GTSAM_UNSTABLE_LIBRARY})
    else()
        target_link_libraries(rosiwit_slam PUBLIC gtsam)
    endif()
endif()
if(octomap_FOUND)
    target_compile_definitions(rosiwit_slam PRIVATE HAVE_OCTOMAP)
    target_include_directories(rosiwit_slam PRIVATE ${OCTOMAP_INCLUDE_DIRS})
    target_link_libraries(rosiwit_slam PUBLIC ${OCTOMAP_LIBRARIES})
endif()
if(OpenMP_FOUND)
    target_compile_definitions(rosiwit_slam PRIVATE MP_EN MP_PROC_NUM=4)
    target_link_libraries(rosiwit_slam PUBLIC OpenMP::OpenMP_CXX)
endif()

# ---- 安装 (供 add_subdirectory 之外的可选安装; ROS 包用 add_subdirectory 复用, 不依赖导出) ----
install(TARGETS rosiwit_slam
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(ROSIWIT_SLAM_STANDALONE)
    # ---- 离线工具 ----
    foreach(tool grid_map_tool grid_map_post localization_eval traj_eval reloc_bench)
        add_executable(${tool} tools/${tool}.cpp)
        target_link_libraries(${tool} PRIVATE rosiwit_slam)
    endforeach()

    # 走廊打滑诊断仅显式构建，不加入默认产物或 ROS 节点。
    add_executable(corridor_slip_probe EXCLUDE_FROM_ALL tools/corridor_slip_probe.cpp)
    target_link_libraries(corridor_slip_probe PRIVATE rosiwit_slam)
    add_executable(localization_straight_probe EXCLUDE_FROM_ALL tools/localization_straight_probe.cpp)
    target_link_libraries(localization_straight_probe PRIVATE rosiwit_slam)

    # ---- 测试 (算法独立验证) ----
    enable_testing()
    find_package(GTest QUIET)
    if(GTest_FOUND)
        file(GLOB TEST_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp)
        foreach(ts ${TEST_SOURCES})
            get_filename_component(tname ${ts} NAME_WE)
            add_executable(${tname} ${ts})
            target_link_libraries(${tname} PRIVATE rosiwit_slam GTest::gtest GTest::gtest_main)
            # 与 ROS1 包同名测试保持一致: 需要出厂 default.yaml 的测试从仓库内
            # ros1_ws/src/rosiwit_slam_ros1/config 取, 不依赖运行目录 (2026-12-24).
            if(tname STREQUAL "test_localization_debug_state")
                target_compile_definitions(${tname} PRIVATE
                    ROSIWIT_ROS1_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../ros1_ws/src/rosiwit_slam_ros1/config")
            endif()
            if(tname STREQUAL "test_mapping_frontend_config" AND Sophus_FOUND)
                target_include_directories(${tname} PRIVATE ${Sophus_INCLUDE_DIRS})
            endif()
            add_test(NAME ${tname} COMMAND ${tname})
        endforeach()
        message(STATUS "rosiwit_slam standalone: ${ROSIWIT_SLAM_STANDALONE}, tests enabled")
    else()
        message(STATUS "GTest not found — core tests disabled")
    endif()
endif()
