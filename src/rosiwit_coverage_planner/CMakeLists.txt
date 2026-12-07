# ============================================================================
# rosiwit_coverage_planner — 覆盖路径规划算法核心 (ROS 无关)
#   独立开发/测试/验证:  cd src/rosiwit_coverage_planner && cmake -S . -B build && cmake --build build && ctest --test-dir build
#   ROS 接口包 (rosiwit_coverage_planner_ros2) 以 add_subdirectory 内联复用本库。
#   本目录含 COLCON_IGNORE, 不被 colcon 单独构建 (由接口包内联构建)。
# ============================================================================
cmake_minimum_required(VERSION 3.16)
project(rosiwit_coverage_planner VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(ROSIWIT_COVERAGE_STANDALONE ON)
else()
    set(ROSIWIT_COVERAGE_STANDALONE OFF)
endif()

# ---- 依赖 ----
find_package(OpenCV REQUIRED)

# ---- 源文件 ----
file(GLOB_RECURSE CORE_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)

# ---- 核心库 ----
add_library(rosiwit_coverage_planner ${CORE_SOURCES})
set_target_properties(rosiwit_coverage_planner PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rosiwit_coverage_planner PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rosiwit_coverage_planner PUBLIC ${OpenCV_LIBS})
target_compile_options(rosiwit_coverage_planner PRIVATE -pipe)

# ---- 安装 ----
install(TARGETS rosiwit_coverage_planner
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(ROSIWIT_COVERAGE_STANDALONE)
    # ---- 离线工具: 多边形区域 -> 覆盖路径 CSV + 指标 ----
    add_executable(polygon_coverage_dump
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/polygon_coverage_dump.cpp)
    target_link_libraries(polygon_coverage_dump PRIVATE rosiwit_coverage_planner)

    # ---- 离线工具: ROS 栅格地图 (PGM) -> 自动提取自由区 + 全覆盖路径 ----
    add_executable(map_coverage_plan
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/map_coverage_plan.cpp)
    target_link_libraries(map_coverage_plan PRIVATE rosiwit_coverage_planner)

    # ---- 测试 (算法独立验证) ----
    enable_testing()
    find_package(GTest QUIET)
    if(GTest_FOUND)
        # CMake 3.20+ 提供 GTest::gtest / GTest::gtest_main;
        # CMake 3.16 的 FindGTest 提供 GTest::GTest / GTest::Main。
        # 两种都兼容, 避免旧工具链下测试无法配置。
        if(TARGET GTest::gtest)
            set(COV_GTEST_LIBS GTest::gtest GTest::gtest_main)
        elseif(TARGET GTest::GTest)
            set(COV_GTEST_LIBS GTest::GTest GTest::Main)
        else()
            set(COV_GTEST_LIBS ${GTEST_LIBRARIES} ${GTEST_MAIN_LIBRARIES})
        endif()
        file(GLOB TEST_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp)
        foreach(ts ${TEST_SOURCES})
            get_filename_component(tname ${ts} NAME_WE)
            add_executable(${tname} ${ts})
            target_include_directories(${tname} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tools)
            target_link_libraries(${tname} PRIVATE rosiwit_coverage_planner
                ${COV_GTEST_LIBS})
            add_test(NAME ${tname} COMMAND ${tname})
        endforeach()
        message(STATUS "rosiwit_coverage_planner standalone: ${ROSIWIT_COVERAGE_STANDALONE}, tests enabled")
    else()
        message(STATUS "GTest not found — core tests disabled")
    endif()
endif()
