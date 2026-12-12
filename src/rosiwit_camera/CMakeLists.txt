cmake_minimum_required(VERSION 3.10)
project(rosiwit_camera VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(ROSIWIT_CAMERA_STANDALONE ON)
else()
    set(ROSIWIT_CAMERA_STANDALONE OFF)
endif()

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

add_library(rosiwit_camera src/mei_camera_model.cpp src/capture_health.cpp)
set_target_properties(rosiwit_camera PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rosiwit_camera PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(TARGET Eigen3::Eigen)
    target_link_libraries(rosiwit_camera PUBLIC Eigen3::Eigen)
else()
    target_include_directories(rosiwit_camera PUBLIC ${EIGEN3_INCLUDE_DIR})
endif()
target_link_libraries(rosiwit_camera PUBLIC ${OpenCV_LIBS})

install(TARGETS rosiwit_camera ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(ROSIWIT_CAMERA_STANDALONE)
    enable_testing()
    find_package(GTest QUIET)
    if(GTest_FOUND)
        add_executable(test_mei_camera_model test/test_mei_camera_model.cpp)
        target_compile_definitions(test_mei_camera_model PRIVATE
            TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
        target_link_libraries(test_mei_camera_model PRIVATE
            rosiwit_camera GTest::gtest GTest::gtest_main Threads::Threads)
        add_test(NAME test_mei_camera_model COMMAND test_mei_camera_model)

        add_executable(test_capture_health test/test_capture_health.cpp)
        target_link_libraries(test_capture_health PRIVATE
            rosiwit_camera GTest::gtest GTest::gtest_main Threads::Threads)
        add_test(NAME test_capture_health COMMAND test_capture_health)
        message(STATUS "rosiwit_camera standalone: tests enabled")
    else()
        message(STATUS "GTest not found - camera core tests disabled")
    endif()
endif()
