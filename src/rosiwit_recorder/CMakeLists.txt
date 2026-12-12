cmake_minimum_required(VERSION 3.10)
project(rosiwit_recorder CXX C)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(ROSIWIT_RECORDER_STANDALONE ON)
else()
  set(ROSIWIT_RECORDER_STANDALONE OFF)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(ROSIWIT_RECORDER_VENDORED_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR}/../../vendor/mcap/include)
if(NOT MCAP_INCLUDE_DIR AND EXISTS ${ROSIWIT_RECORDER_VENDORED_INCLUDE}/mcap/writer.hpp)
  set(MCAP_INCLUDE_DIR ${ROSIWIT_RECORDER_VENDORED_INCLUDE})
endif()
if(NOT MCAP_INCLUDE_DIR)
  find_path(MCAP_INCLUDE_DIR mcap/writer.hpp
    HINTS ${ROSIWIT_RECORDER_VENDORED_INCLUDE} /usr/local/include /usr/include)
endif()
if(NOT MCAP_INCLUDE_DIR)
  message(FATAL_ERROR "mcap/writer.hpp not found")
endif()

add_library(rosiwit_recorder_core STATIC
  src/session.cpp
  src/reader.cpp
  src/msg_definition.cpp
  src/mcap_impl.cpp
  src/video_encoder.cpp)
target_include_directories(rosiwit_recorder_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${MCAP_INCLUDE_DIR})

# Optional GStreamer H.264 encoder backend (mpph264enc / v4l2h264enc /
# nvv4l2h264enc / x264enc). Without the dev packages the core builds a stub.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(GSTREAMER QUIET
    gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)
endif()
if(GSTREAMER_FOUND)
  message(STATUS "GStreamer encoder backend: enabled")
  target_include_directories(rosiwit_recorder_core PUBLIC ${GSTREAMER_INCLUDE_DIRS})
  target_compile_options(rosiwit_recorder_core PUBLIC ${GSTREAMER_CFLAGS_OTHER})
  target_compile_definitions(rosiwit_recorder_core PUBLIC
    ROSIWIT_RECORDER_HAVE_GSTREAMER=1)
  target_link_libraries(rosiwit_recorder_core PUBLIC ${GSTREAMER_LIBRARIES})
else()
  message(STATUS "GStreamer encoder backend: disabled (raw image encoding unavailable)")
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9.0)
  target_link_libraries(rosiwit_recorder_core PUBLIC stdc++fs)
endif()

set(ROSIWIT_RECORDER_VENDOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../vendor)
option(ROSIWIT_RECORDER_USE_VENDORED_LZ4
       "Ignore the system lz4 and build the vendored copy (for old Ubuntu 18.04 lz4)" OFF)

option(ROSIWIT_RECORDER_ENABLE_ZSTD
       "Enable zstd compression (requires zstd >= 1.4; disable on Ubuntu 18.04)" ON)
if(ROSIWIT_RECORDER_ENABLE_ZSTD)
  find_library(ZSTD_LIBRARY NAMES zstd)
  if(ZSTD_LIBRARY)
    message(STATUS "zstd: system (${ZSTD_LIBRARY})")
    target_link_libraries(rosiwit_recorder_core PUBLIC ${ZSTD_LIBRARY})
  elseif(EXISTS ${ROSIWIT_RECORDER_VENDOR_DIR}/zstd/lib/decompress/zstd_decompress.c)
    message(STATUS "zstd: vendored (full source)")
    file(GLOB _zstd_sources
      ${ROSIWIT_RECORDER_VENDOR_DIR}/zstd/lib/common/*.c
      ${ROSIWIT_RECORDER_VENDOR_DIR}/zstd/lib/compress/*.c
      ${ROSIWIT_RECORDER_VENDOR_DIR}/zstd/lib/decompress/*.c)
    add_library(zstd_vendored STATIC ${_zstd_sources})
    target_include_directories(zstd_vendored PUBLIC ${ROSIWIT_RECORDER_VENDOR_DIR}/zstd/lib)
    target_compile_definitions(zstd_vendored PRIVATE
      XXH_NAMESPACE=ZSTD_ DEBUGLEVEL=0 ZSTD_MULTITHREAD=0)
    target_link_libraries(rosiwit_recorder_core PUBLIC zstd_vendored)
  else()
    message(FATAL_ERROR
      "zstd enabled but not found: install a zstd >= 1.4 dev package, or build with -DROSIWIT_RECORDER_ENABLE_ZSTD=OFF")
  endif()
else()
  message(STATUS "zstd: disabled (MCAP_COMPRESSION_NO_ZSTD)")
  target_compile_definitions(rosiwit_recorder_core PUBLIC MCAP_COMPRESSION_NO_ZSTD)
endif()

if(NOT ROSIWIT_RECORDER_USE_VENDORED_LZ4)
  find_library(LZ4_LIBRARY NAMES lz4)
endif()

if(LZ4_LIBRARY)
  message(STATUS "lz4: system (${LZ4_LIBRARY})")
  target_link_libraries(rosiwit_recorder_core PUBLIC ${LZ4_LIBRARY})
elseif(EXISTS ${ROSIWIT_RECORDER_VENDOR_DIR}/lz4/lib/lz4frame.h)
  message(STATUS "lz4: vendored")
  add_library(lz4_vendored STATIC
    ${ROSIWIT_RECORDER_VENDOR_DIR}/lz4/lib/lz4.c
    ${ROSIWIT_RECORDER_VENDOR_DIR}/lz4/lib/lz4hc.c
    ${ROSIWIT_RECORDER_VENDOR_DIR}/lz4/lib/lz4frame.c
    ${ROSIWIT_RECORDER_VENDOR_DIR}/lz4/lib/xxhash.c)
  target_include_directories(lz4_vendored PUBLIC ${ROSIWIT_RECORDER_VENDOR_DIR}/lz4/lib)
  target_link_libraries(rosiwit_recorder_core PUBLIC lz4_vendored)
else()
  message(FATAL_ERROR "lz4 not found: install liblz4-dev or use -DROSIWIT_RECORDER_USE_VENDORED_LZ4=ON")
endif()

if(ROSIWIT_RECORDER_STANDALONE)
  enable_testing()
  add_executable(test_session test/test_session.cpp)
  target_link_libraries(test_session PRIVATE rosiwit_recorder_core)
  add_executable(test_msg_definition test/test_msg_definition.cpp)
  target_link_libraries(test_msg_definition PRIVATE rosiwit_recorder_core)
  add_test(NAME msg_definition COMMAND test_msg_definition
           ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures)
  add_test(NAME session COMMAND test_session ${CMAKE_BINARY_DIR}/bags)

  add_executable(test_reader test/test_reader.cpp)
  target_link_libraries(test_reader PRIVATE rosiwit_recorder_core)
  add_test(NAME reader COMMAND test_reader)

  add_executable(test_video test/test_video.cpp)
  target_link_libraries(test_video PRIVATE rosiwit_recorder_core)
  add_test(NAME video COMMAND test_video)

  if(GSTREAMER_FOUND)
    add_executable(test_video_encoder test/test_video_encoder.cpp)
    target_link_libraries(test_video_encoder PRIVATE rosiwit_recorder_core)
    add_test(NAME video_encoder COMMAND test_video_encoder)
    set_tests_properties(video_encoder PROPERTIES SKIP_RETURN_CODE 77)
  endif()
endif()

install(TARGETS rosiwit_recorder_core ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
