// Standalone exercise of Session: no ROS required.
// Writes synthetic messages so the produced .mcap can be inspected by external
// tools (mcap CLI / python mcap), which is how we check the format details.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "rosiwit_recorder/session.hpp"

int main(int argc, char ** argv) {
  rosiwit_recorder::Options options;
  options.output_dir = argc > 1 ? argv[1] : "/tmp/mcap_test";
  options.bag_prefix = argc > 2 ? argv[2] : "t1";
  options.compression = argc > 3 ? argv[3] : "zstd";
  options.profile = "ros2";
  options.chunk_size = 4096;          // tiny, to force several chunks
  options.max_bag_size = 120 * 1024;  // tiny, to force rotation
  options.max_bag_duration = 0.0;

  rosiwit_recorder::Session session(options);
  std::string error;
  if (!session.start(&error)) {
    std::fprintf(stderr, "start failed: %s\n", error.c_str());
    return 1;
  }

  rosiwit_recorder::ChannelSpec cloud;
  cloud.topic = "/livox/lidar";
  cloud.message_encoding = "cdr";
  cloud.schema_name = "sensor_msgs/msg/PointCloud2";
  cloud.schema_encoding = "ros2msg";
  cloud.schema_data = "std_msgs/Header header\nuint32 height\nuint32 width\n";
  cloud.metadata_key = "offered_qos_profiles";
  cloud.metadata_value =
      "history: keep_last\ndepth: 5\nreliability: reliable\ndurability: volatile\n";

  rosiwit_recorder::ChannelSpec imu;
  imu.topic = "/livox/imu";
  imu.message_encoding = "cdr";
  imu.schema_name = "sensor_msgs/msg/Imu";
  imu.schema_encoding = "ros2msg";
  imu.schema_data = "std_msgs/Header header\nfloat64[9] linear_acceleration_covariance\n";
  imu.metadata_key = "offered_qos_profiles";
  imu.metadata_value =
      "history: keep_last\ndepth: 10\nreliability: best_effort\ndurability: volatile\n";

  std::vector<char> payload(1024, 'x');
  const auto base = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count());

  for (int i = 0; i < 400; ++i) {
    std::memcpy(payload.data(), &i, sizeof(i));
    if (!session.write(cloud, payload.data(), payload.size(), base + i * 1000000ULL)) {
      std::fprintf(stderr, "write cloud failed at %d\n", i);
      return 1;
    }
    if (!session.write(imu, payload.data(), 128, base + i * 1000000ULL)) {
      std::fprintf(stderr, "write imu failed at %d\n", i);
      return 1;
    }
  }
  session.stop();

  std::printf("dir=%s\nfiles=%zu\nmessages=%llu\nbytes=%llu\n", session.directory().c_str(),
              session.files().size(),
              static_cast<unsigned long long>(session.message_count()),
              static_cast<unsigned long long>(session.bytes_written()));
  for (const auto & file : session.files()) std::printf("  %s\n", file.c_str());
  return 0;
}
