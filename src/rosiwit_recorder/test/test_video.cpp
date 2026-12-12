#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "rosiwit_recorder/reader.hpp"
#include "rosiwit_recorder/session.hpp"

int main() {
  const std::string root = "/tmp/rosiwit_recorder_video_test";
  (void)std::system(("rm -rf " + root).c_str());

  rosiwit_recorder::Options options;
  options.output_dir = root;
  options.bag_prefix = "test";
  options.compression = "none";
  options.profile = "ros2";
  options.max_bag_size = 0;
  options.max_bag_duration = 0.0;

  rosiwit_recorder::Session session(options);
  std::string error;
  if (!session.start(&error)) {
    std::cerr << "start: " << error << "\n";
    return 1;
  }

  const std::vector<std::uint8_t> frame{0x00, 0x00, 0x00, 0x01, 0x67, 0x42,
                                        0x00, 0x1e, 0x00, 0x00, 0x00, 0x01,
                                        0x65, 0x88, 0x84};
  if (!session.writeVideo("/video/test", "camera_fisheye_link", "h264",
                          frame.data(), frame.size(), 222222222ULL)) {
    std::cerr << "writeVideo failed\n";
    return 1;
  }
  session.stop();

  rosiwit_recorder::Reader reader;
  if (!reader.open(session.directory() + "/data_0.mcap", &error)) {
    std::cerr << "open: " << error << "\n";
    return 1;
  }

  bool found = false;
  const bool ok = reader.read_all([&](const rosiwit_recorder::ReadMessage & m) {
    if (m.topic == "/video/test" &&
        m.schema_name == "foxglove.CompressedVideo" &&
        m.schema_encoding == "protobuf" &&
        m.message_encoding == "protobuf" &&
        m.log_time_ns == 222222222ULL) {
      const auto it = std::search(m.data.begin(), m.data.end(),
                                  frame.begin(), frame.end());
      if (it != m.data.end()) found = true;
    }
    return true;
  }, &error);
  if (!ok) {
    std::cerr << "read: " << error << "\n";
    return 1;
  }
  if (!found) {
    std::cerr << "video message not found\n";
    return 1;
  }
  return 0;
}
