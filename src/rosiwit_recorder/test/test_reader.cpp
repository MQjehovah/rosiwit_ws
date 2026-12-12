#include <cstdlib>
#include <iostream>
#include <string>

#include "rosiwit_recorder/reader.hpp"
#include "rosiwit_recorder/session.hpp"

int main() {
  const std::string root = "/tmp/rosiwit_recorder_reader_test";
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

  rosiwit_recorder::ChannelSpec spec;
  spec.topic = "/test";
  spec.message_encoding = "ros2";
  spec.schema_encoding = "ros2msg";
  spec.schema_name = "std_msgs/msg/String";
  spec.schema_data = "string data\n";
  const std::string payload = "hello";
  if (!session.write(spec, payload.data(), payload.size(), 123456789ULL)) {
    std::cerr << "write failed\n";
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
    if (m.topic == "/test" && m.schema_name == "std_msgs/msg/String" &&
        m.message_encoding == "ros2" && m.log_time_ns == 123456789ULL &&
        std::string(m.data.begin(), m.data.end()) == payload) {
      found = true;
    }
    return true;
  }, &error);
  if (!ok) {
    std::cerr << "read: " << error << "\n";
    return 1;
  }
  if (!found) {
    std::cerr << "message not found\n";
    return 1;
  }
  return 0;
}
