// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <mcap/writer.hpp>

#include "rosiwit_recorder/options.hpp"

namespace rosiwit_recorder {

/// Description of one topic, resolved by the ROS-specific layer.
/// Per-topic bookkeeping needed for the rosbag2 metadata.yaml.
struct TopicRecord {
  std::string type;
  std::string serialization;
  std::string offered_qos_profiles;
  std::uint64_t message_count{0};
};

/// Per-file bookkeeping needed for the rosbag2 metadata.yaml.
struct FileRecord {
  std::string path;
  std::uint64_t start_ns{0};
  std::uint64_t end_ns{0};
  std::uint64_t message_count{0};
};

struct ChannelSpec {
  std::string topic;
  std::string message_encoding;    ///< "cdr" (ROS 2) or "ros1"
  std::string schema_name;         ///< sensor_msgs/msg/PointCloud2 or sensor_msgs/PointCloud2
  std::string schema_encoding;     ///< "ros2msg" or "ros1msg"
  std::string schema_data;         ///< concatenated .msg definitions
  std::string metadata_key;        ///< "offered_qos_profiles" (ROS 2) or "" (ROS 1)
  std::string metadata_value;
};

/// Owns one or more .mcap files and handles rotation + compression.
/// Not thread safe: the caller serialises write().
class Session {
public:
  explicit Session(Options options);
  ~Session();

  Session(const Session &) = delete;
  Session & operator=(const Session &) = delete;

  /// Creates the output directory and the first .mcap file.
  bool start(std::string * error);

  /// Writes one message; adds the channel/schema on first use per file.
  bool write(const ChannelSpec & spec, const void * data, std::size_t size,
             std::uint64_t log_time_ns);

  /// Writes one H.264/H.265 frame as a standard foxglove.CompressedVideo
  /// protobuf message. `data` must be Annex-B and contain one frame (keyframes
  /// include SPS/PPS).
  bool writeVideo(const std::string & topic, const std::string & frame_id,
                  const std::string & format, const void * data, std::size_t size,
                  std::uint64_t stamp_ns);

  /// Closes the current file (writes the MCAP summary/index).
  void stop();

  bool running() const { return writer_ != nullptr; }
  const std::string & directory() const { return directory_; }
  const std::string & current_file() const { return current_file_; }
  std::vector<std::string> files() const { return files_; }
  std::uint64_t message_count() const { return message_count_; }
  std::uint64_t bytes_written() const { return bytes_written_; }
  /// Non-fatal problems found while starting (e.g. compression not compiled in).
  const std::vector<std::string> & warnings() const { return warnings_; }
  /// Compression actually in use after normalisation ("none" if unavailable).
  const std::string & effective_compression() const { return options_.compression; }

private:
  bool open_next_file(std::string * error);
  bool maybe_rotate(std::uint64_t log_time_ns);
  void write_session_metadata() const;
  /// rosbag2-compatible metadata.yaml, so `ros2 bag info/play <dir>` works.
  void write_rosbag_metadata() const;

  Options options_;
  std::string directory_;
  std::string current_file_;
  std::vector<std::string> files_;

  std::unique_ptr<mcap::McapWriter> writer_;
  /// schema name -> id, valid for the current file only
  std::unordered_map<std::string, std::uint16_t> schema_ids_;
  /// topic -> channel id, valid for the current file only
  std::unordered_map<std::string, std::uint16_t> channel_ids_;

  std::uint64_t file_index_{0};
  std::uint64_t file_start_ns_{0};
  /// uncompressed payload bytes written to the current file (rotation basis)
  std::uint64_t file_bytes_{0};
  std::uint64_t message_count_{0};
  std::uint64_t bytes_written_{0};
  std::vector<std::string> warnings_;
  std::unordered_map<std::string, TopicRecord> topics_;
  std::vector<FileRecord> files_detail_;
};

}  // namespace rosiwit_recorder
