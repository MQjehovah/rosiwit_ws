// SPDX-License-Identifier: Apache-2.0
#include "rosiwit_recorder/session.hpp"

#include <chrono>
#include <cstdlib>
#include <ctime>
#if defined(__GNUC__) && __GNUC__ < 8
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#include <filesystem>
namespace fs = std::filesystem;
#endif
#include <fstream>
#include <iomanip>
#include <sstream>
#include <system_error>


namespace rosiwit_recorder {
namespace {

mcap::Compression to_compression(const std::string & name) {
  if (name == "none" || name.empty()) return mcap::Compression::None;
  if (name == "lz4") return mcap::Compression::Lz4;
  if (name == "zstd") return mcap::Compression::Zstd;
  return mcap::Compression::Zstd;
}

mcap::CompressionLevel to_level(int index) {
  switch (index) {
    case 0: return mcap::CompressionLevel::Fastest;
    case 1: return mcap::CompressionLevel::Fast;
    case 3: return mcap::CompressionLevel::Slow;
    case 4: return mcap::CompressionLevel::Slowest;
    default: return mcap::CompressionLevel::Default;
  }
}

void pb_varint(std::vector<std::uint8_t> & out, std::uint64_t value) {
  while (value >= 0x80) {
    out.push_back(static_cast<std::uint8_t>(value) | 0x80);
    value >>= 7;
  }
  out.push_back(static_cast<std::uint8_t>(value));
}

void pb_tag(std::vector<std::uint8_t> & out, int field, int wire) {
  pb_varint(out, (static_cast<std::uint64_t>(field) << 3) | wire);
}

void pb_string(std::vector<std::uint8_t> & out, int field,
               const std::string & value) {
  pb_tag(out, field, 2);
  pb_varint(out, value.size());
  out.insert(out.end(), value.begin(), value.end());
}

void pb_bytes(std::vector<std::uint8_t> & out, int field, const void * data,
              std::size_t size) {
  pb_tag(out, field, 2);
  pb_varint(out, size);
  const auto * bytes = static_cast<const std::uint8_t *>(data);
  out.insert(out.end(), bytes, bytes + size);
}

void pb_timestamp(std::vector<std::uint8_t> & out, int field,
                  std::uint64_t stamp_ns) {
  std::vector<std::uint8_t> ts;
  pb_tag(ts, 1, 0);
  pb_varint(ts, stamp_ns / 1000000000ULL);
  pb_tag(ts, 2, 0);
  pb_varint(ts, stamp_ns % 1000000000ULL);
  pb_bytes(out, field, ts.data(), ts.size());
}

std::string timestamp_now() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &tt);
#else
  localtime_r(&tt, &tm);
#endif
  std::ostringstream out;
  out << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return out.str();
}

/// Escape a string for a YAML double-quoted scalar (the QoS blob has newlines).
std::string yaml_quote(const std::string & value) {
  std::string out = "\"";
  for (const char c : value) {
    switch (c) {
      case '\\': out += "\\\\"; break;
      case '"': out += "\\\""; break;
      case '\n': out += "\\n"; break;
      case '\t': out += "\\t"; break;
      default: out += c;
    }
  }
  out += "\"";
  return out;
}

}  // namespace

std::string expand_home(const std::string & path) {
  if (path.empty() || path[0] != '~') return path;
  const char * home = std::getenv("HOME");
  if (home == nullptr) return path;
  if (path.size() == 1) return home;
  if (path[1] == '/') return std::string(home) + path.substr(1);
  return path;
}

Session::Session(Options options) : options_(std::move(options)) {
  options_.output_dir = expand_home(options_.output_dir);
}

Session::~Session() { stop(); }

bool Session::start(std::string * error) {
  stop();
  warnings_.clear();

  // Falling back silently would produce an uncompressed file while the caller
  // believes zstd was used, so downgrade explicitly and report it.
#if defined(MCAP_COMPRESSION_NO_ZSTD)
  if (options_.compression == "zstd") {
    options_.compression = "none";
    warnings_.emplace_back("built without zstd: recording uncompressed");
  }
#endif
#if defined(MCAP_COMPRESSION_NO_LZ4)
  if (options_.compression == "lz4") {
    options_.compression = "none";
    warnings_.emplace_back("built without lz4: recording uncompressed");
  }
#endif
  schema_ids_.clear();
  channel_ids_.clear();
  files_.clear();
  file_index_ = 0;
  message_count_ = 0;
  bytes_written_ = 0;
  topics_.clear();
  files_detail_.clear();

  directory_ = (fs::path(options_.output_dir) / (options_.bag_prefix + "_" + timestamp_now())).string();
  std::error_code ec;
  fs::create_directories(directory_, ec);
  if (ec) {
    if (error != nullptr) *error = "cannot create " + directory_ + ": " + ec.message();
    return false;
  }
  write_session_metadata();
  return open_next_file(error);
}

bool Session::open_next_file(std::string * error) {
  if (writer_) {
    writer_->close();
    writer_.reset();
  }
  schema_ids_.clear();
  channel_ids_.clear();
  file_start_ns_ = 0;
  file_bytes_ = 0;

  current_file_ = (fs::path(directory_) /
                   ("data_" + std::to_string(file_index_++) + ".mcap")).string();

  auto writer = std::make_unique<mcap::McapWriter>();
  mcap::McapWriterOptions mcap_options(options_.profile);
  mcap_options.compression = to_compression(options_.compression);
  mcap_options.chunkSize = options_.chunk_size;
  if (options_.compression_level >= 0) {
    mcap_options.compressionLevel = to_level(options_.compression_level);
  }

  const mcap::Status status = writer->open(current_file_, mcap_options);
  if (!status.ok()) {
    if (error != nullptr) *error = "cannot open " + current_file_ + ": " + status.message;
    return false;
  }
  writer_ = std::move(writer);
  files_.push_back(current_file_);
  files_detail_.push_back(FileRecord{fs::path(current_file_).filename().string(), 0, 0, 0});
  return true;
}

bool Session::write(const ChannelSpec & spec, const void * data, std::size_t size,
                    std::uint64_t log_time_ns) {
  if (!writer_) return false;

  auto channel = channel_ids_.find(spec.topic);
  if (channel == channel_ids_.end()) {
    std::uint16_t schema_id = 0;
    if (!spec.schema_data.empty() && !spec.schema_name.empty()) {
      const auto known = schema_ids_.find(spec.schema_name);
      if (known != schema_ids_.end()) {
        schema_id = known->second;
      } else {
        mcap::Schema schema(spec.schema_name, spec.schema_encoding, spec.schema_data);
        writer_->addSchema(schema);
        schema_id = schema.id;
        schema_ids_.emplace(spec.schema_name, schema_id);
      }
    }
    mcap::Channel mcap_channel(spec.topic, spec.message_encoding, schema_id);
    if (!spec.metadata_key.empty()) {
      mcap_channel.metadata.emplace(spec.metadata_key, spec.metadata_value);
    }
    writer_->addChannel(mcap_channel);
    channel = channel_ids_.emplace(spec.topic, mcap_channel.id).first;

    TopicRecord & record = topics_[spec.topic];
    record.type = spec.schema_name;
    record.serialization = spec.message_encoding;
    record.offered_qos_profiles = spec.metadata_value;
  }

  mcap::Message message;
  message.channelId = channel->second;
  message.logTime = log_time_ns;
  message.publishTime = log_time_ns;
  message.data = static_cast<const std::byte *>(data);
  message.dataSize = size;

  const mcap::Status status = writer_->write(message);
  if (!status.ok()) return false;

  ++message_count_;
  bytes_written_ += size;
  file_bytes_ += size;
  if (file_start_ns_ == 0) file_start_ns_ = log_time_ns;

  ++topics_[spec.topic].message_count;
  if (!files_detail_.empty()) {
    FileRecord & file = files_detail_.back();
    if (file.message_count == 0) file.start_ns = log_time_ns;
    file.end_ns = log_time_ns;
    ++file.message_count;
  }
  return maybe_rotate(log_time_ns);
}

bool Session::writeVideo(const std::string & topic, const std::string & frame_id,
                         const std::string & format, const void * data,
                         std::size_t size, std::uint64_t stamp_ns) {
  static const char * kSchema = R"PROTO(syntax = "proto3";
package foxglove;
import "google/protobuf/timestamp.proto";
message CompressedVideo {
  google.protobuf.Timestamp timestamp = 1;
  string frame_id = 2;
  bytes data = 3;
  string format = 4;
}
)PROTO";

  ChannelSpec spec;
  spec.topic = topic;
  spec.message_encoding = "protobuf";
  spec.schema_encoding = "protobuf";
  spec.schema_name = "foxglove.CompressedVideo";
  spec.schema_data = kSchema;

  std::vector<std::uint8_t> payload;
  pb_timestamp(payload, 1, stamp_ns);
  pb_string(payload, 2, frame_id);
  pb_bytes(payload, 3, data, size);
  pb_string(payload, 4, format.empty() ? "h264" : format);
  return write(spec, payload.data(), payload.size(), stamp_ns);
}

bool Session::maybe_rotate(std::uint64_t log_time_ns) {
  bool rotate = false;

  // Split on the payload we have written, not on the on-disk size: with chunk
  // buffering + compression the file size lags far behind and the split would
  // happen at an unpredictable point.
  if (options_.max_bag_size > 0 &&
      file_bytes_ >= static_cast<std::uint64_t>(options_.max_bag_size)) {
    rotate = true;
  }
  if (!rotate && options_.max_bag_duration > 0.0 && file_start_ns_ != 0 &&
      log_time_ns > file_start_ns_) {
    const double seconds = static_cast<double>(log_time_ns - file_start_ns_) / 1e9;
    if (seconds >= options_.max_bag_duration) rotate = true;
  }

  if (!rotate) return true;
  write_rosbag_metadata();
  std::string error;
  return open_next_file(&error);
}

void Session::stop() {
  if (!writer_) return;
  writer_->close();
  writer_.reset();
  write_rosbag_metadata();
}

void Session::write_rosbag_metadata() const {
  // Only ROS 2 bags get a rosbag2 metadata.yaml: rosbag2 cannot play ROS 1
  // messages back, so for profile ros1 it would only be misleading.
  if (options_.profile != "ros2" || directory_.empty()) return;

  std::uint64_t start_ns = 0;
  std::uint64_t end_ns = 0;
  std::uint64_t total = 0;
  for (const auto & file : files_detail_) {
    if (file.message_count == 0) continue;
    if (start_ns == 0 || file.start_ns < start_ns) start_ns = file.start_ns;
    if (file.end_ns > end_ns) end_ns = file.end_ns;
    total += file.message_count;
  }

  std::ofstream out(fs::path(directory_) / "metadata.yaml");
  if (!out) return;

  out << "rosbag2_bagfile_information:\n";
  out << "  version: 5\n";
  out << "  storage_identifier: mcap\n";
  out << "  duration:\n    nanoseconds: " << (end_ns > start_ns ? end_ns - start_ns : 0) << "\n";
  out << "  starting_time:\n    nanoseconds_since_epoch: " << start_ns << "\n";
  out << "  message_count: " << total << "\n";

  if (topics_.empty()) {
    out << "  topics_with_message_count: []\n";
  } else {
    out << "  topics_with_message_count:\n";
    for (const auto & entry : topics_) {
      out << "    - topic_metadata:\n";
      out << "        name: " << entry.first << "\n";
      out << "        type: " << entry.second.type << "\n";
      out << "        serialization_format: " << entry.second.serialization << "\n";
      out << "        offered_qos_profiles: " << yaml_quote(entry.second.offered_qos_profiles)
          << "\n";
      out << "      message_count: " << entry.second.message_count << "\n";
    }
  }

  out << "  compression_format: \"\"\n";
  out << "  compression_mode: \"\"\n";
  out << "  relative_file_paths:\n";
  for (const auto & file : files_detail_) out << "    - " << file.path << "\n";
  out << "  files:\n";
  for (const auto & file : files_detail_) {
    out << "    - path: " << file.path << "\n";
    out << "      starting_time:\n        nanoseconds_since_epoch: " << file.start_ns << "\n";
    out << "      duration:\n        nanoseconds: "
        << (file.end_ns > file.start_ns ? file.end_ns - file.start_ns : 0) << "\n";
    out << "      message_count: " << file.message_count << "\n";
  }
}

void Session::write_session_metadata() const {
  const fs::path path = fs::path(directory_) / "session.yaml";
  std::ofstream out(path);
  if (!out) return;

  out << "created: " << timestamp_now() << "\n";
  out << "profile: " << options_.profile << "\n";
  out << "compression: " << options_.compression << "\n";
  out << "chunk_size: " << options_.chunk_size << "\n";
  out << "max_bag_size: " << options_.max_bag_size << "\n";
  out << "max_bag_duration: " << options_.max_bag_duration << "\n";
  out << "topics:\n";
  if (options_.topics.empty()) {
    out << "  - \"*(all except excludes)\"\n";
  } else {
    for (const auto & topic : options_.topics) out << "  - " << topic << "\n";
  }
  out << "exclude_topics:\n";
  for (const auto & topic : options_.exclude_topics) out << "  - " << topic << "\n";
}

}  // namespace rosiwit_recorder
