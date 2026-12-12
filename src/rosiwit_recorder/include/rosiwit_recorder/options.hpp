// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rosiwit_recorder {

/// Everything the recorder needs to know, filled from ROS parameters so the
/// same knobs work on ROS 1 (rosparam) and ROS 2 (declare_parameter).
struct Options {
  /// Root directory for recordings. "~" is expanded.
  std::string output_dir{"~/bags"};
  /// Directory name prefix; the timestamp is appended.
  std::string bag_prefix{"scan"};

  /// Topics to record. Empty = every topic on the graph (minus excludes).
  std::vector<std::string> topics;
  /// ECMAScript regexes; matching topics are skipped in "record everything" mode.
  std::vector<std::string> exclude_topics;

  /// "none" | "lz4" | "zstd" (chunk compression, not whole-file).
  std::string compression{"zstd"};
  /// MCAP CompressionLevel index: 0=Fastest 1=Fast 2=Default 3=Slow 4=Slowest, -1=leave default.
  int compression_level{-1};
  /// Target uncompressed chunk size in bytes.
  std::uint64_t chunk_size{1024 * 1024};

  /// Split into a new file when the current one reaches this size (bytes). 0 = off.
  std::int64_t max_bag_size{2LL * 1024 * 1024 * 1024};
  /// Split into a new file after this many seconds. 0 = off.
  double max_bag_duration{0.0};

  /// MCAP header profile: "ros2" or "ros1".
  std::string profile{"ros2"};
};

/// Expand a leading "~" to $HOME.
std::string expand_home(const std::string & path);

}  // namespace rosiwit_recorder
