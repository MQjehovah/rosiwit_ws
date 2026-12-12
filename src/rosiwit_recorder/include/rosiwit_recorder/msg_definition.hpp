// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <functional>
#include <string>

namespace rosiwit_recorder {

/// Resolves a ROS package name to its share directory. Injected so the parser
/// can be unit tested without a ROS installation.
using PackageShareResolver = std::function<std::string(const std::string & package)>;

struct MessageDefinition {
  /// pkg/msg/Type, as written into the MCAP Schema record.
  std::string schema_name;
  /// Top-level .msg text followed by each dependency as
  ///   ========================================(80)
  ///   MSG: pkg/Type
  ///   <text>
  std::string text;
};

/// Build the concatenated `ros2msg` schema body for a message type
/// (e.g. "sensor_msgs/msg/PointCloud2"). Reads <pkg>/msg/<Type>.msg from the
/// share directories supplied by `share_dir`.
bool load_message_definition(const std::string & type_name,
                             const PackageShareResolver & share_dir,
                             MessageDefinition * out, std::string * error);

/// Exposed for tests: list the message types referenced by one .msg file.
/// `package` is the package the file belongs to, used for unqualified types.
std::vector<std::string> referenced_types(const std::string & package,
                                          const std::string & msg_text);

}  // namespace rosiwit_recorder
