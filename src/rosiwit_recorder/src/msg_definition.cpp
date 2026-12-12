// SPDX-License-Identifier: Apache-2.0
#include "rosiwit_recorder/msg_definition.hpp"

#include <algorithm>
#if defined(__GNUC__) && __GNUC__ < 8
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#include <filesystem>
namespace fs = std::filesystem;
#endif
#include <fstream>
#include <set>
#include <sstream>
#include <vector>


namespace rosiwit_recorder {
namespace {

const char kSeparator[] =
    "================================================================================";

bool is_builtin(const std::string & type) {
  static const std::set<std::string> kBuiltins = {
      "bool",   "byte",    "char",   "float32", "float64", "int8",  "uint8",
      "int16",  "uint16",  "int32",  "uint32",  "int64",   "uint64", "string",
      "wstring"};
  return kBuiltins.count(type) > 0;
}

std::string trim(const std::string & value) {
  const auto begin = value.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) return {};
  const auto end = value.find_last_not_of(" \t\r\n");
  return value.substr(begin, end - begin + 1);
}

/// "geometry_msgs/Point[]" -> "geometry_msgs/Point", "float64[9]" -> "float64"
std::string strip_array(const std::string & type) {
  const auto bracket = type.find('[');
  const std::string base = bracket == std::string::npos ? type : type.substr(0, bracket);
  return trim(base);
}

/// Split "pkg/msg/Type" or "pkg/Type" into {package, type}.
bool split_type(const std::string & type_name, std::string * package, std::string * name,
                std::string * error) {
  std::vector<std::string> parts;
  std::string current;
  for (const char c : type_name) {
    if (c == '/') {
      parts.push_back(current);
      current.clear();
    } else {
      current.push_back(c);
    }
  }
  parts.push_back(current);

  if (parts.size() == 2) {
    *package = parts[0];
    *name = parts[1];
  } else if (parts.size() == 3 && parts[1] == "msg") {
    *package = parts[0];
    *name = parts[2];
  } else {
    if (error != nullptr) *error = "unsupported message type name: " + type_name;
    return false;
  }
  if (package->empty() || name->empty()) {
    if (error != nullptr) *error = "unsupported message type name: " + type_name;
    return false;
  }
  return true;
}

bool read_text(const fs::path & path, std::string * out, std::string * error) {
  std::ifstream in(path);
  if (!in) {
    if (error != nullptr) *error = "cannot read " + path.string();
    return false;
  }
  std::ostringstream buffer;
  buffer << in.rdbuf();
  *out = buffer.str();
  return true;
}

}  // namespace

std::vector<std::string> referenced_types(const std::string & package,
                                          const std::string & msg_text) {
  std::vector<std::string> types;
  std::istringstream stream(msg_text);
  std::string line;
  while (std::getline(stream, line)) {
    const auto comment = line.find('#');
    if (comment != std::string::npos) line = line.substr(0, comment);
    line = trim(line);
    if (line.empty()) continue;
    if (line.find('=') != std::string::npos) continue;  // constant, not a field

    std::istringstream fields(line);
    std::string field_type;
    if (!(fields >> field_type)) continue;
    field_type = strip_array(field_type);
    if (field_type.empty() || is_builtin(field_type)) continue;

    if (field_type == "Header") {
      types.push_back("std_msgs/Header");
    } else if (field_type.find('/') != std::string::npos) {
      types.push_back(field_type);
    } else {
      types.push_back(package + "/" + field_type);  // same-package type
    }
  }
  return types;
}

bool load_message_definition(const std::string & type_name,
                             const PackageShareResolver & share_dir,
                             MessageDefinition * out, std::string * error) {
  std::string package;
  std::string name;
  if (!split_type(type_name, &package, &name, error)) return false;

  const std::string share = share_dir(package);
  if (share.empty()) {
    if (error != nullptr) *error = "package not found: " + package;
    return false;
  }

  std::string root_text;
  if (!read_text(fs::path(share) / "msg" / (name + ".msg"), &root_text, error)) return false;

  out->schema_name = package + "/msg/" + name;
  out->text = root_text;

  std::set<std::string> seen{package + "/" + name};
  std::vector<std::string> pending = referenced_types(package, root_text);
  for (std::size_t i = 0; i < pending.size(); ++i) {
    const std::string dep = pending[i];
    if (seen.count(dep) > 0) continue;
    seen.insert(dep);

    std::string dep_package;
    std::string dep_name;
    if (!split_type(dep, &dep_package, &dep_name, error)) return false;
    const std::string dep_share = share_dir(dep_package);
    if (dep_share.empty()) {
      if (error != nullptr) *error = "package not found: " + dep_package;
      return false;
    }
    std::string dep_text;
    if (!read_text(fs::path(dep_share) / "msg" / (dep_name + ".msg"), &dep_text, error)) {
      return false;
    }

    out->text += "\n";
    out->text += kSeparator;
    out->text += "\nMSG: ";
    out->text += dep_package + "/" + dep_name + "\n";
    out->text += dep_text;

    for (const auto & nested : referenced_types(dep_package, dep_text)) pending.push_back(nested);
  }
  return true;
}

}  // namespace rosiwit_recorder
