// Unit test for the schema builder, using a fake package tree.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#if defined(__GNUC__) && __GNUC__ < 8
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#include <filesystem>
namespace fs = std::filesystem;
#endif

#include "rosiwit_recorder/msg_definition.hpp"

static void write_file(const fs::path & path, const std::string & text) {
  fs::create_directories(path.parent_path());
  std::ofstream(path) << text;
}

/// Compares the builder output for real ROS message files against the checked-in
/// golden text, so the schema layout cannot drift unnoticed.
static int check_fixture(const fs::path & fixtures, const std::string & type,
                         const fs::path & expected) {
  auto resolver = [&fixtures](const std::string & package) {
    const fs::path dir = fixtures / package;
    return fs::exists(dir) ? dir.string() : std::string();
  };
  rosiwit_recorder::MessageDefinition definition;
  std::string error;
  if (!rosiwit_recorder::load_message_definition(type, resolver, &definition, &error)) {
    std::fprintf(stderr, "FAILED (%s): %s\n", type.c_str(), error.c_str());
    return 1;
  }
  std::ifstream in(expected);
  std::ostringstream buffer;
  buffer << in.rdbuf();
  if (definition.text != buffer.str()) {
    std::fprintf(stderr, "FAILED (%s): output differs from %s\n", type.c_str(),
                 expected.string().c_str());
    return 1;
  }
  if (definition.schema_name != type) {
    std::fprintf(stderr, "FAILED (%s): schema name is %s\n", type.c_str(),
                 definition.schema_name.c_str());
    return 1;
  }
  std::printf("fixture %-32s OK (%zu bytes)\n", type.c_str(), definition.text.size());
  return 0;
}

int main(int argc, char ** argv) {
  const fs::path root = fs::temp_directory_path() / "mcap_msgdef_test";
  fs::remove_all(root);

  write_file(root / "demo_msgs" / "msg" / "Cloud.msg",
             "std_msgs/Header header\nPoint32[] points # comment\nuint32 width\nint8 CONST=3\n");
  write_file(root / "demo_msgs" / "msg" / "Point32.msg", "float32 x\nfloat32 y\nfloat32 z\n");
  write_file(root / "std_msgs" / "msg" / "Header.msg",
             "builtin_interfaces/Time stamp\nstring frame_id\n");
  write_file(root / "builtin_interfaces" / "msg" / "Time.msg", "int32 sec\nuint32 nanosec\n");

  auto resolver = [&root](const std::string & package) {
    const fs::path dir = root / package;
    return fs::exists(dir) ? dir.string() : std::string();
  };

  rosiwit_recorder::MessageDefinition definition;
  std::string error;
  if (!rosiwit_recorder::load_message_definition("demo_msgs/msg/Cloud", resolver, &definition,
                                              &error)) {
    std::fprintf(stderr, "FAILED: %s\n", error.c_str());
    return 1;
  }

  std::printf("schema_name=%s\n---\n%s\n---\n", definition.schema_name.c_str(),
              definition.text.c_str());

  const std::string & text = definition.text;
  const bool ok = definition.schema_name == "demo_msgs/msg/Cloud" &&
                  text.rfind("std_msgs/Header header", 0) == 0 &&          // top first
                  text.find("MSG: std_msgs/Header") != std::string::npos &&
                  text.find("MSG: demo_msgs/Point32") != std::string::npos &&
                  text.find("MSG: builtin_interfaces/Time") != std::string::npos &&
                  text.find("int8 CONST=3") != std::string::npos &&         // constants kept
                  std::count(text.begin(), text.end(), '=') >= 80 * 3;     // three separators
  if (!ok) {
    std::printf("RESULT: FAILED (synthetic)\n");
    return 1;
  }

  // Real definitions, when the fixtures are available next to the test binary.
  const fs::path fixtures = argc > 1 ? fs::path(argv[1]) : fs::path("fixtures");
  if (fs::exists(fixtures)) {
    if (check_fixture(fixtures, "sensor_msgs/msg/PointCloud2",
                      fixtures / "expected_PointCloud2.txt") != 0) return 1;
    if (check_fixture(fixtures, "sensor_msgs/msg/CameraInfo",
                      fixtures / "expected_CameraInfo.txt") != 0) return 1;
  } else {
    std::printf("(fixtures not found at %s, skipping real-definition checks)\n",
                fixtures.string().c_str());
  }

  std::printf("RESULT: OK\n");
  return 0;
}
