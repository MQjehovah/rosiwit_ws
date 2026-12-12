#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace rosiwit_recorder {

/// One MCAP message delivered by Reader::read_all().
struct ReadMessage {
  std::string topic;
  std::string schema_name;
  std::string schema_encoding;
  std::string message_encoding;
  std::uint64_t log_time_ns{0};
  std::vector<std::uint8_t> data;
};

/// Streaming MCAP reader. Messages are delivered in log-time order via a
/// callback so the caller can decide whether to buffer, publish, or decode.
class Reader {
 public:
  Reader();
  ~Reader();

  Reader(const Reader &) = delete;
  Reader & operator=(const Reader &) = delete;

  bool open(const std::string & path, std::string * error = nullptr);
  void close();

  /// Iterates all messages. Returning false from the callback stops iteration.
  bool read_all(const std::function<bool(const ReadMessage &)> & callback,
                std::string * error = nullptr);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rosiwit_recorder
