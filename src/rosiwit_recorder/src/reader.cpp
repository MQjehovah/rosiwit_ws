#include "rosiwit_recorder/reader.hpp"

#include <mcap/reader.hpp>

namespace rosiwit_recorder {

struct Reader::Impl {
  mcap::McapReader reader;
};

Reader::Reader() : impl_(new Impl) {}

Reader::~Reader() { close(); }

bool Reader::open(const std::string & path, std::string * error) {
  close();
  const mcap::Status status = impl_->reader.open(path);
  if (!status.ok()) {
    if (error != nullptr) *error = status.message;
    return false;
  }
  return true;
}

void Reader::close() { impl_->reader.close(); }

bool Reader::read_all(
    const std::function<bool(const ReadMessage &)> & callback,
    std::string * error) {
  auto view = impl_->reader.readMessages();
  for (const auto & item : view) {
    ReadMessage message;
    message.topic = item.channel->topic;
    message.message_encoding = item.channel->messageEncoding;
    if (item.schema) {
      message.schema_name = item.schema->name;
      message.schema_encoding = item.schema->encoding;
    }
    message.log_time_ns = item.message.logTime;
    const auto * data = reinterpret_cast<const std::uint8_t *>(item.message.data);
    message.data.assign(data, data + item.message.dataSize);
    if (!callback(message)) break;
  }

  const mcap::Status status = view.status();
  if (!status.ok()) {
    if (error != nullptr) *error = status.message;
    return false;
  }
  return true;
}

}  // namespace rosiwit_recorder
