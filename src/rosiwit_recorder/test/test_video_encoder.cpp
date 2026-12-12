// Encoder smoke test: pushes synthetic BGR frames through GStreamer and checks
// that the output is Annex-B H.264 with SPS/PPS on the keyframe. Runs with
// x264enc by default; override with ROSIWIT_TEST_ENCODER=mpph264enc on target.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rosiwit_recorder/video_encoder.h"

namespace {

struct Packet {
  std::vector<std::uint8_t> bytes;
  std::uint64_t pts = 0;
};

// Returns the offset just after a 00 00 01 / 00 00 00 01 start code, or 0.
std::size_t nal_start(const std::vector<std::uint8_t> & data, std::size_t from) {
  for (std::size_t i = from; i + 2 < data.size(); ++i) {
    if (data[i] != 0 || data[i + 1] != 0) continue;
    if (data[i + 2] == 1) return i + 3;
    if (data[i + 2] == 0 && i + 3 < data.size() && data[i + 3] == 1) {
      return i + 4;
    }
  }
  return 0;
}

bool has_nal_type(const std::vector<std::uint8_t> & data, int type) {
  std::size_t pos = nal_start(data, 0);
  while (pos != 0 && pos < data.size()) {
    if ((data[pos] & 0x1f) == type) return true;
    pos = nal_start(data, pos);
  }
  return false;
}

}  // namespace

int main() {
  if (!rosiwit_recorder::VideoEncoder::available()) {
    std::printf("SKIP: built without GStreamer\n");
    return 77;
  }

  const char * env = std::getenv("ROSIWIT_TEST_ENCODER");
  const std::string element = env != nullptr ? env : "x264enc";

  rosiwit_recorder::VideoEncoderConfig config;
  config.width = 320;
  config.height = 240;
  config.fps = 10;
  config.bitrate_kbps = 500;
  config.gop = 10;
  config.element = element;

  std::mutex mutex;
  std::vector<Packet> packets;
  rosiwit_recorder::VideoEncoder encoder;
  std::string error;
  if (!encoder.open(
          config,
          [&mutex, &packets](const std::uint8_t * data, std::size_t size,
                             std::uint64_t pts) {
            std::lock_guard<std::mutex> lock(mutex);
            packets.emplace_back();
            packets.back().bytes.assign(data, data + size);
            packets.back().pts = pts;
          },
          &error)) {
    std::printf("SKIP: encoder %s unavailable: %s\n", element.c_str(),
                error.c_str());
    return 77;
  }

  std::vector<std::uint8_t> frame(static_cast<std::size_t>(config.width) * 3 *
                                  config.height);
  for (int i = 0; i < 30; ++i) {
    for (int y = 0; y < config.height; ++y) {
      for (int x = 0; x < config.width; ++x) {
        const std::size_t p = (static_cast<std::size_t>(y) * config.width + x) * 3;
        frame[p + 0] = static_cast<std::uint8_t>((x + i * 4) & 0xff);
        frame[p + 1] = static_cast<std::uint8_t>((y + i * 4) & 0xff);
        frame[p + 2] = static_cast<std::uint8_t>((x + y + i * 8) & 0xff);
      }
    }
    if (!encoder.encode(frame.data(), config.width * 3,
                        static_cast<std::uint64_t>(i) * 100000000ULL, &error)) {
      std::printf("FAIL: encode: %s\n", error.c_str());
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!packets.empty()) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  encoder.close();

  std::vector<Packet> result;
  {
    std::lock_guard<std::mutex> lock(mutex);
    result = packets;
  }
  if (result.empty()) {
    std::printf("FAIL: no encoded packets (element=%s)\n", element.c_str());
    return 1;
  }
  if (nal_start(result.front().bytes, 0) == 0) {
    std::printf("FAIL: first packet is not Annex-B\n");
    return 1;
  }

  bool sps = false;
  bool pps = false;
  bool idr = false;
  for (const auto & packet : result) {
    sps = sps || has_nal_type(packet.bytes, 7);
    pps = pps || has_nal_type(packet.bytes, 8);
    idr = idr || has_nal_type(packet.bytes, 5);
  }
  if (!sps || !pps || !idr) {
    std::printf("FAIL: missing SPS=%d PPS=%d IDR=%d in %zu packets\n", sps, pps,
                idr, result.size());
    return 1;
  }
  for (std::size_t i = 1; i < result.size(); ++i) {
    if (result[i].pts < result[i - 1].pts) {
      std::printf("FAIL: PTS went backwards\n");
      return 1;
    }
  }

  std::printf("OK: %s, %zu packets, first=%zu B, sps=%d pps=%d idr=%d\n",
              element.c_str(), result.size(), result.front().bytes.size(), sps,
              pps, idr);
  return 0;
}
