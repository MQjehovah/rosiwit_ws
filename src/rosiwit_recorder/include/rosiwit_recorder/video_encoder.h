#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace rosiwit_recorder {

/// Hardware/software H.264 encoder configuration. `element` is a GStreamer
/// encoder factory: typically `mpph264enc` on Rockchip, `v4l2h264enc` on
/// V4L2-M2M platforms, `nvv4l2h264enc` on Jetson, or `x264enc` for a dev
/// fallback. `extra_properties` is appended to the element in the pipeline
/// description (e.g. "rc-mode=1").
struct VideoEncoderConfig {
  int width = 0;
  int height = 0;
  int fps = 30;
  int bitrate_kbps = 4000;
  int gop = 30;
  std::string element = "mpph264enc";
  std::string extra_properties;
};

/// GStreamer-backed H.264 encoder. Emits Annex-B access units with SPS/PPS on
/// keyframes (h264parse config-interval=-1), suitable for
/// foxglove.CompressedVideo.
class VideoEncoder {
 public:
  using PacketCallback =
      std::function<void(const std::uint8_t * data, std::size_t size,
                         std::uint64_t pts_ns)>;

  VideoEncoder();
  ~VideoEncoder();

  VideoEncoder(const VideoEncoder &) = delete;
  VideoEncoder & operator=(const VideoEncoder &) = delete;

  /// True when the build has GStreamer support; the configured element may
  /// still be unavailable at runtime.
  static bool available();

  bool open(const VideoEncoderConfig & config, PacketCallback callback,
            std::string * error = nullptr);

  /// Pushes one contiguous BGR frame. The callback may run on a GStreamer
  /// streaming thread.
  bool encode(const std::uint8_t * bgr, std::size_t stride,
              std::uint64_t pts_ns, std::string * error = nullptr);

  void close();
  bool opened() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rosiwit_recorder
