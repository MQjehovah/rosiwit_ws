#include "rosiwit_recorder/video_encoder.h"

#include <cstring>
#include <mutex>

#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/video/video.h>

#include <sstream>
#endif

namespace rosiwit_recorder {

#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
namespace {

std::once_flag g_gst_init;
void init_gst() {
  std::call_once(g_gst_init, []() { gst_init(nullptr, nullptr); });
}

std::string element_properties(const VideoEncoderConfig & config) {
  std::ostringstream out;
  if (config.element == "mpph264enc") {
    // gst-rkmpp uses gop in frames and bps in bits/s.
    out << " gop=" << config.gop << " bps=" << (config.bitrate_kbps * 1000);
  } else if (config.element == "v4l2h264enc") {
    // V4L2 M2M controls are driver-specific; set the common bitrate control and
    // let the driver use its default GOP when present.
    out << " extra-controls=\"controls,video_bitrate="
        << (config.bitrate_kbps * 1000) << "\"";
  } else if (config.element == "nvv4l2h264enc") {
    out << " bitrate=" << (config.bitrate_kbps * 1000)
        << " iframeinterval=" << config.gop;
  } else if (config.element == "x264enc") {
    out << " tune=zerolatency speed-preset=ultrafast bitrate="
        << config.bitrate_kbps << " key-int-max=" << config.gop;
  }
  if (!config.extra_properties.empty()) out << " " << config.extra_properties;
  return out.str();
}

}  // namespace
#endif

struct VideoEncoder::Impl {
#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
  GstElement * pipeline = nullptr;
  GstElement * appsrc = nullptr;
  GstElement * appsink = nullptr;
  GstBus * bus = nullptr;
  VideoEncoderConfig config;
  PacketCallback callback;
  bool opened = false;
  std::mutex mutex;

  static GstFlowReturn on_new_sample(GstAppSink * sink, gpointer user_data) {
    auto * self = static_cast<Impl *>(user_data);
    GstSample * sample = gst_app_sink_pull_sample(sink);
    if (sample == nullptr) return GST_FLOW_ERROR;

    GstBuffer * buffer = gst_sample_get_buffer(sample);
    GstMapInfo map{};
    if (buffer != nullptr && gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      const std::uint64_t pts =
          GST_BUFFER_PTS_IS_VALID(buffer) ? GST_BUFFER_PTS(buffer) : 0;
      if (self->callback) {
        self->callback(reinterpret_cast<const std::uint8_t *>(map.data),
                       map.size, pts);
      }
      gst_buffer_unmap(buffer, &map);
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
  }
#else
  bool opened = false;
#endif
};

VideoEncoder::VideoEncoder() : impl_(new Impl) {}

VideoEncoder::~VideoEncoder() { close(); }

bool VideoEncoder::available() {
#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
  return true;
#else
  return false;
#endif
}

bool VideoEncoder::open(const VideoEncoderConfig & config,
                        PacketCallback callback, std::string * error) {
#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
  close();
  init_gst();
  if (config.width <= 0 || config.height <= 0 || config.fps <= 0) {
    if (error) *error = "invalid encoder dimensions/fps";
    return false;
  }

  GstElementFactory * factory =
      gst_element_factory_find(config.element.c_str());
  if (factory == nullptr) {
    if (error) *error = "GStreamer encoder element not found: " + config.element;
    return false;
  }
  gst_object_unref(factory);

  std::ostringstream description;
  description << "appsrc name=src is-live=true format=time "
              << "caps=video/x-raw,format=BGR,width=" << config.width
              << ",height=" << config.height << ",framerate=" << config.fps
              << "/1 ! videoconvert ! video/x-raw,format=NV12 ! "
              << config.element << element_properties(config)
              << " ! h264parse config-interval=-1 ! "
              << "video/x-h264,stream-format=byte-stream,alignment=au ! "
              << "appsink name=sink emit-signals=true sync=false max-buffers=4";

  GError * gerror = nullptr;
  GstElement * pipeline =
      gst_parse_launch(description.str().c_str(), &gerror);
  if (pipeline == nullptr) {
    if (error) {
      *error = gerror != nullptr ? gerror->message : "gst_parse_launch failed";
    }
    if (gerror != nullptr) g_error_free(gerror);
    return false;
  }

  GstElement * appsrc = gst_bin_get_by_name(GST_BIN(pipeline), "src");
  GstElement * appsink = gst_bin_get_by_name(GST_BIN(pipeline), "sink");
  if (appsrc == nullptr || appsink == nullptr) {
    if (error) *error = "GStreamer pipeline is missing appsrc/appsink";
    if (appsrc != nullptr) gst_object_unref(appsrc);
    if (appsink != nullptr) gst_object_unref(appsink);
    gst_object_unref(pipeline);
    return false;
  }

  impl_->config = config;
  impl_->callback = std::move(callback);
  impl_->bus = gst_element_get_bus(pipeline);
  g_object_set(appsink, "emit-signals", TRUE, nullptr);
  g_signal_connect(appsink, "new-sample",
                   G_CALLBACK(&Impl::on_new_sample), impl_.get());

  const GstStateChangeReturn state =
      gst_element_set_state(pipeline, GST_STATE_PLAYING);
  if (state == GST_STATE_CHANGE_FAILURE) {
    if (error) *error = "cannot start GStreamer encoder pipeline";
    gst_object_unref(appsrc);
    gst_object_unref(appsink);
    gst_object_unref(pipeline);
    return false;
  }
  // Do not block for PLAYING here: a live appsrc pipeline may only finish the
  // state change once the first buffer arrives. Pushing frames right away is
  // valid, and blocking would stall the ROS subscription and drop frames.

  impl_->pipeline = pipeline;
  impl_->appsrc = appsrc;
  impl_->appsink = appsink;
  impl_->opened = true;
  return true;
#else
  (void)config;
  (void)callback;
  if (error) *error = "built without GStreamer support";
  return false;
#endif
}

bool VideoEncoder::encode(const std::uint8_t * bgr, std::size_t stride,
                          std::uint64_t pts_ns, std::string * error) {
#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->opened || impl_->appsrc == nullptr) {
    if (error) *error = "encoder is not open";
    return false;
  }
  const std::size_t row_bytes =
      static_cast<std::size_t>(impl_->config.width) * 3;
  if (bgr == nullptr || stride < row_bytes) {
    if (error) *error = "invalid BGR frame buffer";
    return false;
  }

  // OpenCV rows can be padded; always hand GStreamer a compact buffer.
  const gsize size =
      static_cast<gsize>(row_bytes) * static_cast<gsize>(impl_->config.height);
  GstBuffer * buffer = gst_buffer_new_allocate(nullptr, size, nullptr);
  if (buffer == nullptr) {
    if (error) *error = "cannot allocate GStreamer buffer";
    return false;
  }

  // Surface asynchronous pipeline failures (missing device, unsupported caps,
  // hardware encoder error) on the next frame instead of silently producing
  // no output.
  if (impl_->bus != nullptr) {
    GstMessage * message =
        gst_bus_pop_filtered(impl_->bus, GST_MESSAGE_ERROR);
    if (message != nullptr) {
      GError * gerror = nullptr;
      gchar * debug = nullptr;
      gst_message_parse_error(message, &gerror, &debug);
      if (error) {
        *error = gerror != nullptr ? gerror->message : "GStreamer pipeline error";
      }
      if (gerror != nullptr) g_error_free(gerror);
      g_free(debug);
      gst_message_unref(message);
      gst_buffer_unref(buffer);
      return false;
    }
  }

  GstMapInfo map{};
  if (!gst_buffer_map(buffer, &map, GST_MAP_WRITE)) {
    gst_buffer_unref(buffer);
    if (error) *error = "cannot map GStreamer buffer";
    return false;
  }
  if (stride == row_bytes) {
    std::memcpy(map.data, bgr, size);
  } else {
    for (int y = 0; y < impl_->config.height; ++y) {
      std::memcpy(map.data + static_cast<gsize>(y) * row_bytes,
                  bgr + static_cast<std::size_t>(y) * stride, row_bytes);
    }
  }
  gst_buffer_unmap(buffer, &map);
  GST_BUFFER_PTS(buffer) = pts_ns;
  GST_BUFFER_DTS(buffer) = GST_CLOCK_TIME_NONE;

  const GstFlowReturn flow =
      gst_app_src_push_buffer(GST_APP_SRC(impl_->appsrc), buffer);
  if (flow != GST_FLOW_OK) {
    if (error) *error = "gst_app_src_push_buffer failed";
    return false;
  }
  return true;
#else
  (void)bgr;
  (void)stride;
  (void)pts_ns;
  if (error) *error = "built without GStreamer support";
  return false;
#endif
}

void VideoEncoder::close() {
#ifdef ROSIWIT_RECORDER_HAVE_GSTREAMER
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->pipeline != nullptr) {
    gst_element_set_state(impl_->pipeline, GST_STATE_NULL);
    gst_element_get_state(impl_->pipeline, nullptr, nullptr, GST_SECOND);
    gst_object_unref(impl_->pipeline);
    impl_->pipeline = nullptr;
  }
  if (impl_->appsrc != nullptr) {
    gst_object_unref(impl_->appsrc);
    impl_->appsrc = nullptr;
  }
  if (impl_->appsink != nullptr) {
    gst_object_unref(impl_->appsink);
    impl_->appsink = nullptr;
  }
  if (impl_->bus != nullptr) {
    gst_object_unref(impl_->bus);
    impl_->bus = nullptr;
  }
  impl_->opened = false;
  impl_->callback = nullptr;
#else
  impl_->opened = false;
#endif
}

bool VideoEncoder::opened() const {
  return impl_->opened;
}

}  // namespace rosiwit_recorder
