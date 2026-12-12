// SPDX-License-Identifier: Apache-2.0
// ROS 2 front-end for the MCAP recorder.
#include <chrono>
#include <cstring>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "rosiwit_recorder/msg_definition.hpp"
#include "rosiwit_recorder/session.hpp"
#include "rosiwit_recorder/video_encoder.h"

namespace rosiwit_recorder {
namespace {

std::uint64_t now_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
}

/// One QoS profile in the format rosbag2 itself writes into both the bag
/// metadata and the MCAP `offered_qos_profiles` channel metadata: a YAML
/// sequence entry with the numeric rmw policy values.
std::string qos_entry(const rmw_qos_profile_t & qos) {
  std::ostringstream out;
  out << "- history: " << static_cast<int>(qos.history) << "\n";
  out << "  depth: " << qos.depth << "\n";
  out << "  reliability: " << static_cast<int>(qos.reliability) << "\n";
  out << "  durability: " << static_cast<int>(qos.durability) << "\n";
  out << "  deadline:\n    sec: " << qos.deadline.sec << "\n    nsec: " << qos.deadline.nsec
      << "\n";
  out << "  lifespan:\n    sec: " << qos.lifespan.sec << "\n    nsec: " << qos.lifespan.nsec
      << "\n";
  out << "  liveliness: " << static_cast<int>(qos.liveliness) << "\n";
  out << "  liveliness_lease_duration:\n    sec: " << qos.liveliness_lease_duration.sec
      << "\n    nsec: " << qos.liveliness_lease_duration.nsec << "\n";
  out << "  avoid_ros_namespace_conventions: "
      << (qos.avoid_ros_namespace_conventions ? "true" : "false");
  return out.str();
}

/// All publishers of a topic, one sequence entry each (rosbag2 keeps them all).
std::string qos_to_yaml(const std::vector<rmw_qos_profile_t> & profiles) {
  std::string out;
  for (std::size_t i = 0; i < profiles.size(); ++i) {
    if (i > 0) out += "\n";
    out += qos_entry(profiles[i]);
  }
  return out;
}

/// Build a subscription QoS that can actually receive what the publishers send.
/// rclcpp::QoSInitialization::from_rmw() only carries history/depth, so
/// durability (latched topics such as /tf_static, /map) has to be applied by
/// hand or those topics silently record nothing.
rclcpp::QoS make_subscription_qos(const rmw_qos_profile_t & profile) {
  const std::size_t depth = profile.depth == 0 ? 10 : static_cast<std::size_t>(profile.depth);
  rclcpp::QoS qos{rclcpp::KeepLast(depth)};  // braces: avoid the most vexing parse
  if (profile.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL) qos.keep_all();
  if (profile.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT) {
    qos.best_effort();
  } else {
    qos.reliable();
  }
  if (profile.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL) {
    qos.transient_local();
  } else {
    qos.durability_volatile();
  }
  return qos;
}

std::string share_dir_for(const std::string & package) {
  try {
    return ament_index_cpp::get_package_share_directory(package);
  } catch (const std::exception &) {
    return {};
  }
}

}  // namespace

class RecorderNode : public rclcpp::Node {
public:
  RecorderNode() : rclcpp::Node("rosiwit_recorder") {
    declare_parameter("output_dir", "~/bags");
    declare_parameter("bag_prefix", "scan");
    declare_parameter("topics", std::vector<std::string>{});
    declare_parameter("video_topics", std::vector<std::string>{});
    declare_parameter("image_topics", std::vector<std::string>{});
    declare_parameter("image_encoder", "mpph264enc");
    declare_parameter("image_bitrate_kbps", 4000);
    declare_parameter("image_gop", 30);
    declare_parameter("image_fps", 30);
    declare_parameter("exclude_topics",
                      std::vector<std::string>{"/rosout", "/parameter_events"});
    declare_parameter("compression", "zstd");
    declare_parameter("compression_level", -1);
    if (!get_parameter("image_topics").as_string_array().empty() &&
        !VideoEncoder::available()) {
      RCLCPP_WARN(get_logger(),
                  "image_topics is set but this build has no GStreamer; "
                  "raw image encoding is disabled");
    }
    declare_parameter("chunk_size", static_cast<std::int64_t>(1024 * 1024));
    declare_parameter("max_bag_size", static_cast<std::int64_t>(2LL * 1024 * 1024 * 1024));
    declare_parameter("max_bag_duration", 0.0);
    declare_parameter("autostart", false);

    start_service_ = create_service<std_srvs::srv::Trigger>(
        "~/start", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          std::string error;
          const bool ok = start(&error);
          response->success = ok;
          response->message = ok ? "recording: " + session_->directory() : error;
        });
    stop_service_ = create_service<std_srvs::srv::Trigger>(
        "~/stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          const std::string dir = session_ ? session_->directory() : std::string();
          const bool was_running = session_ && session_->running();
          stop();
          response->success = was_running;
          response->message = was_running ? "saved: " + dir : "not recording";
        });
    status_service_ = create_service<std_srvs::srv::Trigger>(
        "~/status", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          std::ostringstream out;
          if (session_ && session_->running()) {
            out << "recording: " << session_->directory() << " file="
                << session_->current_file() << " messages=" << session_->message_count();
          } else {
            out << "idle";
          }
          response->success = true;
          response->message = out.str();
        });

    discovery_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { discover(); });

    if (get_parameter("autostart").as_bool()) {
      std::string error;
      if (!start(&error)) RCLCPP_ERROR(get_logger(), "autostart failed: %s", error.c_str());
    }
  }

  ~RecorderNode() override { stop(); }

private:
  bool start(std::string * error) {
    if (session_ && session_->running()) {
      *error = "already recording";
      return false;
    }
    Options options;
    options.output_dir = get_parameter("output_dir").as_string();
    options.bag_prefix = get_parameter("bag_prefix").as_string();
    options.topics = get_parameter("topics").as_string_array();
    options.exclude_topics = get_parameter("exclude_topics").as_string_array();
    options.compression = get_parameter("compression").as_string();
    options.compression_level = static_cast<int>(get_parameter("compression_level").as_int());
    options.chunk_size = static_cast<std::uint64_t>(get_parameter("chunk_size").as_int());
    options.max_bag_size = get_parameter("max_bag_size").as_int();
    options.max_bag_duration = get_parameter("max_bag_duration").as_double();
    options.profile = "ros2";

    exclude_regexes_.clear();
    for (const auto & pattern : options.exclude_topics) {
      try {
        exclude_regexes_.emplace_back(pattern);
      } catch (const std::regex_error &) {
        RCLCPP_WARN(get_logger(), "invalid exclude pattern: %s", pattern.c_str());
      }
    }
    wanted_topics_ = options.topics;
    video_topics_ = get_parameter("video_topics").as_string_array();
    image_topics_ = get_parameter("image_topics").as_string_array();
    image_encoder_ = get_parameter("image_encoder").as_string();
    image_bitrate_kbps_ = static_cast<int>(get_parameter("image_bitrate_kbps").as_int());
    image_gop_ = static_cast<int>(get_parameter("image_gop").as_int());
    image_fps_ = static_cast<int>(get_parameter("image_fps").as_int());

    // Drain any encoder from a previous session before replacing the writer.
    subscriptions_.clear();
    channels_.clear();
    video_subscriptions_.clear();
    image_subscriptions_.clear();
    close_encoders();

    session_ = std::make_unique<Session>(options);
    if (!session_->start(error)) {
      session_.reset();
      return false;
    }
    for (const auto & topic : video_topics_) {
      subscribe_video(topic);
    }
    for (const auto & topic : image_topics_) {
      subscribe_image(topic);
    }
    for (const auto & warning : session_->warnings()) {
      RCLCPP_WARN(get_logger(), "%s", warning.c_str());
    }
    RCLCPP_INFO(get_logger(), "recording into %s (compression=%s)",
                session_->directory().c_str(), session_->effective_compression().c_str());
    discover();
    return true;
  }

  void stop() {
    subscriptions_.clear();
    channels_.clear();
    video_subscriptions_.clear();
    image_subscriptions_.clear();
    // GStreamer callbacks run on streaming threads; drain them before closing
    // the writer, and serialize with video/image writes.
    close_encoders();
    if (session_) {
      std::lock_guard<std::mutex> lock(write_mutex_);
      session_->stop();
    }
  }

  void close_encoders() {
    for (auto & entry : image_encoders_) {
      if (entry.second) entry.second->close();
    }
    image_encoders_.clear();
  }

  bool wants(const std::string & topic) const {
    if (std::find(video_topics_.begin(), video_topics_.end(), topic) !=
            video_topics_.end() ||
        std::find(image_topics_.begin(), image_topics_.end(), topic) !=
            image_topics_.end()) {
      return false;
    }
    if (!wanted_topics_.empty()) {
      return std::find(wanted_topics_.begin(), wanted_topics_.end(), topic) !=
             wanted_topics_.end();
    }
    for (const auto & regex : exclude_regexes_) {
      if (std::regex_search(topic, regex)) return false;
    }
    return true;
  }

  void discover() {
    if (!session_ || !session_->running()) return;

    for (const auto & entry : get_topic_names_and_types()) {
      const std::string & topic = entry.first;
      const auto & types = entry.second;
      if (types.size() != 1) continue;
      if (subscriptions_.count(topic) > 0) continue;
      if (!wants(topic)) continue;

      ChannelSpec spec;
      spec.topic = topic;
      spec.message_encoding = "cdr";
      spec.metadata_key = "offered_qos_profiles";

      MessageDefinition definition;
      std::string error;
      if (!load_message_definition(types[0], &share_dir_for, &definition, &error)) {
        RCLCPP_WARN(get_logger(), "skip %s: %s", topic.c_str(), error.c_str());
        continue;
      }
      spec.schema_name = definition.schema_name;
      spec.schema_encoding = "ros2msg";
      spec.schema_data = definition.text;

      std::vector<rmw_qos_profile_t> profiles;
      for (const auto & publisher : get_publishers_info_by_topic(topic)) {
        profiles.push_back(publisher.qos_profile().get_rmw_qos_profile());
      }
      if (profiles.empty()) profiles.push_back(rmw_qos_profile_default);
      spec.metadata_value = qos_to_yaml(profiles);

      const rclcpp::QoS qos = make_subscription_qos(profiles.front());

      try {
        subscriptions_[topic] = create_generic_subscription(
            topic, types[0], qos,
            [this, topic](std::shared_ptr<rclcpp::SerializedMessage> message) {
              on_message(topic, message);
            });
      } catch (const std::exception & exception) {
        RCLCPP_WARN(get_logger(), "cannot subscribe to %s: %s", topic.c_str(),
                    exception.what());
        continue;
      }
      channels_[topic] = std::move(spec);
      RCLCPP_INFO(get_logger(), "recording %s [%s]", topic.c_str(), types[0].c_str());
    }
  }

  void subscribe_video(const std::string & topic) {
    video_subscriptions_[topic] =
        create_subscription<sensor_msgs::msg::CompressedImage>(
            topic, rclcpp::SensorDataQoS(),
            [this, topic](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {
              if (!session_ || !session_->running()) return;
              if (message->format != "h264" && message->format != "h265") {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "video topic %s has unsupported format '%s'",
                                     topic.c_str(), message->format.c_str());
                return;
              }
              const std::uint64_t stamp =
                  (message->header.stamp.sec == 0 && message->header.stamp.nanosec == 0)
                      ? now_ns()
                      : static_cast<std::uint64_t>(message->header.stamp.sec) *
                                1000000000ULL +
                            message->header.stamp.nanosec;
              const std::string frame_id = message->header.frame_id;
              std::lock_guard<std::mutex> lock(write_mutex_);
              if (!session_->writeVideo(topic, frame_id, message->format,
                                        message->data.data(), message->data.size(),
                                        stamp)) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                      "writeVideo failed for %s", topic.c_str());
              }
            });
    RCLCPP_INFO(get_logger(), "recording video %s", topic.c_str());
  }

  void subscribe_image(const std::string & topic) {
    image_subscriptions_[topic] =
        create_subscription<sensor_msgs::msg::Image>(
            topic, rclcpp::SensorDataQoS(),
            [this, topic](sensor_msgs::msg::Image::ConstSharedPtr message) {
              if (!session_ || !session_->running()) return;
              if (message->width == 0 || message->height == 0) return;

              std::unique_ptr<VideoEncoder> & encoder = image_encoders_[topic];
              if (!encoder) {
                encoder.reset(new VideoEncoder());
                VideoEncoderConfig config;
                config.width = static_cast<int>(message->width);
                config.height = static_cast<int>(message->height);
                config.fps = image_fps_;
                config.bitrate_kbps = image_bitrate_kbps_;
                config.gop = image_gop_;
                config.element = image_encoder_;
                std::string error;
                if (!encoder->open(
                        config,
                        [this, topic](const std::uint8_t * data,
                                      std::size_t size, std::uint64_t pts) {
                          std::lock_guard<std::mutex> lock(write_mutex_);
                          if (!session_ || !session_->running()) return;
                          const std::string frame_id = image_frame_ids_[topic];
                          if (!session_->writeVideo(topic, frame_id, "h264",
                                                    data, size, pts)) {
                            RCLCPP_ERROR_THROTTLE(
                                get_logger(), *get_clock(), 2000,
                                "writeVideo failed for %s", topic.c_str());
                          }
                        },
                        &error)) {
                  RCLCPP_ERROR(get_logger(),
                               "cannot open image encoder for %s (%s): %s",
                               topic.c_str(), image_encoder_.c_str(),
                               error.c_str());
                  encoder.reset();
                  return;
                }
                RCLCPP_INFO(get_logger(), "encoding %s with %s", topic.c_str(),
                            image_encoder_.c_str());
              }

              const std::uint64_t stamp =
                  (message->header.stamp.sec == 0 &&
                   message->header.stamp.nanosec == 0)
                      ? now_ns()
                      : static_cast<std::uint64_t>(message->header.stamp.sec) *
                                1000000000ULL +
                            message->header.stamp.nanosec;
              {
                std::lock_guard<std::mutex> lock(write_mutex_);
                image_frame_ids_[topic] = message->header.frame_id;
              }
              cv_bridge::CvImageConstPtr cv;
              try {
                cv = cv_bridge::toCvShare(message, "bgr8");
              } catch (const cv_bridge::Exception & exception) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "cv_bridge failed for %s: %s",
                                     topic.c_str(), exception.what());
                return;
              }
              std::string error;
              if (!encoder->encode(cv->image.data, cv->image.step, stamp,
                                   &error)) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                      "encode failed for %s: %s", topic.c_str(),
                                      error.c_str());
              }
            });
    RCLCPP_INFO(get_logger(), "recording raw image topic %s", topic.c_str());
  }

  void on_message(const std::string & topic,
                  const std::shared_ptr<rclcpp::SerializedMessage> & message) {
    if (!session_ || !session_->running()) return;
    const auto it = channels_.find(topic);
    if (it == channels_.end()) return;

    const auto & serialized = message->get_rcl_serialized_message();
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (!session_->write(it->second, serialized.buffer, serialized.buffer_length, now_ns())) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "write failed for %s",
                            topic.c_str());
    }
  }

  std::unique_ptr<Session> session_;
  std::mutex write_mutex_;
  std::unordered_map<std::string, rclcpp::GenericSubscription::SharedPtr> subscriptions_;
  std::unordered_map<std::string, rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr>
      video_subscriptions_;
  std::unordered_map<std::string, rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr>
      image_subscriptions_;
  std::unordered_map<std::string, std::unique_ptr<VideoEncoder>> image_encoders_;
  std::unordered_map<std::string, std::string> image_frame_ids_;
  std::unordered_map<std::string, ChannelSpec> channels_;
  std::vector<std::string> wanted_topics_;
  std::vector<std::string> video_topics_;
  std::vector<std::string> image_topics_;
  std::string image_encoder_ = "mpph264enc";
  int image_bitrate_kbps_ = 4000;
  int image_gop_ = 30;
  int image_fps_ = 30;
  std::vector<std::regex> exclude_regexes_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr status_service_;
  rclcpp::TimerBase::SharedPtr discovery_timer_;
};

}  // namespace rosiwit_recorder

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rosiwit_recorder::RecorderNode>());
  rclcpp::shutdown();
  return 0;
}
