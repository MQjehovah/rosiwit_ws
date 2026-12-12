// SPDX-License-Identifier: Apache-2.0
// ROS 1 front-end for the MCAP recorder.
#include <algorithm>
#include <chrono>
#include <mutex>
#include <regex>
#include <string>
#include <unordered_map>
#include <vector>

#include <ros/master.h>
#include <ros/ros.h>
#include <ros/serialization.h>
#include <sensor_msgs/CompressedImage.h>
#include <std_srvs/Trigger.h>
#include <topic_tools/shape_shifter.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "rosiwit_recorder/session.hpp"

namespace rosiwit_recorder {
namespace {

std::uint64_t now_ns() {
  return static_cast<std::uint64_t>(ros::Time::now().toNSec());
}

}  // namespace

class RecorderNode {
public:
  RecorderNode() {
    ros::NodeHandle private_nh("~");

    private_nh.param<std::string>("output_dir", options_.output_dir, "~/bags");
    private_nh.param<std::string>("bag_prefix", options_.bag_prefix, "scan");
    private_nh.param("topics", wanted_topics_, std::vector<std::string>{});
    private_nh.param("video_topics", video_topics_, std::vector<std::string>{});
    private_nh.param("exclude_topics", exclude_patterns_,
                     std::vector<std::string>{"/rosout", "/rosout_agg"});
    private_nh.param<std::string>("compression", options_.compression, "lz4");
    private_nh.param("compression_level", options_.compression_level, -1);
    int chunk_size = 1024 * 1024;
    private_nh.param("chunk_size", chunk_size, 1024 * 1024);
    chunk_size_ = static_cast<std::int64_t>(chunk_size);

    max_bag_size_ = 2LL << 30;
    XmlRpc::XmlRpcValue max_bag_size_param;
    if (private_nh.getParam("max_bag_size", max_bag_size_param)) {
      if (max_bag_size_param.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        max_bag_size_ = static_cast<int>(max_bag_size_param);
      } else if (max_bag_size_param.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        max_bag_size_ = static_cast<std::int64_t>(static_cast<double>(max_bag_size_param));
      }
    }
    private_nh.param("max_bag_duration", options_.max_bag_duration, 0.0);
    bool autostart = false;
    private_nh.param("autostart", autostart, false);

    options_.chunk_size = static_cast<std::uint64_t>(chunk_size_);
    options_.max_bag_size = max_bag_size_;
    options_.profile = "ros1";

    for (const auto & pattern : exclude_patterns_) {
      try {
        exclude_regexes_.emplace_back(pattern);
      } catch (const std::regex_error &) {
        ROS_WARN("invalid exclude pattern: %s", pattern.c_str());
      }
    }

    start_srv_ = nh_.advertiseService("rosiwit_recorder/start", &RecorderNode::on_start, this);
    stop_srv_ = nh_.advertiseService("rosiwit_recorder/stop", &RecorderNode::on_stop, this);
    status_srv_ = nh_.advertiseService("rosiwit_recorder/status", &RecorderNode::on_status, this);

    discovery_timer_ = nh_.createTimer(ros::Duration(1.0), &RecorderNode::discover, this);

    if (autostart) {
      std::string error;
      if (!start(&error)) ROS_ERROR("autostart failed: %s", error.c_str());
    }
  }

  ~RecorderNode() { stop(); }

private:
  bool start(std::string * error) {
    if (session_ && session_->running()) {
      *error = "already recording";
      return false;
    }
    options_.topics = wanted_topics_;
    options_.exclude_topics = exclude_patterns_;

    session_.reset(new Session(options_));
    if (!session_->start(error)) {
      session_.reset();
      return false;
    }
    subscribers_.clear();
    specs_.clear();
    video_subs_.clear();
    for (const auto & topic : video_topics_) {
      subscribe_video(topic);
    }
    for (const auto & warning : session_->warnings()) {
      ROS_WARN("%s", warning.c_str());
    }
    ROS_INFO("recording into %s (compression=%s)", session_->directory().c_str(),
             session_->effective_compression().c_str());
    discover(ros::TimerEvent());
    return true;
  }

  void stop() {
    if (session_) session_->stop();
    subscribers_.clear();
    specs_.clear();
    video_subs_.clear();
  }

  bool wants(const std::string & topic) const {
    if (std::find(video_topics_.begin(), video_topics_.end(), topic) !=
        video_topics_.end()) {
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

  void discover(const ros::TimerEvent &) {
    if (!session_ || !session_->running()) return;

    ros::master::V_TopicInfo topics;
    if (!ros::master::getTopics(topics)) return;

    for (const auto & info : topics) {
      const std::string & topic = info.name;
      if (subscribers_.count(topic) > 0) continue;
      if (!wants(topic)) continue;
      // Never record our own command services' sibling topics; services are not
      // listed here, so nothing to skip explicitly.
      subscribe(topic);
    }
  }

  void subscribe(const std::string & topic) {
    // A ShapeShifter subscriber receives the serialized bytes of any type, which
    // is exactly what rosbag's recorder does for `-a`.
    ros::SubscribeOptions options = ros::SubscribeOptions::create<topic_tools::ShapeShifter>(
        topic, 100, boost::bind(&RecorderNode::on_message, this, _1, topic), ros::VoidPtr(),
        nullptr);
    subscribers_[topic] = nh_.subscribe(options);
    ROS_INFO("recording %s", topic.c_str());
  }

  void subscribe_video(const std::string & topic) {
    video_subs_[topic] = nh_.subscribe<sensor_msgs::CompressedImage>(
        topic, 10,
        [this, topic](const sensor_msgs::CompressedImage::ConstPtr & message) {
          if (!session_ || !session_->running()) return;
          if (message->format != "h264" && message->format != "h265") {
            ROS_WARN_THROTTLE(5.0, "video topic %s has unsupported format '%s'",
                              topic.c_str(), message->format.c_str());
            return;
          }
          const std::uint64_t stamp =
              message->header.stamp.isZero()
                  ? now_ns()
                  : static_cast<std::uint64_t>(message->header.stamp.toNSec());
          const std::string frame_id = message->header.frame_id;
          std::lock_guard<std::mutex> lock(write_mutex_);
          if (!session_->writeVideo(topic, frame_id, message->format,
                                    message->data.data(), message->data.size(),
                                    stamp)) {
            ROS_ERROR_THROTTLE(2.0, "writeVideo failed for %s", topic.c_str());
          }
        });
    ROS_INFO("recording video %s", topic.c_str());
  }

  void on_message(const topic_tools::ShapeShifter::ConstPtr & message,
                  const std::string & topic) {
    if (!session_ || !session_->running()) return;

    ChannelSpec & spec = specs_[topic];
    if (spec.topic.empty()) {
      spec.topic = topic;
      spec.message_encoding = "ros1";
      spec.schema_encoding = "ros1msg";
      spec.schema_name = message->getDataType();   // pkg/Type
      spec.schema_data = message->getMessageDefinition();
    }

    const std::uint32_t size = message->size();
    buffer_.resize(size);
    ros::serialization::OStream stream(buffer_.data(), size);
    message->write(stream);

    std::lock_guard<std::mutex> lock(write_mutex_);
    if (!session_->write(spec, buffer_.data(), size, now_ns())) {
      ROS_ERROR_THROTTLE(2.0, "write failed for %s", topic.c_str());
    }
  }

  bool on_start(std_srvs::Trigger::Request &, std_srvs::Trigger::Response & response) {
    std::string error;
    response.success = start(&error);
    response.message = response.success ? "recording: " + session_->directory() : error;
    return true;
  }

  bool on_stop(std_srvs::Trigger::Request &, std_srvs::Trigger::Response & response) {
    const std::string dir = session_ ? session_->directory() : std::string();
    const bool running = session_ && session_->running();
    stop();
    response.success = running;
    response.message = running ? "saved: " + dir : "not recording";
    return true;
  }

  bool on_status(std_srvs::Trigger::Request &, std_srvs::Trigger::Response & response) {
    response.success = true;
    if (session_ && session_->running()) {
      response.message = "recording: " + session_->directory() + " messages=" +
                         std::to_string(session_->message_count());
    } else {
      response.message = "idle";
    }
    return true;
  }

  ros::NodeHandle nh_;
  std::unique_ptr<Session> session_;
  Options options_;
  std::int64_t chunk_size_{0};
  std::int64_t max_bag_size_{0};
  std::vector<std::string> wanted_topics_;
  std::vector<std::string> video_topics_;
  std::vector<std::string> exclude_patterns_;
  std::vector<std::regex> exclude_regexes_;
  std::unordered_map<std::string, ros::Subscriber> subscribers_;
  std::unordered_map<std::string, ros::Subscriber> video_subs_;
  std::unordered_map<std::string, ChannelSpec> specs_;
  std::vector<std::uint8_t> buffer_;
  std::mutex write_mutex_;
  ros::ServiceServer start_srv_;
  ros::ServiceServer stop_srv_;
  ros::ServiceServer status_srv_;
  ros::Timer discovery_timer_;
};

}  // namespace rosiwit_recorder

int main(int argc, char ** argv) {
  ros::init(argc, argv, "rosiwit_recorder");
  rosiwit_recorder::RecorderNode node;
  ros::spin();
  return 0;
}
