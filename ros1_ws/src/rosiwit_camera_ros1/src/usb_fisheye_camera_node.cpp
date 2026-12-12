#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <cv_bridge/cv_bridge.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/String.h>

#include "rosiwit_camera/capture_health.h"
#include "rosiwit_camera/mei_camera_model.h"
#include "rosiwit_camera_ros1/camera_config.h"

namespace {

using rosiwit_camera_ros1::CameraConfig;

int backendFromString(const std::string& backend) {
    if (backend == "v4l2") {
        return cv::CAP_V4L2;
    }
    if (backend == "dshow") {
        return cv::CAP_DSHOW;
    }
    return cv::CAP_ANY;
}

bool openCapture(const CameraConfig& cfg, cv::VideoCapture& cap) {
    const int backend = backendFromString(cfg.backend);
    bool opened = false;
    try {
        bool numeric = !cfg.device.empty();
        for (char c : cfg.device) {
            if (c < '0' || c > '9') {
                numeric = false;
                break;
            }
        }
        if (numeric) {
            opened = cap.open(std::stoi(cfg.device), backend);
        } else {
            opened = cap.open(cfg.device, backend);
        }
    } catch (const cv::Exception& e) {
        ROS_ERROR_STREAM("camera open exception: " << e.what());
        return false;
    }
    if (!opened) {
        ROS_ERROR_STREAM("cannot open camera '" << cfg.device << "' (backend="
                                                 << cfg.backend << ")");
        return false;
    }

    // The DECXIN UVC driver selects MJPG only when size/fps are set first.
    cap.set(cv::CAP_PROP_FRAME_WIDTH, cfg.width);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, cfg.height);
    cap.set(cv::CAP_PROP_FPS, cfg.fps);
    if (cfg.fourcc.size() == 4) {
        cap.set(cv::CAP_PROP_FOURCC,
                cv::VideoWriter::fourcc(cfg.fourcc[0], cfg.fourcc[1],
                                        cfg.fourcc[2], cfg.fourcc[3]));
    }

    const int actual_w = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int actual_h = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double actual_fps = cap.get(cv::CAP_PROP_FPS);
    const int actual_fourcc = static_cast<int>(cap.get(cv::CAP_PROP_FOURCC));
    const std::string actual_fourcc_str =
        rosiwit_camera::fourccToString(actual_fourcc);
    ROS_INFO_STREAM("camera opened: " << cfg.device << " actual " << actual_w
                                      << "x" << actual_h << " @ "
                                      << actual_fps << " fps fourcc="
                                      << actual_fourcc_str);
    if (cfg.fourcc == "MJPG" && !rosiwit_camera::isMjpgFourcc(actual_fourcc)) {
        ROS_WARN_STREAM("camera did not select MJPG (actual "
                        << actual_fourcc_str
                        << "); expect a much lower frame rate");
    }
    return true;
}

cv::Mat makeSyntheticFrame(const CameraConfig& cfg, std::size_t counter) {
    cv::Mat frame(cfg.height, cfg.width, CV_8UC3, cv::Scalar(32, 32, 32));
    const int cx = cfg.width / 2 +
                   static_cast<int>(120.0 * std::sin(0.05 * counter));
    const int cy = cfg.height / 2 +
                   static_cast<int>(60.0 * std::cos(0.05 * counter));
    cv::circle(frame, cv::Point(cx, cy), 90, cv::Scalar(0, 200, 255), -1);
    cv::putText(frame, "DECXIN 200deg synthetic", cv::Point(40, 80),
                cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(255, 255, 255), 2);
    std::ostringstream oss;
    oss << "frame " << counter;
    cv::putText(frame, oss.str(), cv::Point(40, 130),
                cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(200, 255, 200), 2);
    return frame;
}

void fillCameraInfo(const rosiwit_camera::MeiCameraModel& model,
                    const std_msgs::Header& header,
                    sensor_msgs::CameraInfo& info) {
    info.header = header;
    info.width = static_cast<uint32_t>(model.width);
    info.height = static_cast<uint32_t>(model.height);
    info.distortion_model = "omnidir_mei";
    info.D = {model.xi, model.dist[0], model.dist[1], model.dist[2],
              model.dist[3]};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            info.K[static_cast<std::size_t>(r * 3 + c)] = model.K(r, c);
        }
    }
    info.R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const double fx = model.K(0, 0);
    const double fy = model.K(1, 1);
    const double cx = model.K(0, 2);
    const double cy = model.K(1, 2);
    info.P = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "usb_fisheye_camera");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    CameraConfig cfg;
    std::string err;
    if (!CameraConfig::load(pnh, cfg, &err)) {
        ROS_FATAL_STREAM("camera config: " << err);
        return 1;
    }

    rosiwit_camera::MeiCameraModel model;
    if (!model.loadFromYaml(cfg.calib_file, &err)) {
        ROS_FATAL_STREAM("camera calibration: " << err);
        return 1;
    }
    ROS_INFO_STREAM("loaded calibration " << cfg.calib_file << " (" << model.width
                                          << "x" << model.height << ", xi="
                                          << model.xi << ")");

    ros::Publisher raw_pub = nh.advertise<sensor_msgs::Image>("image_raw", 2);
    ros::Publisher compressed_pub =
        nh.advertise<sensor_msgs::CompressedImage>("image_compressed", 2);
    ros::Publisher info_pub =
        nh.advertise<sensor_msgs::CameraInfo>("camera_info", 2);
    ros::Publisher status_pub = nh.advertise<std_msgs::String>("status", 1);

    cv::VideoCapture cap;
    if (!cfg.synthetic) {
        while (ros::ok() && !openCapture(cfg, cap)) {
            ROS_ERROR_THROTTLE(5.0, "retrying camera open...");
            ros::Duration(1.0).sleep();
        }
    }

    const double loop_fps = cfg.synthetic ? cfg.synthetic_fps : cfg.fps;
    ros::Rate rate(loop_fps > 0.0 ? loop_fps : 10.0);
    std::size_t frame_count = 0;
    std::size_t read_failures = 0;
    rosiwit_camera::ReadFailurePolicy read_policy;
    ros::Time last_status = ros::Time::now();
    ros::Time last_status_count_time = last_status;
    std::size_t last_status_count = 0;

    while (ros::ok()) {
        cv::Mat frame;
        if (cfg.synthetic) {
            frame = makeSyntheticFrame(cfg, frame_count);
        } else {
            if (!cap.isOpened()) {
                if (!openCapture(cfg, cap)) {
                    rate.sleep();
                    continue;
                }
            }
            if (!cap.read(frame) || frame.empty()) {
                ++read_failures;
                if (read_policy.onFailure()) {
                    ROS_WARN_STREAM("camera read failed "
                                    << read_policy.consecutive_failures
                                    << " times; releasing and reopening");
                    cap.release();
                    if (!openCapture(cfg, cap)) {
                        // Next loop iteration retries the open path.
                    }
                    read_policy.onSuccess();
                } else if (read_failures % 20 == 1) {
                    ROS_WARN_STREAM("camera read failed (" << read_failures
                                                           << " total)");
                }
                rate.sleep();
                continue;
            }
            read_policy.onSuccess();
        }

        const ros::Time stamp = ros::Time::now();
        std_msgs::Header header;
        header.stamp = stamp;
        header.frame_id = cfg.frame_id;

        sensor_msgs::ImagePtr image_msg =
            cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
        raw_pub.publish(image_msg);

        if (cfg.publish_compressed) {
            std::vector<uchar> jpeg;
            const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY,
                                          cfg.jpeg_quality};
            if (cv::imencode(".jpg", frame, jpeg, params)) {
                sensor_msgs::CompressedImage compressed;
                compressed.header = header;
                compressed.format = "jpeg";
                compressed.data.assign(jpeg.begin(), jpeg.end());
                compressed_pub.publish(compressed);
            } else {
                ROS_WARN_THROTTLE(5.0, "JPEG encode failed");
            }
        }

        sensor_msgs::CameraInfo info;
        fillCameraInfo(model, header, info);
        info_pub.publish(info);

        ++frame_count;
        const ros::Time now = ros::Time::now();
        if ((now - last_status).toSec() >= 1.0) {
            const double dt = (now - last_status_count_time).toSec();
            const double fps =
                dt > 1e-6 ? static_cast<double>(frame_count - last_status_count) / dt
                          : 0.0;
            std::ostringstream json;
            json << "{\"fps\":" << std::fixed << std::setprecision(2) << fps
                 << ",\"frames\":" << frame_count << ",\"read_failures\":"
                 << read_failures << ",\"width\":" << cfg.width
                 << ",\"height\":" << cfg.height << "}";
            std_msgs::String status;
            status.data = json.str();
            status_pub.publish(status);
            last_status = now;
            last_status_count_time = now;
            last_status_count = frame_count;
        }

        ros::spinOnce();
        rate.sleep();
    }

    if (cap.isOpened()) {
        cap.release();
    }
    return 0;
}
