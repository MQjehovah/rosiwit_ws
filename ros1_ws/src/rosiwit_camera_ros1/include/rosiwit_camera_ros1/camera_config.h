#pragma once

#include <string>

#include <ros/ros.h>

namespace rosiwit_camera_ros1 {

struct CameraConfig {
    std::string device = "/dev/video0";
    std::string backend = "v4l2";
    int width = 1280;
    int height = 720;
    int fps = 30;
    std::string fourcc = "MJPG";
    std::string calib_file;
    std::string frame_id = "camera_fisheye_link";
    bool publish_compressed = true;
    int jpeg_quality = 80;
    bool synthetic = false;
    double synthetic_fps = 10.0;

    /// Read private parameters from `pnh`. `calib_file` defaults to the
    /// package config when the parameter is empty.
    static bool load(const ros::NodeHandle& pnh, CameraConfig& out,
                     std::string* error = nullptr);
};

}  // namespace rosiwit_camera_ros1
