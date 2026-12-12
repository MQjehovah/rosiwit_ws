#include "rosiwit_camera_ros1/camera_config.h"

#include <ros/package.h>

namespace rosiwit_camera_ros1 {
namespace {

void setError(std::string* error, const std::string& message) {
    if (error) {
        *error = message;
    }
}

}  // namespace

bool CameraConfig::load(const ros::NodeHandle& pnh, CameraConfig& out,
                        std::string* error) {
    CameraConfig cfg;
    pnh.param<std::string>("device", cfg.device, cfg.device);
    pnh.param<std::string>("backend", cfg.backend, cfg.backend);
    pnh.param<int>("width", cfg.width, cfg.width);
    pnh.param<int>("height", cfg.height, cfg.height);
    pnh.param<int>("fps", cfg.fps, cfg.fps);
    pnh.param<std::string>("fourcc", cfg.fourcc, cfg.fourcc);
    pnh.param<std::string>("calib_file", cfg.calib_file, cfg.calib_file);
    pnh.param<std::string>("frame_id", cfg.frame_id, cfg.frame_id);
    pnh.param<bool>("publish_compressed", cfg.publish_compressed,
                    cfg.publish_compressed);
    pnh.param<int>("jpeg_quality", cfg.jpeg_quality, cfg.jpeg_quality);
    pnh.param<bool>("synthetic", cfg.synthetic, cfg.synthetic);
    pnh.param<double>("synthetic_fps", cfg.synthetic_fps, cfg.synthetic_fps);

    if (cfg.calib_file.empty()) {
        const std::string pkg = ros::package::getPath("rosiwit_camera_ros1");
        if (pkg.empty()) {
            setError(error, "cannot resolve rosiwit_camera_ros1 package path");
            return false;
        }
        cfg.calib_file = pkg + "/config/camera_calib_mei.yaml";
    }
    if (cfg.width <= 0 || cfg.height <= 0 || cfg.fps <= 0) {
        setError(error, "width/height/fps must be positive");
        return false;
    }
    if (cfg.fourcc.size() != 4) {
        setError(error, "fourcc must be exactly 4 characters (e.g. MJPG)");
        return false;
    }
    if (cfg.jpeg_quality < 1 || cfg.jpeg_quality > 100) {
        setError(error, "jpeg_quality must be in [1,100]");
        return false;
    }
    if (cfg.backend != "v4l2" && cfg.backend != "dshow" &&
        cfg.backend != "any") {
        setError(error, "backend must be v4l2|dshow|any");
        return false;
    }
    if (cfg.synthetic_fps <= 0.0) {
        setError(error, "synthetic_fps must be positive");
        return false;
    }
    if (cfg.device.empty()) {
        setError(error, "device must be a /dev/videoN path or an index");
        return false;
    }

    out = cfg;
    return true;
}

}  // namespace rosiwit_camera_ros1
