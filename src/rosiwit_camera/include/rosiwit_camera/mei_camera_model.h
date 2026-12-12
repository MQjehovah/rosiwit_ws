#pragma once

#include <string>

#include <Eigen/Core>

namespace rosiwit_camera {

/// MEI / unified camera model for the 200-degree fisheye.
///
/// Calibration parameters are read from the OpenCV FileStorage YAML produced
/// by the calibration spike:
///   camera_matrix (3x3), xi (double), distortion_coefficients (4: k1,k2,p1,p2)
///
/// The model is deliberately ROS-free; OpenCV is used only to read the YAML.
/// Projection/unprojection use the MEI closed form plus the standard
/// radial-tangential distortion (Newton inverse), so the two directions are
/// exact inverses without relying on OpenCV's fixed-iteration undistortion.
struct MeiCameraModel {
    int width = 0;
    int height = 0;
    Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
    double xi = 0.0;
    Eigen::Vector4d dist = Eigen::Vector4d::Zero();
    bool loaded = false;

    /// Load and validate a calibration YAML. On failure `error` (if non-null)
    /// receives a human-readable reason.
    bool loadFromYaml(const std::string& path, std::string* error = nullptr);

    bool valid() const { return loaded; }

    /// Project a camera-frame point to pixels. Returns false when the point is
    /// outside the MEI domain (z + xi*|p| <= 0) or the result is not finite.
    bool project(const Eigen::Vector3d& p_cam, Eigen::Vector2d* uv) const;

    /// Unproject a pixel to a unit ray in the camera frame. Returns false for
    /// invalid parameters or non-finite input/output.
    bool unproject(const Eigen::Vector2d& uv, Eigen::Vector3d* ray) const;

private:
    double k_[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double d_[4] = {0, 0, 0, 0};

    bool projectNormalized(double mx, double my, Eigen::Vector2d* uv) const;
    bool undistortNormalized(double u, double v, double* mx, double* my) const;
};

}  // namespace rosiwit_camera
