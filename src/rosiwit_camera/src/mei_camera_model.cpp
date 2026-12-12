#include "rosiwit_camera/mei_camera_model.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <opencv2/core.hpp>

namespace rosiwit_camera {
namespace {

void setError(std::string* error, const std::string& message) {
    if (error) {
        *error = message;
    }
}

}  // namespace

bool MeiCameraModel::loadFromYaml(const std::string& path, std::string* error) {
    loaded = false;
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        setError(error, "cannot open calibration file: " + path);
        return false;
    }

    cv::Mat K_cv;
    cv::Mat D_cv;
    int w = 0;
    int h = 0;
    double xi_value = 0.0;
    fs["camera_matrix"] >> K_cv;
    fs["distortion_coefficients"] >> D_cv;
    fs["image_width"] >> w;
    fs["image_height"] >> h;
    fs["xi"] >> xi_value;
    fs.release();

    if (K_cv.rows != 3 || K_cv.cols != 3) {
        setError(error, "camera_matrix must be 3x3");
        return false;
    }
    if (D_cv.total() != 4) {
        setError(error, "distortion_coefficients must have 4 elements");
        return false;
    }
    if (w <= 0 || h <= 0) {
        setError(error, "image_width/image_height must be positive");
        return false;
    }
    if (!std::isfinite(xi_value)) {
        setError(error, "xi is not finite");
        return false;
    }

    cv::Mat K_double;
    cv::Mat D_double;
    K_cv.convertTo(K_double, CV_64F);
    D_cv.reshape(1, 1).convertTo(D_double, CV_64F);

    width = w;
    height = h;
    xi = xi_value;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            K(r, c) = K_double.at<double>(r, c);
            k_[r * 3 + c] = K(r, c);
        }
    }
    for (int i = 0; i < 4; ++i) {
        dist[i] = D_double.at<double>(0, i);
        d_[i] = dist[i];
    }

    if (!K.allFinite() || !dist.allFinite()) {
        setError(error, "calibration contains non-finite values");
        return false;
    }

    loaded = true;
    return true;
}

bool MeiCameraModel::projectNormalized(double mx, double my, Eigen::Vector2d* uv) const {
    const double fx = k_[0];
    const double skew = k_[1];
    const double cx = k_[2];
    const double fy = k_[4];
    const double cy = k_[5];
    const double k1 = d_[0];
    const double k2 = d_[1];
    const double p1 = d_[2];
    const double p2 = d_[3];

    const double r2 = mx * mx + my * my;
    const double radial = 1.0 + k1 * r2 + k2 * r2 * r2;
    const double xd = mx * radial + 2.0 * p1 * mx * my + p2 * (r2 + 2.0 * mx * mx);
    const double yd = my * radial + p1 * (r2 + 2.0 * my * my) + 2.0 * p2 * mx * my;

    const double u = fx * xd + skew * yd + cx;
    const double v = fy * yd + cy;
    if (!std::isfinite(u) || !std::isfinite(v)) {
        return false;
    }
    if (uv) {
        *uv = Eigen::Vector2d(u, v);
    }
    return true;
}

bool MeiCameraModel::undistortNormalized(double u, double v, double* mx, double* my) const {
    const double fx = k_[0];
    const double skew = k_[1];
    const double cx = k_[2];
    const double fy = k_[4];
    const double cy = k_[5];
    const double k1 = d_[0];
    const double k2 = d_[1];
    const double p1 = d_[2];
    const double p2 = d_[3];

    const double yd = (v - cy) / fy;
    const double xd = (u - cx - skew * yd) / fx;

    double x = xd;
    double y = yd;
    double residual = 1e9;
    for (int iter = 0; iter < 50; ++iter) {
        const double r2 = x * x + y * y;
        const double radial = 1.0 + k1 * r2 + k2 * r2 * r2;
        const double x_hat = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        const double y_hat = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        const double ex = xd - x_hat;
        const double ey = yd - y_hat;
        residual = std::max(std::abs(ex), std::abs(ey));
        if (residual < 1e-13) {
            break;
        }

        const double drad_dx = 2.0 * k1 * x + 4.0 * k2 * r2 * x;
        const double drad_dy = 2.0 * k1 * y + 4.0 * k2 * r2 * y;
        const double j11 = radial + x * drad_dx + 2.0 * p1 * y + 6.0 * p2 * x;
        const double j12 = x * drad_dy + 2.0 * p1 * x + 2.0 * p2 * y;
        const double j21 = y * drad_dx + 2.0 * p1 * x + 2.0 * p2 * y;
        const double j22 = radial + y * drad_dy + 6.0 * p1 * y + 2.0 * p2 * x;
        const double det = j11 * j22 - j12 * j21;
        if (!std::isfinite(det) || std::abs(det) < 1e-14) {
            return false;
        }
        x += (j22 * ex - j12 * ey) / det;
        y += (-j21 * ex + j11 * ey) / det;
        if (!std::isfinite(x) || !std::isfinite(y)) {
            return false;
        }
    }

    if (residual > 1e-7) {
        return false;
    }
    if (mx) {
        *mx = x;
    }
    if (my) {
        *my = y;
    }
    return true;
}

bool MeiCameraModel::project(const Eigen::Vector3d& p_cam, Eigen::Vector2d* uv) const {
    if (!loaded || !p_cam.allFinite()) {
        return false;
    }
    const double r = p_cam.norm();
    const double denom = p_cam.z() + xi * r;
    if (!std::isfinite(denom) || denom <= 1e-9) {
        return false;
    }
    const double mx = p_cam.x() / denom;
    const double my = p_cam.y() / denom;
    if (!std::isfinite(mx) || !std::isfinite(my)) {
        return false;
    }
    return projectNormalized(mx, my, uv);
}

bool MeiCameraModel::unproject(const Eigen::Vector2d& uv, Eigen::Vector3d* ray) const {
    if (!loaded || !uv.allFinite()) {
        return false;
    }
    double mx = 0.0;
    double my = 0.0;
    if (!undistortNormalized(uv.x(), uv.y(), &mx, &my)) {
        return false;
    }

    const double q = mx * mx + my * my;
    double z = 1.0;
    const double a = 1.0 - xi * xi;
    if (std::abs(xi) >= 1e-9) {
        if (a <= 1e-12) {
            return false;
        }
        const double s = 1.0 + q * a;
        if (s < 0.0) {
            return false;
        }
        z = (1.0 - xi * std::sqrt(s)) / a;
    }

    Eigen::Vector3d direction(mx, my, z);
    if (!direction.allFinite() || direction.norm() < 1e-12) {
        return false;
    }
    if (ray) {
        *ray = direction.normalized();
    }
    return true;
}

}  // namespace rosiwit_camera
