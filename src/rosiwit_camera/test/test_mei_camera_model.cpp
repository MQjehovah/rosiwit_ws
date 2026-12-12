#include <algorithm>
#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "rosiwit_camera/mei_camera_model.h"

namespace {

const std::string kCalibPath = std::string(TEST_DATA_DIR) + "/camera_calib_mei.yaml";

TEST(MeiCameraModel, LoadsFrozenCalibration) {
    rosiwit_camera::MeiCameraModel m;
    std::string err;
    ASSERT_TRUE(m.loadFromYaml(kCalibPath, &err)) << err;
    EXPECT_TRUE(m.valid());
    EXPECT_EQ(m.width, 1280);
    EXPECT_EQ(m.height, 720);
    EXPECT_NEAR(m.K(0, 0), 395.2574, 1e-3);
    EXPECT_NEAR(m.K(1, 1), 394.6934, 1e-3);
    EXPECT_NEAR(m.K(0, 2), 637.8274, 1e-3);
    EXPECT_NEAR(m.K(1, 2), 381.5206, 1e-3);
    EXPECT_NEAR(m.xi, 0.95003, 1e-5);
    EXPECT_NEAR(m.dist[0], -0.33828, 1e-4);
    EXPECT_NEAR(m.dist[3], -0.00434, 1e-5);
}

TEST(MeiCameraModel, ProjectCenterRay) {
    rosiwit_camera::MeiCameraModel m;
    ASSERT_TRUE(m.loadFromYaml(kCalibPath));
    Eigen::Vector2d uv;
    ASSERT_TRUE(m.project(Eigen::Vector3d(0.0, 0.0, 1.0), &uv));
    EXPECT_NEAR(uv.x(), m.K(0, 2), 1e-6);
    EXPECT_NEAR(uv.y(), m.K(1, 2), 1e-6);
}

TEST(MeiCameraModel, RoundTripDirections) {
    rosiwit_camera::MeiCameraModel m;
    ASSERT_TRUE(m.loadFromYaml(kCalibPath));
    for (double deg : {0.0, 30.0, 60.0, 89.0, 100.0, 120.0}) {
        const double rad = deg * M_PI / 180.0;
        const Eigen::Vector3d p(std::sin(rad), 0.0, std::cos(rad));
        Eigen::Vector2d uv;
        if (!m.project(p, &uv)) {
            continue;   // outside this model's valid domain
        }
        EXPECT_TRUE(uv.allFinite()) << "deg=" << deg;
        // The 200-degree lens maps the usable circular image to ~100 deg
        // half-angle; directions beyond that fall in the black corners and
        // are outside the calibrated image circle.
        const double dx = uv.x() - m.K(0, 2);
        const double dy = uv.y() - m.K(1, 2);
        if (std::sqrt(dx * dx + dy * dy) > 0.5 * std::min(m.width, m.height)) {
            continue;
        }
        Eigen::Vector3d ray;
        ASSERT_TRUE(m.unproject(uv, &ray)) << "deg=" << deg;
        EXPECT_TRUE(ray.allFinite()) << "deg=" << deg;
        EXPECT_GT(ray.normalized().dot(p.normalized()), 1.0 - 1e-6) << "deg=" << deg;
    }
}

TEST(MeiCameraModel, RejectsBehindCamera) {
    rosiwit_camera::MeiCameraModel m;
    ASSERT_TRUE(m.loadFromYaml(kCalibPath));
    Eigen::Vector2d uv;
    EXPECT_FALSE(m.project(Eigen::Vector3d(0.0, 0.0, -1.0), &uv));
}

TEST(MeiCameraModel, RejectsBadYaml) {
    rosiwit_camera::MeiCameraModel m;
    std::string err;
    EXPECT_FALSE(m.loadFromYaml("does_not_exist_camera.yaml", &err));
    EXPECT_FALSE(err.empty());
}

}  // namespace
