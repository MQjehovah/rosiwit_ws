// Core smoke test for the vendored faster-lio port (no ROS, GCC 7.5 baseline).
//
// Covers the non-ROS entry points introduced in Task 2:
//   InitWithoutROS / inputImu / inputCloud / processOnce / getOdometry /
//   getWorldCloud / getGlobalMap.
//
// The synthetic cloud lies on a plane; per-point curvature is the time offset
// inside the scan (ms), which is what IMUProcess::UndistortPcl expects.
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "laser_mapping.h"
#include "slam_core/slam_types.h"

namespace {

using rosiwit_slam::CloudType;
using rosiwit_slam::PointVec;
using rosiwit_slam::V3D;

CloudType::Ptr makeSyntheticPlane() {
    CloudType::Ptr cloud(new CloudType());
    for (int ix = -5; ix <= 5; ++ix) {
        for (int iy = -5; iy <= 5; ++iy) {
            pcl::PointXYZINormal p;
            p.x = static_cast<float>(ix) * 0.2f;
            p.y = static_cast<float>(iy) * 0.2f;
            p.z = 0.0f;
            p.intensity = 1.0f;
            p.curvature = 0.0f;  // scan-relative time offset [ms]
            cloud->push_back(p);
        }
    }
    return cloud;
}

const char* kMinimalYaml = R"(
max_iteration: 4
esti_plane_threshold: 0.1
filter_size_surf: 0.5
filter_size_map: 0.5
ivox_grid_resolution: 0.2
ivox_nearby_type: 18
mapping:
  det_range: 300.0
  gyr_cov: 0.1
  acc_cov: 0.1
  b_gyr_cov: 0.0001
  b_acc_cov: 0.0001
  extrinsic_est_en: false
  extrinsic_T: [0.5, 0.2, 0.1]
  extrinsic_R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
)";

}  // namespace

TEST(FasterLioCore, InitWithoutRosAndOdometry) {
    const std::string yaml_path = "test_faster_lio_core.yaml";
    {
        std::ofstream ofs(yaml_path);
        ASSERT_TRUE(ofs.good());
        ofs << kMinimalYaml;
    }

    faster_lio::LaserMapping m;
    ASSERT_TRUE(m.InitWithoutROS(yaml_path));

    const double dt = 0.01;
    double t = 0.0;
    auto feed_imu = [&](int n) {
        for (int i = 0; i < n; ++i) {
            IMUSample s;
            s.time = t;
            s.acc = V3D(0.0, 0.0, 9.81);
            s.gyro = V3D::Zero();
            m.inputImu(s);
            t += dt;
        }
    };

    // First scan is consumed by IMU initialisation (MAX_INI_COUNT samples) and
    // is intentionally not matched yet; upstream behaves the same way.
    feed_imu(40);  // 0.00 .. 0.39
    m.inputCloud(makeSyntheticPlane(), 0.0, 0.30);
    m.processOnce();

    // Second scan runs the full pipeline (undistort + first-scan map insert).
    feed_imu(31);  // 0.40 .. 0.70
    m.inputCloud(makeSyntheticPlane(), 0.40, 0.70);
    ASSERT_TRUE(m.processOnce());

    PoseStamped odom;
    ASSERT_TRUE(m.getOdometry(odom));
    EXPECT_TRUE(odom.trans.allFinite());
    EXPECT_TRUE(odom.rot.allFinite());
    EXPECT_NEAR(odom.time, 0.70, 1e-9);

    CloudType::Ptr world;
    ASSERT_TRUE(m.getWorldCloud(world));
    EXPECT_FALSE(world->empty());

    PointVec map;
    ASSERT_TRUE(m.getGlobalMap(map));
    EXPECT_FALSE(map.empty());

    std::remove(yaml_path.c_str());
}

TEST(FasterLioCore, InitRejectsMissingExtrinsic) {
    const std::string yaml_path = "test_faster_lio_core_bad_extrinsic.yaml";
    {
        std::ofstream ofs(yaml_path);
        ASSERT_TRUE(ofs.good());
        ofs << R"(
filter_size_surf: 0.5
filter_size_map: 0.5
ivox_grid_resolution: 0.2
mapping:
  det_range: 300.0
  gyr_cov: 0.1
  acc_cov: 0.1
  b_gyr_cov: 0.0001
  b_acc_cov: 0.0001
  extrinsic_T: [0.5, 0.2, 0.1]
)";
    }

    faster_lio::LaserMapping m;
    // mapping/extrinsic_R is required; a missing/typo key must fail instead of
    // silently using identity.
    EXPECT_FALSE(m.InitWithoutROS(yaml_path));

    std::remove(yaml_path.c_str());
}
