// FasterLioFrontend adapter tests (Phase 1, ROS-free).
//
// Covers:
//   - SlamFactory registration ("faster_lio_frontend")
//   - config single source: global.extrinsics wins over duplicate
//     mapping.faster_lio.extrinsic_T/R (with a warning), mapping.frontend noise
//   - body cloud / KeyFrame.cloud are IMU body (r_il/t_il applied): the synthetic
//     4 m x 2 m rectangle must come out 2 m x 4 m at the yaw-90 translated centre
//   - odometry timestamp is scan end time, world cloud size matches body,
//     global map is non-empty
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "algorithms/faster_lio/faster_lio_frontend.h"
#include "slam_core/slam_factory.h"
#include "slam_core/slam_types.h"

namespace {

using rosiwit_slam::CloudType;
using rosiwit_slam::FasterLioConfig;
using rosiwit_slam::FasterLioFrontend;
using rosiwit_slam::KeyFrame;
using rosiwit_slam::PointVec;
using rosiwit_slam::PoseStamped;
using rosiwit_slam::V3D;

// 4 m x 2 m rectangle on z = 0, 0.2 m grid (21 x 11 points).
// A non-square rectangle makes a missed yaw rotation visible in the extents.
CloudType::Ptr makeRectPlane() {
    CloudType::Ptr cloud(new CloudType());
    for (int ix = 0; ix <= 20; ++ix) {
        for (int iy = 0; iy <= 10; ++iy) {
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

const char* kFrontendYaml = R"(
global:
  extrinsics:
    imu_lidar_rotation: [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]  # yaw +90 deg
    imu_lidar_translation: [0.5, 0.0, 0.0]
    estimate_imu_lidar_extrinsic: false
  input:
    acc_scale: 1.0
    gyro_scale: 1.0
mapping:
  frontend:
    acc_noise: 0.05
    gyro_noise: 0.05
    acc_bias_random_walk: 0.001
    gyro_bias_random_walk: 0.001
  faster_lio:
    ivox_grid_resolution: 0.5
    ivox_nearby_type: 18
    filter_size_surf: 0.5
    filter_size_map: 0.5
    max_iteration: 4
    esti_plane_threshold: 0.1
    det_range: 300.0
    cube_side_length: 200
    keyframe_trans_thresh: 1.0
    keyframe_rot_thresh: 0.17
)";

// Same global.extrinsics as above, plus duplicate (wrong) core keys and
// distinct noise values to prove which source is read.
const char* kDuplicateExtrinsicYaml = R"(
global:
  extrinsics:
    imu_lidar_rotation: [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    imu_lidar_translation: [0.5, 0.0, 0.0]
    estimate_imu_lidar_extrinsic: false
  input:
    acc_scale: 1.5
    gyro_scale: 1.25
mapping:
  frontend:
    acc_noise: 0.07
    gyro_noise: 0.08
    acc_bias_random_walk: 0.0012
    gyro_bias_random_walk: 0.0013
  faster_lio:
    filter_size_surf: 0.4
    filter_size_map: 0.6
    ivox_grid_resolution: 0.3
    max_iteration: 6
    extrinsic_T: [9.0, 9.0, 9.0]
    extrinsic_R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
)";

// Asks for online IMU-lidar extrinsic estimation (Phase 1 must force it off).
const char* kEstimateExtrinsicYaml = R"(
global:
  extrinsics:
    estimate_imu_lidar_extrinsic: true
  input:
    acc_scale: 1.0
    gyro_scale: 1.0
mapping:
  frontend:
    acc_noise: 0.05
    gyro_noise: 0.05
)";

std::string writeYaml(const std::string& name, const std::string& body) {
    std::ofstream ofs(name);
    EXPECT_TRUE(ofs.good());
    ofs << body;
    ofs.close();
    return name;
}

struct CloudStats {
    V3D centroid = V3D::Zero();
    double width_x = 0.0;
    double width_y = 0.0;
    bool finite = true;
};

CloudStats cloudStats(const CloudType::Ptr& cloud) {
    CloudStats s;
    if (!cloud || cloud->empty()) {
        s.finite = false;
        return s;
    }
    double xmin = 1e9, ymin = 1e9, xmax = -1e9, ymax = -1e9;
    V3D sum = V3D::Zero();
    for (const auto& p : cloud->points) {
        s.finite = s.finite && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
        xmin = std::min(xmin, static_cast<double>(p.x));
        xmax = std::max(xmax, static_cast<double>(p.x));
        ymin = std::min(ymin, static_cast<double>(p.y));
        ymax = std::max(ymax, static_cast<double>(p.y));
        sum += V3D(p.x, p.y, p.z);
    }
    s.centroid = sum / static_cast<double>(cloud->size());
    s.width_x = xmax - xmin;
    s.width_y = ymax - ymin;
    return s;
}

// 200 Hz IMU, gravity along +z (the core normalises by |mean_acc|).
void feedImuUntil(FasterLioFrontend& f, double& t, double until) {
    const double dt = 0.005;
    while (t <= until + 1e-9) {
        rosiwit_slam::IMUSample s;
        s.time = t;
        s.acc = V3D(0.0, 0.0, 9.81);
        s.gyro = V3D::Zero();
        f.onImu(s);
        t += dt;
    }
}

}  // namespace

TEST(FasterLioFrontend, Create) {
    EXPECT_NE(rosiwit_slam::SlamFactory::createFrontend("faster_lio_frontend"), nullptr);
}

TEST(FasterLioFrontend, ExtrinsicBodyAndGlobalMap) {
    const std::string path = writeYaml("test_faster_lio_frontend.yaml", kFrontendYaml);
    FasterLioFrontend f;
    ASSERT_TRUE(f.init(path));

    const int kFrames = 5;
    double t = 0.0;
    double last_end = 0.0;
    bool got_kf = false;
    KeyFrame kf;
    for (int i = 0; i < kFrames; ++i) {
        const double start = 0.1 * i;
        const double end = start + 0.1;
        // 多喂 20 ms, 保证核心 SyncPackages 有一个 >= end_time 的 IMU 样本.
        feedImuUntil(f, t, end + 0.02);

        rosiwit_slam::LidarFrame frame;
        frame.cloud = makeRectPlane();
        frame.start_time = start;
        frame.end_time = end;
        frame.imu_gap = false;
        f.onLidar(frame);
        last_end = end;

        if (!got_kf) got_kf = f.getKeyFrame(kf);
    }

    PoseStamped odom;
    ASSERT_TRUE(f.getOdometry(odom));
    EXPECT_TRUE(odom.trans.allFinite());
    EXPECT_TRUE(odom.rot.allFinite());
    EXPECT_NEAR(odom.time, last_end, 1e-9);   // 扫描 end_time, 不是 now()

    CloudType::Ptr body, world;
    ASSERT_TRUE(f.getClouds(body, world));
    ASSERT_FALSE(body->empty());
    ASSERT_FALSE(world->empty());
    EXPECT_EQ(body->size(), world->size());

    // 雷达系矩形 (4 m x 2 m, 中心 (2,1,0)) 经 yaw +90 + t=(0.5,0,0) 后:
    // 中心 (-0.5, 2, 0), x 跨度 2 m, y 跨度 4 m。未转 = (2,1) / 4x2 -> 断言失败。
    const CloudStats sb = cloudStats(body);
    EXPECT_TRUE(sb.finite);
    EXPECT_NEAR(sb.centroid.x(), -0.5, 0.3) << "body centroid x: " << sb.centroid.transpose();
    EXPECT_NEAR(sb.centroid.y(), 2.0, 0.3) << "body centroid y: " << sb.centroid.transpose();
    EXPECT_NEAR(sb.width_x, 2.0, 0.4) << "body x extent: " << sb.width_x;
    EXPECT_NEAR(sb.width_y, 4.0, 0.4) << "body y extent: " << sb.width_y;

    ASSERT_TRUE(got_kf) << "no keyframe produced";
    ASSERT_TRUE(kf.cloud);
    EXPECT_FALSE(kf.cloud->empty());
    EXPECT_EQ(kf.id.rfind("kf_", 0), 0u) << kf.id;
    EXPECT_EQ(kf.timestamp, static_cast<int64_t>(kf.pose.time * 1e6));
    EXPECT_TRUE(kf.pose.trans.allFinite());

    // KeyFrame.cloud 同为 IMU body。
    const CloudStats sk = cloudStats(kf.cloud);
    EXPECT_TRUE(sk.finite);
    EXPECT_NEAR(sk.centroid.x(), -0.5, 0.3) << "kf centroid x: " << sk.centroid.transpose();
    EXPECT_NEAR(sk.centroid.y(), 2.0, 0.3) << "kf centroid y: " << sk.centroid.transpose();
    EXPECT_NEAR(sk.width_x, 2.0, 0.4) << "kf x extent: " << sk.width_x;
    EXPECT_NEAR(sk.width_y, 4.0, 0.4) << "kf y extent: " << sk.width_y;

    PointVec map;
    ASSERT_TRUE(f.getGlobalMap(map));
    EXPECT_FALSE(map.empty());

    std::remove(path.c_str());
}

TEST(FasterLioFrontend, ConfigSourcesAndDuplicateExtrinsicWarning) {
    const std::string path = writeYaml("test_faster_lio_frontend_dup.yaml", kDuplicateExtrinsicYaml);
    FasterLioConfig cfg;
    testing::internal::CaptureStderr();
    const bool ok = parseFasterLioConfig(path, cfg);
    const std::string err = testing::internal::GetCapturedStderr();
    std::remove(path.c_str());

    ASSERT_TRUE(ok) << err;
    // global.extrinsics 优先, mapping.faster_lio 的重复外参被忽略并告警。
    EXPECT_NEAR(cfg.r_il(0, 1), -1.0, 1e-12);
    EXPECT_NEAR(cfg.r_il(1, 0), 1.0, 1e-12);
    EXPECT_NEAR(cfg.r_il(2, 2), 1.0, 1e-12);
    EXPECT_NEAR(cfg.t_il.x(), 0.5, 1e-12);
    EXPECT_NEAR(cfg.t_il.y(), 0.0, 1e-12);
    EXPECT_NE(err.find("mapping.faster_lio.extrinsic_T"), std::string::npos) << err;

    // 其他权威来源/上游调参按位置读取。
    EXPECT_DOUBLE_EQ(cfg.acc_scale, 1.5);
    EXPECT_DOUBLE_EQ(cfg.gyro_scale, 1.25);
    EXPECT_DOUBLE_EQ(cfg.acc_noise, 0.07);
    EXPECT_DOUBLE_EQ(cfg.gyro_noise, 0.08);
    EXPECT_DOUBLE_EQ(cfg.acc_bias_random_walk, 0.0012);
    EXPECT_DOUBLE_EQ(cfg.gyro_bias_random_walk, 0.0013);
    EXPECT_DOUBLE_EQ(cfg.filter_size_surf, 0.4);
    EXPECT_DOUBLE_EQ(cfg.filter_size_map, 0.6);
    EXPECT_DOUBLE_EQ(cfg.ivox_grid_resolution, 0.3);
    EXPECT_EQ(cfg.max_iteration, 6);
    // 未配置的关键帧阈值保持 fast_lio2 默认。
    EXPECT_DOUBLE_EQ(cfg.keyframe_trans_thresh, 1.0);
    EXPECT_DOUBLE_EQ(cfg.keyframe_rot_thresh, 0.17);
}

// Review finding 1: a frame the core skips must NOT publish the previous
// frame's pose/cloud under the new timestamp. Covers both skip paths:
//   (a) no IMU coverage to the frame end (SyncPackages would advance
//       lidar_end_time_ without updating state),
//   (b) full coverage but a degenerate scan (sync succeeds, then the core
//       returns false at "Too few points" and leaves the old state/cloud).
TEST(FasterLioFrontend, SkippedFrameDoesNotPublishStaleOutput) {
    const std::string path = writeYaml("test_faster_lio_frontend_skip.yaml", kFrontendYaml);
    FasterLioFrontend f;
    ASSERT_TRUE(f.init(path));

    double t = 0.0;
    double last_end = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double start = 0.1 * i;
        last_end = start + 0.1;
        feedImuUntil(f, t, last_end + 0.02);
        rosiwit_slam::LidarFrame frame;
        frame.cloud = makeRectPlane();
        frame.start_time = start;
        frame.end_time = last_end;
        f.onLidar(frame);
    }
    PoseStamped good;
    ASSERT_TRUE(f.getOdometry(good));
    EXPECT_NEAR(good.time, last_end, 1e-9);
    CloudType::Ptr good_body, good_world;
    ASSERT_TRUE(f.getClouds(good_body, good_world));

    // (a) Frame starts at last_end but no IMU sample reaches its end_time.
    {
        rosiwit_slam::LidarFrame frame;
        frame.cloud = makeRectPlane();
        frame.start_time = last_end;
        frame.end_time = last_end + 0.1;
        frame.imu_gap = true;
        f.onLidar(frame);
        PoseStamped out;
        EXPECT_FALSE(f.getOdometry(out));
        CloudType::Ptr b, w;
        EXPECT_FALSE(f.getClouds(b, w));
    }

    // (b) IMU coverage exists, but the scan is degenerate (< 5 downsampled points).
    {
        const double start = last_end + 0.1;
        const double end = start + 0.1;
        feedImuUntil(f, t, end + 0.02);
        CloudType::Ptr tiny(new CloudType());
        pcl::PointXYZINormal p;
        p.x = 0.0f;
        p.y = 0.0f;
        p.z = 0.0f;
        p.intensity = 1.0f;
        p.curvature = 0.0f;
        tiny->push_back(p);
        tiny->push_back(p);
        rosiwit_slam::LidarFrame frame;
        frame.cloud = tiny;
        frame.start_time = start;
        frame.end_time = end;
        f.onLidar(frame);
        PoseStamped out;
        EXPECT_FALSE(f.getOdometry(out));
        CloudType::Ptr b, w;
        EXPECT_FALSE(f.getClouds(b, w));
    }

    // Recovery: the next good frame reports its own end time (no stale advance).
    {
        const double start = last_end + 0.2;
        const double end = start + 0.1;
        feedImuUntil(f, t, end + 0.02);
        rosiwit_slam::LidarFrame frame;
        frame.cloud = makeRectPlane();
        frame.start_time = start;
        frame.end_time = end;
        f.onLidar(frame);
        PoseStamped out;
        ASSERT_TRUE(f.getOdometry(out));
        EXPECT_NEAR(out.time, end, 1e-9);
        EXPECT_GT(out.time, last_end);
        CloudType::Ptr b, w;
        EXPECT_TRUE(f.getClouds(b, w));
    }

    std::remove(path.c_str());
}

// Review finding 2: online extrinsic estimation is not supported in Phase 1
// (body export stays on the configured r_il/t_il); it must be forced off with
// a visible warning instead of silently producing an inconsistent body frame.
TEST(FasterLioFrontend, EstimateExtrinsicIsForcedOffWithWarning) {
    const std::string path = writeYaml("test_faster_lio_frontend_esti.yaml", kEstimateExtrinsicYaml);
    FasterLioConfig cfg;
    testing::internal::CaptureStderr();
    const bool ok = parseFasterLioConfig(path, cfg);
    const std::string err = testing::internal::GetCapturedStderr();
    std::remove(path.c_str());

    ASSERT_TRUE(ok) << err;
    EXPECT_FALSE(cfg.extrinsic_est_en);
    EXPECT_NE(err.find("estimate_imu_lidar_extrinsic"), std::string::npos) << err;
}
