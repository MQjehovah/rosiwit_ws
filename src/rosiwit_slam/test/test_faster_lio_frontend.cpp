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

#include <Eigen/Eigenvalues>

#include "algorithms/faster_lio/faster_lio_frontend.h"
#include "slam_core/slam_factory.h"
#include "slam_core/slam_types.h"

namespace {

using rosiwit_slam::CloudType;
using rosiwit_slam::FasterLioConfig;
using rosiwit_slam::FasterLioFrontend;
using rosiwit_slam::KeyFrame;
using rosiwit_slam::M3D;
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
    gravity_align: false
    extrinsic_T: [9.0, 9.0, 9.0]
    extrinsic_R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
)";

// 重力对齐用例: 单位阵安装外参 (几何关系不受 yaw/平移干扰), 只覆盖
// mapping.frontend.gravity_align。
const char* kGravityAlignYaml = R"(
global:
  extrinsics:
    imu_lidar_rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    imu_lidar_translation: [0.0, 0.0, 0.0]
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
    gravity_align: true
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

// 同上, 但关闭重力对齐 (world 应保持首帧 IMU 机体系)。
const char* kGravityAlignDisabledYaml = R"(
global:
  extrinsics:
    imu_lidar_rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    imu_lidar_translation: [0.0, 0.0, 0.0]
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
    gravity_align: false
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

// 200 Hz IMU with the given specific force (the core normalises by |mean_acc|).
void feedImuWithAcc(FasterLioFrontend& f, double& t, double until, const V3D& acc) {
    const double dt = 0.005;
    while (t <= until + 1e-9) {
        rosiwit_slam::IMUSample s;
        s.time = t;
        s.acc = acc;
        s.gyro = V3D::Zero();
        f.onImu(s);
        t += dt;
    }
}

// gravity along +z (the plain, non-tilted case).
void feedImuUntil(FasterLioFrontend& f, double& t, double until) {
    feedImuWithAcc(f, t, until, V3D(0.0, 0.0, 9.81));
}

// 喂 n 帧静态扫描 (同一份 cloud), IMU 用 acc; t / next_start 跨调用延续。
void runStaticFrames(FasterLioFrontend& f, const V3D& acc, const CloudType::Ptr& cloud, int n, double& t,
                     double& next_start) {
    for (int i = 0; i < n; ++i) {
        const double start = next_start;
        const double end = start + 0.1;
        // 多喂 20 ms, 保证核心 SyncPackages 有一个 >= end_time 的 IMU 样本。
        feedImuWithAcc(f, t, end + 0.02, acc);
        rosiwit_slam::LidarFrame frame;
        frame.cloud = cloud;
        frame.start_time = start;
        frame.end_time = end;
        frame.imu_gap = false;
        f.onLidar(frame);
        next_start = end;
    }
}

// 4 m x 2 m 世界水平地面 (z = 0, 0.2 m 网格), 用给定 acc 对应的 R_align 转到
// IMU body 系: p_body = R_align^T * p_world。传感器俯仰时真实地面在 body 里就是
// 这样倾斜的 (静止时 -acc 指向地面法向)。
CloudType::Ptr makeWorldGroundPlaneInBody(const V3D& acc) {
    const M3D r_align = Eigen::Quaterniond::FromTwoVectors((-acc).normalized(), V3D(0.0, 0.0, -1.0))
                            .toRotationMatrix();
    CloudType::Ptr cloud(new CloudType());
    for (int ix = 0; ix <= 20; ++ix) {
        for (int iy = 0; iy <= 10; ++iy) {
            const V3D p_world(static_cast<double>(ix) * 0.2, static_cast<double>(iy) * 0.2, 0.0);
            const V3D p_body = r_align.transpose() * p_world;
            pcl::PointXYZINormal p;
            p.x = static_cast<float>(p_body.x());
            p.y = static_cast<float>(p_body.y());
            p.z = static_cast<float>(p_body.z());
            p.intensity = 1.0f;
            p.curvature = 0.0f;
            cloud->push_back(p);
        }
    }
    return cloud;
}

// 平面法向 = 协方差最小特征值方向 (符号不定, 用 |dot| 判断)。点云/点集通用。
template <typename Container>
bool planeNormal(const Container& pts, V3D& normal) {
    if (pts.size() < 3) return false;
    V3D mean = V3D::Zero();
    for (const auto& p : pts) mean += V3D(p.x, p.y, p.z);
    mean /= static_cast<double>(pts.size());
    M3D cov = M3D::Zero();
    for (const auto& p : pts) {
        const V3D d = V3D(p.x, p.y, p.z) - mean;
        cov += d * d.transpose();
    }
    cov /= static_cast<double>(pts.size());
    Eigen::SelfAdjointEigenSolver<M3D> es(cov);
    if (es.info() != Eigen::Success) return false;
    normal = es.eigenvectors().col(0);   // 最小特征值
    const double n = normal.norm();
    if (!(n > 1e-9)) return false;
    normal /= n;
    return true;
}

double angleDeg(const V3D& a, const V3D& b) {
    const double c = std::max(-1.0, std::min(1.0, a.normalized().dot(b.normalized())));
    return std::acos(c) * 180.0 / M_PI;
}

double cloudSpanZ(const CloudType& cloud) {
    if (cloud.empty()) return 0.0;
    float zmin = cloud.points.front().z, zmax = zmin;
    for (const auto& p : cloud.points) {
        zmin = std::min(zmin, p.z);
        zmax = std::max(zmax, p.z);
    }
    return static_cast<double>(zmax - zmin);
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
    // mapping.faster_lio.gravity_align 不读取 (只告警), 世界对齐键与 fast_lio2 共用。
    EXPECT_NE(err.find("mapping.faster_lio.gravity_align"), std::string::npos) << err;
    EXPECT_TRUE(cfg.gravity_align);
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

// Task 6: the world frame must be gravity aligned. The IMU measures a tilted
// specific force (30 deg pitch: acc = 9.81 * (0, sin30, cos30)) and the ground
// is the true world-horizontal 4 m x 2 m plane expressed in the body frame.
// Accepted outputs (odom pose, world cloud, keyframe pose, global map) must be
// in the gravity-aligned frame; the body cloud must stay IMU body.
TEST(FasterLioFrontend, GravityAlignRotatesWorldToZUp) {
    const std::string path = writeYaml("test_faster_lio_frontend_grav.yaml", kGravityAlignYaml);
    FasterLioConfig cfg;
    ASSERT_TRUE(parseFasterLioConfig(path, cfg));
    ASSERT_TRUE(cfg.gravity_align);

    const V3D acc = 9.81 * V3D(0.0, std::sin(30.0 * M_PI / 180.0), std::cos(30.0 * M_PI / 180.0));
    const V3D up_body = (-acc).normalized();   // 地面法向在 body 系 (静止时)

    FasterLioFrontend f;
    ASSERT_TRUE(f.init(path));
    double t = 0.0;
    double next_start = 0.0;
    const CloudType::Ptr ground = makeWorldGroundPlaneInBody(acc);
    runStaticFrames(f, acc, ground, 3, t, next_start);

    PoseStamped odom;
    ASSERT_TRUE(f.getOdometry(odom));

    // 1) R_align 把 body 里的重力反方向旋到 -z。
    const V3D gravity_world = odom.rot * up_body;
    EXPECT_LT(angleDeg(gravity_world, V3D(0.0, 0.0, -1.0)), 0.5)
        << "odom.rot * up_body = " << gravity_world.transpose();

    // 2) world 地面法向 == +z (取符号使 z > 0)。
    CloudType::Ptr body, world;
    ASSERT_TRUE(f.getClouds(body, world));
    ASSERT_FALSE(world->empty());
    V3D n_world;
    ASSERT_TRUE(planeNormal(*world, n_world));
    if (n_world.z() < 0.0) n_world = -n_world;
    EXPECT_LT(angleDeg(n_world, V3D(0.0, 0.0, 1.0)), 2.0) << "world normal = " << n_world.transpose();
    EXPECT_LT(cloudSpanZ(*world), 0.05) << "world z span = " << cloudSpanZ(*world);

    // 3) body 点云仍是 IMU body: 法向还是 body 里的重力反方向 (与 z 差 30 deg)。
    ASSERT_FALSE(body->empty());
    V3D n_body;
    ASSERT_TRUE(planeNormal(*body, n_body));
    if (n_body.dot(up_body) < 0.0) n_body = -n_body;
    EXPECT_LT(angleDeg(n_body, up_body), 2.0) << "body normal = " << n_body.transpose();
    EXPECT_GT(angleDeg(n_body, V3D(0.0, 0.0, 1.0)), 20.0);

    // 4) keyframe pose 与对齐后的 odom 一致 (同一核心状态, 阈值比较前已对齐)。
    KeyFrame kf;
    ASSERT_TRUE(f.getKeyFrame(kf));
    EXPECT_LT((kf.pose.rot - odom.rot).norm(), 1e-9);
    EXPECT_LT((kf.pose.trans - odom.trans).norm(), 1e-9);

    // 5) global map 同样落在水平面。
    PointVec map;
    ASSERT_TRUE(f.getGlobalMap(map));
    ASSERT_FALSE(map.empty());
    V3D n_map;
    ASSERT_TRUE(planeNormal(map, n_map));
    if (n_map.z() < 0.0) n_map = -n_map;
    EXPECT_LT(angleDeg(n_map, V3D(0.0, 0.0, 1.0)), 2.0) << "map normal = " << n_map.transpose();

    std::remove(path.c_str());
}

// gravity_align: false => R_align = I: the first frame stays the world frame,
// so the tilt shows up unchanged in odom/world/map.
TEST(FasterLioFrontend, GravityAlignDisabledKeepsInitialFrame) {
    const std::string path = writeYaml("test_faster_lio_frontend_nograv.yaml", kGravityAlignDisabledYaml);
    FasterLioConfig cfg;
    ASSERT_TRUE(parseFasterLioConfig(path, cfg));
    ASSERT_FALSE(cfg.gravity_align);

    const V3D acc = 9.81 * V3D(0.0, std::sin(30.0 * M_PI / 180.0), std::cos(30.0 * M_PI / 180.0));
    const V3D up_body = (-acc).normalized();

    FasterLioFrontend f;
    ASSERT_TRUE(f.init(path));
    double t = 0.0;
    double next_start = 0.0;
    const CloudType::Ptr ground = makeWorldGroundPlaneInBody(acc);
    runStaticFrames(f, acc, ground, 3, t, next_start);

    PoseStamped odom;
    ASSERT_TRUE(f.getOdometry(odom));
    EXPECT_LT((odom.rot - M3D::Identity()).norm(), 1e-6) << "odom.rot = " << odom.rot;

    CloudType::Ptr body, world;
    ASSERT_TRUE(f.getClouds(body, world));
    ASSERT_FALSE(world->empty());
    V3D n_world;
    ASSERT_TRUE(planeNormal(*world, n_world));
    if (n_world.dot(up_body) < 0.0) n_world = -n_world;
    // 未对齐: 地面法向仍是倾斜的 body up, 与 +z 差 ~30 deg (> 20 deg)。
    EXPECT_LT(angleDeg(n_world, up_body), 2.0) << "world normal = " << n_world.transpose();
    EXPECT_GT(angleDeg(n_world, V3D(0.0, 0.0, 1.0)), 20.0);

    PointVec map;
    ASSERT_TRUE(f.getGlobalMap(map));
    ASSERT_FALSE(map.empty());
    V3D n_map;
    ASSERT_TRUE(planeNormal(map, n_map));
    if (n_map.dot(up_body) < 0.0) n_map = -n_map;
    EXPECT_LT(angleDeg(n_map, up_body), 2.0) << "map normal = " << n_map.transpose();

    std::remove(path.c_str());
}
