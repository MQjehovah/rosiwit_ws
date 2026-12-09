// test/test_planar_constraint.cpp
// scan_plane: 从扫描里提水平面, 在 map 系把 roll/pitch 转回竖直 (不动 yaw, 不动安装角).
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "algorithms/localization/constraints/planar_constraint.h"

using namespace rosiwit_slam;

namespace {

// 生成一个绕 y 轴倾斜 tilt_deg 的天花板平面 (z = h + tan(tilt)*x)
CloudType::Ptr mkTiltedCeiling(double h, double tilt_deg, double half = 2.0) {
    CloudType::Ptr c(new CloudType());
    const double k = std::tan(tilt_deg * M_PI / 180.0);
    for (double x = -half; x <= half; x += 0.1)
        for (double y = -half; y <= half; y += 0.1) {
            PointType p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            p.z = static_cast<float>(h + k * x);
            c->push_back(p);
        }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

PoseStamped mkPose(double yaw_deg = 0.0) {
    PoseStamped p;
    p.trans = V3D::Zero();
    p.rot = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix();
    return p;
}

PlanarConstraintConfig cfg(const std::string& mode) {
    PlanarConstraintConfig c;
    c.mode = mode;
    c.max_tilt_deg = 35.0;
    c.max_correction_deg = 15.0;
    return c;
}

double yawOf(const M3D& R) { return std::atan2(R(1, 0), R(0, 0)); }

// ---- ground_plane / 电梯锁测试辅助 ----

M3D mountPitched(double deg) {
    return Eigen::AngleAxisd(deg * M_PI / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
}

// 车体系水平地面点 (z=-h), 雷达在原点
std::vector<Eigen::Vector3d> floorPointsBase(double h, double cx = 0.0, double cy = 0.0,
                                             double half = 2.0, double step = 0.1) {
    std::vector<Eigen::Vector3d> pts;
    for (double x = cx - half; x <= cx + half; x += step)
        for (double y = cy - half; y <= cy + half; y += step)
            pts.emplace_back(x, y, -h);
    return pts;
}

// 车体系竖直墙 (无水平地面): 2m 方框, z=-1.2..1.5
std::vector<Eigen::Vector3d> wallPointsBase(double cx = 0.0, double cy = 0.0) {
    std::vector<Eigen::Vector3d> pts;
    for (double a = -2.0; a <= 2.0; a += 0.05)
        for (double z = -1.2; z <= 1.5; z += 0.05) {
            pts.emplace_back(cx + 2.0, cy + a, z);
            pts.emplace_back(cx - 2.0, cy + a, z);
            pts.emplace_back(cx + a, cy + 2.0, z);
            pts.emplace_back(cx + a, cy - 2.0, z);
        }
    return pts;
}

// base 系点 -> 雷达/IMU 系 (扫描)
CloudType::Ptr sensorCloud(const M3D& R_bl, const std::vector<Eigen::Vector3d>& base_pts) {
    CloudType::Ptr c(new CloudType());
    const M3D Rt = R_bl.transpose();
    for (const auto& pb : base_pts) {
        const Eigen::Vector3d ps = Rt * pb;
        PointType p;
        p.x = static_cast<float>(ps.x());
        p.y = static_cast<float>(ps.y());
        p.z = static_cast<float>(ps.z());
        c->push_back(p);
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

CloudType::Ptr mkFlatMap(double half = 6.0, double step = 0.1) {
    CloudType::Ptr c(new CloudType());
    for (double x = -half; x <= half; x += step)
        for (double y = -half; y <= half; y += step) {
            PointType p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            p.z = 0.0f;
            c->push_back(p);
        }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 地图: 只有 (cx,cy) 所在 0.2m 格是一块 z=-0.6 的低结构, 其余是 z=0 地面
CloudType::Ptr mkMapWithLowPatch(double cx, double cy, double cell = 0.2) {
    CloudType::Ptr c(new CloudType());
    for (double x = -6.0; x <= 6.0; x += 0.1)
        for (double y = -6.0; y <= 6.0; y += 0.1) {
            const bool low = x >= cx && x < cx + cell && y >= cy && y < cy + cell;
            PointType p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            p.z = low ? -0.6f : 0.0f;
            c->push_back(p);
        }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

PoseStamped mkTiltedLidarPose(const M3D& R_bl, double yaw_deg, double tilt_deg,
                              double z, double x = 0.0, double y = 0.0) {
    PoseStamped p;
    const M3D Rz = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const M3D Rt = Eigen::AngleAxisd(tilt_deg * M_PI / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
    p.rot = Rt * Rz * R_bl;
    p.trans = Eigen::Vector3d(x, y, z);
    return p;
}

// 车体系 roll/pitch (deg)
Eigen::Vector2d baseRP(const PoseStamped& p, const M3D& R_bl) {
    const M3D R = p.rot * R_bl.transpose();
    return Eigen::Vector2d(std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI,
                           std::asin(std::max(-1.0, std::min(1.0, -R(2, 0)))) * 180.0 / M_PI);
}

}  // namespace

TEST(ScanPlaneConstraint, LevelsTiltedCeilingAndKeepsYaw) {
    PlanarConstraint pc;
    pc.configure(cfg("scan_plane"));
    PoseStamped pose = mkPose(30.0);
    const double yaw0 = yawOf(pose.rot);
    const double k = std::tan(10.0 * M_PI / 180.0);
    const Eigen::Vector3d n_body(-std::sin(10.0 * M_PI / 180.0), 0.0, std::cos(10.0 * M_PI / 180.0));
    (void)k;

    pc.apply(pose, mkTiltedCeiling(3.0, 10.0));

    const Eigen::Vector3d n_map = pose.rot * n_body;
    EXPECT_GT(n_map.z(), 0.999) << "ceiling normal should be vertical after correction";
    EXPECT_NEAR(yawOf(pose.rot), yaw0, 1e-6) << "yaw must not change";
}

TEST(ScanPlaneConstraint, LevelCeilingLeavesPoseAlone) {
    PlanarConstraint pc;
    pc.configure(cfg("scan_plane"));
    PoseStamped pose = mkPose(12.0);
    const M3D R0 = pose.rot;
    pc.apply(pose, mkTiltedCeiling(3.0, 0.0));
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) EXPECT_NEAR(pose.rot(r, c), R0(r, c), 1e-6);
}

TEST(ScanPlaneConstraint, SkipsCorrectionAboveLimit) {
    PlanarConstraint pc;
    pc.configure(cfg("scan_plane"));   // max_correction_deg = 15
    PoseStamped pose = mkPose(0.0);
    const M3D R0 = pose.rot;
    pc.apply(pose, mkTiltedCeiling(3.0, 40.0));   // 40 deg -> 视为跳变
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) EXPECT_NEAR(pose.rot(r, c), R0(r, c), 1e-6);
}

TEST(ScanPlaneConstraint, PullsZToMapGround) {
    PlanarConstraint pc;
    pc.configure(cfg("scan_plane"));

    // 地图地面 z=0 (1m 格)
    CloudType::Ptr map(new CloudType());
    for (double x = -3.0; x <= 3.0; x += 0.1)
        for (double y = -3.0; y <= 3.0; y += 0.1) {
            PointType p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            p.z = 0.0f;
            map->push_back(p);
        }
    map->width = static_cast<uint32_t>(map->size());
    map->height = 1;
    pc.setMap(map);

    // 扫描: 地板在 -0.8 (传感器离地 0.8), 天花板在 +1.5
    CloudType::Ptr scan(new CloudType());
    for (double x = -2.0; x <= 2.0; x += 0.1)
        for (double y = -2.0; y <= 2.0; y += 0.1) {
            PointType pf;
            pf.x = static_cast<float>(x);
            pf.y = static_cast<float>(y);
            pf.z = -0.8f;
            scan->push_back(pf);
            PointType pc2;
            pc2.x = static_cast<float>(x);
            pc2.y = static_cast<float>(y);
            pc2.z = 1.5f;
            scan->push_back(pc2);
        }
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;

    PoseStamped pose;
    pose.trans = V3D(0.0, 0.0, -1.5);   // 掉到地下
    pose.rot = M3D::Identity();
    for (int i = 0; i < 12; ++i) pc.apply(pose, scan);

    EXPECT_NEAR(pose.trans.z(), 0.8, 0.12) << "z should converge to map ground + sensor height";
}

// 实机场景: 位姿 z 掉到地板以下时, 扫描里的"地板"位于传感器上方(+0.8)。
// 这种情况下"传感器离地高"是负数, 用 gz+h 会算错 —— 必须用"地板平面 == 地图地面"
// 的判据, 收敛结果应让点云地板落在 z=0, 即 pose.z = -0.8。
TEST(ScanPlaneConstraint, PullsZWhenFloorIsAboveSensor) {
    PlanarConstraint pc;
    pc.configure(cfg("scan_plane"));

    CloudType::Ptr map(new CloudType());
    for (double x = -3.0; x <= 3.0; x += 0.1)
        for (double y = -3.0; y <= 3.0; y += 0.1) {
            PointType p;
            p.x = static_cast<float>(x);
            p.y = static_cast<float>(y);
            p.z = 0.0f;
            map->push_back(p);
        }
    map->width = static_cast<uint32_t>(map->size());
    map->height = 1;
    pc.setMap(map);

    CloudType::Ptr scan(new CloudType());
    for (double x = -2.0; x <= 2.0; x += 0.1)
        for (double y = -2.0; y <= 2.0; y += 0.1) {
            PointType pf;
            pf.x = static_cast<float>(x);
            pf.y = static_cast<float>(y);
            pf.z = 0.8f;      // 地板在传感器上方 (位姿过低)
            scan->push_back(pf);
            PointType pc2;
            pc2.x = static_cast<float>(x);
            pc2.y = static_cast<float>(y);
            pc2.z = 3.0f;
            scan->push_back(pc2);
        }
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;

    PoseStamped pose;
    pose.trans = V3D(0.0, 0.0, -1.5);
    pose.rot = M3D::Identity();
    for (int i = 0; i < 12; ++i) pc.apply(pose, scan);

    // 点云地板 F = pose.z + 0.8 应落到地图地面 0
    EXPECT_NEAR(pose.trans.z() + 0.8, 0.0, 0.12) << "scan floor should land on map ground";
}

TEST(ScanPlaneConstraint, NoneModeDoesNothing) {
    PlanarConstraint pc;
    pc.configure(cfg("none"));
    PoseStamped pose = mkPose(0.0);
    const M3D R0 = pose.rot;
    pc.apply(pose, mkTiltedCeiling(3.0, 10.0));
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) EXPECT_NEAR(pose.rot(r, c), R0(r, c), 1e-6);
}

// ---- 39° 俯装 + ground_plane: 姿态/高度用**车体系**估计 ----
TEST(GroundPlaneConstraint, LevelsBodyUnderPitchedMount) {
    const M3D R_bl = mountPitched(39.0);
    PlanarConstraint pc;
    PlanarConstraintConfig c = cfg("ground_plane");
    c.cell = 0.2;
    pc.configure(c);
    pc.setMountExtrinsic(R_bl);
    pc.setMap(mkFlatMap());

    PoseStamped pose = mkTiltedLidarPose(R_bl, 20.0, 5.0, 0.8);
    const std::vector<Eigen::Vector3d> floor = floorPointsBase(1.5);
    for (int i = 0; i < 15; ++i) {
        CloudType::Ptr scan = sensorCloud(R_bl, floor);
        pc.apply(pose, scan);
    }
    const Eigen::Vector2d rp = baseRP(pose, R_bl);
    EXPECT_NEAR(rp.x(), 0.0, 0.5) << "body roll should be level";
    EXPECT_NEAR(rp.y(), 0.0, 0.5) << "body pitch should be level";
    EXPECT_NEAR(pose.trans.z(), 1.5, 0.1) << "lidar z should sit 1.5m above the map floor";
}

// 地面被遮挡 (只有竖直墙): 保持水平, z 不动
TEST(GroundPlaneConstraint, HoldsLevelWhenFloorOccluded) {
    const M3D R_bl = mountPitched(39.0);
    PlanarConstraint pc;
    PlanarConstraintConfig c = cfg("ground_plane");
    c.cell = 0.2;
    pc.configure(c);
    pc.setMountExtrinsic(R_bl);
    pc.setMap(mkFlatMap());

    PoseStamped pose = mkTiltedLidarPose(R_bl, 20.0, 5.0, 0.8);
    const std::vector<Eigen::Vector3d> walls = wallPointsBase();
    for (int i = 0; i < 5; ++i) {
        CloudType::Ptr scan = sensorCloud(R_bl, walls);
        pc.apply(pose, scan);
    }
    const Eigen::Vector2d rp = baseRP(pose, R_bl);
    EXPECT_NEAR(rp.x(), 0.0, 0.5) << "occluded floor: body should still be level";
    EXPECT_NEAR(rp.y(), 0.0, 0.5);
    EXPECT_NEAR(pose.trans.z(), 0.8, 1e-6) << "occluded floor: z must not move";
}

// 工作站/充电桩: 地图局部最低点是结构, 不是地面 -> 不能把 z 拉下去
TEST(GroundPlaneConstraint, IgnoresDockLowPatch) {
    const M3D R_bl = mountPitched(39.0);
    PlanarConstraint pc;
    PlanarConstraintConfig c = cfg("ground_plane");
    c.cell = 0.2;
    pc.configure(c);
    pc.setMountExtrinsic(R_bl);
    pc.setMap(mkMapWithLowPatch(1.0, 1.0, 0.2));

    PoseStamped pose = mkTiltedLidarPose(R_bl, 15.0, 3.0, 0.8, 1.0, 1.0);
    const std::vector<Eigen::Vector3d> floor = floorPointsBase(1.5, 1.0, 1.0);
    for (int i = 0; i < 12; ++i) {
        CloudType::Ptr scan = sensorCloud(R_bl, floor);
        pc.apply(pose, scan);
    }
    EXPECT_NEAR(pose.trans.z(), 1.5, 0.1) << "dock low patch must not become the floor";
}

// 电梯锁 helper: 保持进梯瞬间的 roll/pitch (不依赖标称安装角), yaw 用当前的, z 命中保持值
TEST(PlanarConstraint, ElevatorLockHoldsEntryAttitudeAndZ) {
    const M3D R_bl = mountPitched(39.0);
    // 进梯瞬间: yaw 30°, 安装角 + 额外 3° 倾斜 (模拟安装角不准/匹配残差)
    const PoseStamped hold = mkTiltedLidarPose(R_bl, 30.0, 3.0, 0.9);
    const M3D R_hold = hold.rot;

    // 当前位姿: yaw 60°, 另一个错误倾斜
    PoseStamped p = mkTiltedLidarPose(R_bl, 60.0, 7.0, 0.5);
    lockPoseToAttitude(p, R_hold, 1.48);

    EXPECT_NEAR(p.trans.z(), 1.48, 1e-9);

    // 去掉各自 yaw 后, roll/pitch 部分应与进梯瞬间完全一致
    const double yaw_now = std::atan2(p.rot(1, 0), p.rot(0, 0));
    const double yaw_hold = std::atan2(R_hold(1, 0), R_hold(0, 0));
    const M3D T_now = Eigen::AngleAxisd(-yaw_now, V3D::UnitZ()).toRotationMatrix() * p.rot;
    const M3D T_hold = Eigen::AngleAxisd(-yaw_hold, V3D::UnitZ()).toRotationMatrix() * R_hold;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) EXPECT_NEAR(T_now(r, c), T_hold(r, c), 1e-9);

    EXPECT_NEAR(yaw_now * 180.0 / M_PI, 60.0, 0.5) << "yaw should follow the current pose";
}

// catkin_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main), 测试须自带 main
int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
