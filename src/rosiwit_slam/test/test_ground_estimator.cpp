// test/test_ground_estimator.cpp
//
// 地面量测 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D7):
// 从一帧扫描估计脚下地面的平面 -> 世界系法向 + 传感器离地高度.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "algorithms/fast_lio2/map_builder/ground_estimator.h"

namespace {

M3D rotZ(double a) { return Eigen::AngleAxisd(a, V3D::UnitZ()).toRotationMatrix(); }
M3D rotX(double a) { return Eigen::AngleAxisd(a, V3D::UnitX()).toRotationMatrix(); }

struct Scene {
    // 世界系里的一张地面: z = z0 + sx*x + sy*y, 水平距离 [rmin, rmax], 网格间距 step, 噪声 sigma (m).
    // keep_every > 1: 抽稀 (每 keep_every 个点留 1 个); skip_r_lt: 不生成水平距离小于它的点 (被车体挡住);
    // [a0, a1] (deg): 只生成这个方位范围 (默认整圈)
    static void addFloor(CloudType &cloud, double z0, double sx, double sy, double step, double rmin, double rmax,
                         double sigma, unsigned seed, double r_wl_roll, double yaw, int keep_every = 1,
                         double skip_r_lt = 0.0, double a0 = -180.0, double a1 = 180.0) {
        std::mt19937 rng(seed);
        std::normal_distribution<double> nd(0.0, sigma);
        const M3D R_wl = rotZ(yaw) * rotX(r_wl_roll);   // 雷达斜装: 先绕 x 滚转, 再绕 z 航向
        for (double x = -rmax; x <= rmax; x += step) {
            for (double y = -rmax; y <= rmax; y += step) {
                const double rh = std::hypot(x, y);
                if (rh < rmin || rh > rmax) continue;
                if (rh < skip_r_lt) continue;
                double a = std::atan2(y, x) * 180.0 / M_PI;
                if (a < a0 || a > a1) continue;
                if (keep_every > 1 &&
                    ((static_cast<long>(std::llround(x / step)) * 7919 +
                      static_cast<long>(std::llround(y / step)) * 104729) % keep_every) != 0)
                    continue;
                V3D pw(x + nd(rng), y + nd(rng), z0 + sx * x + sy * y + nd(rng));
                const V3D pl = R_wl.transpose() * pw;   // 雷达原点在世界系原点
                PointType p;
                p.x = static_cast<float>(pl.x());
                p.y = static_cast<float>(pl.y());
                p.z = static_cast<float>(pl.z());
                cloud.push_back(p);
            }
        }
    }

    // 一个水平板 (车体 / 货物顶面): 高度 z, 水平距离 [r0, r1], 扇区 [a0, a1] (deg)
    static void addPlate(CloudType &cloud, double z, double step, double r0, double r1, double a0, double a1,
                         double r_wl_roll, double yaw) {
        const M3D R_wl = rotZ(yaw) * rotX(r_wl_roll);
        for (double x = -r1; x <= r1; x += step) {
            for (double y = -r1; y <= r1; y += step) {
                const double rh = std::hypot(x, y);
                if (rh < r0 || rh > r1) continue;
                double a = std::atan2(y, x) * 180.0 / M_PI;
                if (a < a0 || a > a1) continue;
                const V3D pl = R_wl.transpose() * V3D(x, y, z);
                PointType p;
                p.x = static_cast<float>(pl.x());
                p.y = static_cast<float>(pl.y());
                p.z = static_cast<float>(pl.z());
                cloud.push_back(p);
            }
        }
    }

    // 一面竖直墙: x = xw, y in [-w, w], z in [zlo, zhi]
    static void addWall(CloudType &cloud, double xw, double w, double zlo, double zhi, double step) {
        for (double y = -w; y <= w; y += step)
            for (double z = zlo; z <= zhi; z += step) {
                PointType p;
                p.x = static_cast<float>(xw);
                p.y = static_cast<float>(y);
                p.z = static_cast<float>(z);
                cloud.push_back(p);
            }
    }

    static CloudType::Ptr make() {
        CloudType::Ptr c(new CloudType);
        return c;
    }
    static void finalize(CloudType::Ptr &c) {
        c->width = static_cast<uint32_t>(c->size());
        c->height = 1;
        c->is_dense = true;
    }
};

const double kRoll = 40.0 * M_PI / 180.0;   // 万集 722 实车: 雷达绕 x 斜装约 40°
const double kYaw = 2.4;                    // 任意航向
const V3D kOrigin = V3D::Zero();

}  // namespace

// 平地, 雷达水平: 法向竖直, 离地高度 1.1 m.
TEST(GroundEstimator, FlatFloorLevelSensor) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, 0.0, 0.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.normal_w.z(), 1.0, 1e-3);
    EXPECT_NEAR(r.height, 1.1, 0.01);
    EXPECT_LT(r.rms, 0.01);
    EXPECT_GT(r.n_inliers, 1000);
}

// 雷达斜装 40° + 任意航向: 在世界系 (重力对齐) 里估计, 结果与安装、航向无关.
TEST(GroundEstimator, RolledMountAndYawGiveTheSameWorldPlane) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, kRoll, kYaw);
    Scene::finalize(cloud);
    const M3D R_wl = rotZ(kYaw) * rotX(kRoll);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, R_wl, kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.normal_w.z(), 1.0, 1e-3);
    EXPECT_NEAR(r.height, 1.1, 0.01);
    EXPECT_GT(r.n_sectors, 30);
}

// 车体自身: 一块离传感器 0.27 m 的水平板, 挡住 1.6 m 以内的地面, 并伸到 2.2 m. 它比地面高 0.83 m,
// 不是任何扇区的"最低", 拟合出来的仍是地面 —— 旧的"天底夹角 60~84°"选点拟合到的是这块板.
TEST(GroundEstimator, VehicleBodyIsNotTheGround) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, kRoll, kYaw, 1, 1.6);
    Scene::addPlate(*cloud, -0.27, 0.05, 0.4, 2.2, -180.0, 180.0, kRoll, kYaw);
    Scene::finalize(cloud);
    const M3D R_wl = rotZ(kYaw) * rotX(kRoll);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, R_wl, kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.height, 1.1, 0.02) << "拟合到车体了";
    EXPECT_NEAR(r.normal_w.z(), 1.0, 2e-3);
}

// 地面上的货物 (0.5 m 高, 占两个扇区): 那两个扇区的最低点是货物顶面, 作为离群点被剔掉.
TEST(GroundEstimator, ObstacleOnTheFloorIsAnOutlier) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, 0.0, 0.0);
    Scene::addPlate(*cloud, -0.6, 0.05, 3.0, 4.5, 30.0, 55.0, 0.0, 0.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.height, 1.1, 0.01);
    EXPECT_NEAR(r.normal_w.z(), 1.0, 1e-3);
}

// 车体占多数: 窄通道里地面只在正前方 60° 内看得见 (远处才越过车体), 车体顶面又密又大 —— "最低层"里
// 车体点占 ~90%. 实车日志里约 9% 的帧把车体 (离地 0.27 m) 当成了地面. 初值必须取自最低的那一层.
TEST(GroundEstimator, BodyDominatingTheLowestBandIsStillNotTheGround) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, 0.0, 0.0, 2, 0.0, -30.0, 30.0);
    Scene::addPlate(*cloud, -0.27, 0.03, 0.4, 3.2, -180.0, 180.0, 0.0, 0.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.height, 1.1, 0.02) << "拟合到车体了";
    EXPECT_NEAR(r.normal_w.z(), 1.0, 2e-3);
}

// 地面几乎看不见 (只有 20° 扇区里远处一小块, 100 多个点), 车体顶面铺满其余扇区: 按比例取"最低 20%"会把
// 车体也卷进初值, 结果又拟合到车体. 初值必须是"比最低点高 10 cm 以内的那一层", 地面点太少时判无效.
TEST(GroundEstimator, FloorBarelyVisibleIsInvalid) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, 0.0, 0.0, 4, 0.0, -10.0, 10.0);
    Scene::addPlate(*cloud, -0.27, 0.03, 0.4, 3.2, -180.0, 180.0, 0.0, 0.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    EXPECT_FALSE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
}

// 只有车体 (离传感器 0.27 m), 看不到地面: 地面离传感器至少要有 ground_min_height (默认 0.3 m).
TEST(GroundEstimator, BodyAloneIsInvalid) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addPlate(*cloud, -0.27, 0.03, 0.4, 3.2, -180.0, 180.0, 0.0, 0.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    EXPECT_FALSE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
    EXPECT_STREQ(r.why, "too-high");
    cfg.ground_min_height = 0.2;
    EXPECT_TRUE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.height, 0.27, 0.01);
}

// 坡道: 沿 y 上坡 5% (2.86°). 法向随之倾斜; height 是到斜面的垂直距离 (1.1*cos), 除以 n_z 得到
// 传感器正下方地面距离 1.1.
TEST(GroundEstimator, SlopedFloor) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.05, 0.08, 0.3, 14.0, 0.004, 1, kRoll, 0.0);
    Scene::finalize(cloud);
    const M3D R_wl = rotX(kRoll);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, R_wl, kOrigin, kOrigin, cfg, r));
    const V3D expected = V3D(0.0, -0.05, 1.0).normalized();
    EXPECT_LT((r.normal_w - expected).norm(), 2e-3);
    EXPECT_NEAR(r.height / r.normal_w.z(), 1.1, 0.01);
}

// 稀疏扫描 (每 6 个点取 1 个, 手持代理的抽稀倍数): 仍然有效.
TEST(GroundEstimator, SparseScan) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, kRoll, kYaw, 6);
    Scene::finalize(cloud);
    const M3D R_wl = rotZ(kYaw) * rotX(kRoll);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, R_wl, kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.height, 1.1, 0.015);
    EXPECT_NEAR(r.normal_w.z(), 1.0, 2e-3);
}

// 位姿平移不影响量测: 点云与平面随位姿一起平移, 高度不变 (这正是旧实现"残差恒等于标定误差"的根源,
// 所以 z 的参考只能来自地面高度, 不能来自本帧平面).
TEST(GroundEstimator, HeightIsIndependentOfPoseTranslation) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, kRoll, kYaw);
    Scene::finalize(cloud);
    const M3D R_wl = rotZ(kYaw) * rotX(kRoll);
    GroundEstimator::Result a, b;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, R_wl, V3D(3.0, -2.0, 0.4), V3D(3.0, -2.0, 0.4), cfg, a));
    ASSERT_TRUE(GroundEstimator().estimate(cloud, R_wl, V3D(-40.0, 17.0, -0.6), V3D(-40.0, 17.0, -0.6), cfg, b));
    EXPECT_NEAR(a.height, 1.1, 0.01);
    EXPECT_NEAR(b.height, a.height, 1e-9);
    EXPECT_NEAR(a.normal_w.z(), 1.0, 1e-3);
}

// 看不到地面 (只有墙): 无效.
TEST(GroundEstimator, NoFloorIsInvalid) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addWall(*cloud, 5.0, 10.0, -1.5, 2.0, 0.08);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    EXPECT_FALSE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
}

// 地面只有一小块 (1.2~1.23 m 的环, 不到 50 个点): 内点太少, 无效.
TEST(GroundEstimator, TooFewInliersIsInvalid) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 1.2, 1.23, 0.004, 1, 0.0, 0.0);
    Scene::finalize(cloud);
    EXPECT_LT(cloud->size(), 50u);
    GroundEstimator::Result r;
    EXPECT_FALSE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
}

// 地面只占 30° (3 个扇区): 一张平面的样本够, 但不足以代表脚下的地面, 无效.
TEST(GroundEstimator, NarrowWedgeIsInvalid) {
    Config cfg;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, 0.0, 0.0, 1, 0.0, 40.0, 70.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    EXPECT_FALSE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
}

// 配置里的距离窗生效: 最近 3 m 以内没有地面时, 用 3~12 m 的地面仍然得到同一张平面.
TEST(GroundEstimator, RangeWindowIsConfigurable) {
    Config cfg;
    cfg.ground_min_range = 3.0;
    auto cloud = Scene::make();
    Scene::addFloor(*cloud, -1.1, 0.0, 0.0, 0.08, 0.3, 14.0, 0.004, 1, 0.0, 0.0, 1, 3.0);
    Scene::finalize(cloud);
    GroundEstimator::Result r;
    ASSERT_TRUE(GroundEstimator().estimate(cloud, M3D::Identity(), kOrigin, kOrigin, cfg, r));
    EXPECT_NEAR(r.height, 1.1, 0.01);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
