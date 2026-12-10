// test/test_lidar_ground.cpp
//
// 地面量测在建图前端里的接线 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D7):
//   传感器沿地面平行移动: n·v = 0 (n = 地面法向, 世界系). 平地即 v.z ≈ 0, 坡道自动是 v*tan(坡度);
//   与位姿、与地图都无关, 没有会积累的参考量.
//
// 地面/姿态约束的三个模式 mapping.frontend.planar.mode (2026-12-10-config-naming-align-design.md):
//   none         不约束
//   lock_zrp     每帧 z := planar.z + planar.sensor_height, v.z = 0, roll/pitch 锁到首帧平地姿态
//   ground_plane 即上面的地面量测
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>

#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/imu_processor.h"
#include "algorithms/fast_lio2/map_builder/lidar_processor.h"

namespace {

struct GroundScene {
    Config cfg;
    std::shared_ptr<IESKF> kf;
    std::unique_ptr<LidarProcessor> lp;
    int n_floor = 0;
    CloudType::Ptr last_cloud;

    // 地图: x=5 处一面墙 (法向 x, 对速度没有任何信息). 扫描: 同一面墙 + 脚下一张地面 z = -1.1 + slope*y.
    // 入图距离限 0.5 m: 扫描点不进地图, 地图始终是初始的墙.
    // planar_mode 不传时按旧开关的语义从 ground_on 推 (true -> ground_plane, false -> none)。
    // planar_from 给了就把解析结果的 planar 三项搬进来 (端到端: 配置文件 -> 前端行为)。
    void setup(bool ground_on, double slope, const char* planar_mode = nullptr, double sensor_height = 0.0,
               double planar_z = 0.0, const Config* planar_from = nullptr) {
        cfg = Config();
        cfg.scan_resolution = 0.0;
        cfg.enable_genz_weight = true;
        cfg.lidar_cov_inv = 5000.0;
        cfg.map_resolution = 0.3;
        cfg.min_effective_points = 1;
        cfg.map_insert_max_range = 0.5;
        cfg.planar_mode = planar_mode ? planar_mode : (ground_on ? "ground_plane" : "none");
        cfg.planar_sensor_height = sensor_height;
        cfg.planar_z = planar_z;
        if (planar_from) {
            cfg.planar_mode = planar_from->planar_mode;
            cfg.planar_sensor_height = planar_from->planar_sensor_height;
            cfg.planar_z = planar_from->planar_z;
        }
        kf = std::make_shared<IESKF>();
        kf->P().setIdentity();
        lp.reset(new LidarProcessor(cfg, kf));

        PointVec map_pts;
        for (int iy = 0; iy < 20; ++iy)
            for (int iz = 0; iz < 20; ++iz) {
                PointType p;
                p.x = 5.0f;
                p.y = iy * 0.05f;
                p.z = iz * 0.05f;
                map_pts.push_back(p);
            }
        lp->initCloudMap(map_pts);

        CloudType::Ptr cloud(new CloudType);
        for (const PointType &p : map_pts) {
            PointType q = p;
            q.x += 0.03f;
            cloud->push_back(q);
        }
        n_floor = 0;
        for (double x = -12.0; x <= 12.0; x += 0.3)
            for (double y = -12.0; y <= 12.0; y += 0.3) {
                const double r = std::hypot(x, y);
                if (r < 1.5 || r > 12.0) continue;
                PointType q;
                q.x = static_cast<float>(x);
                q.y = static_cast<float>(y);
                q.z = static_cast<float>(-1.1 + slope * y);
                cloud->push_back(q);
                ++n_floor;
            }
        cloud->width = static_cast<uint32_t>(cloud->size());
        cloud->height = 1;
        cloud->is_dense = true;
        last_cloud = cloud;
        kf->setLossFunction([&](State &s, SharedState &d) { lp->updateLossFunc(s, d); });
        run(0.1, cloud);
    }

    void run(double t_end, const CloudType::Ptr &cloud) {
        SyncPackage pkg;
        pkg.cloud = cloud;
        pkg.cloud_start_time = t_end - 0.1;
        pkg.cloud_end_time = t_end;
        lp->process(pkg);
    }
};

}  // namespace

// 出厂关; 配置里不写也是关 (设计文档 D7 的 A/B: 开着会把坡道深度按含姿态误差的坡度积分).
TEST(LidarGround, DisabledByDefault) {
    Config cfg;
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_z, 0.0);
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
    EXPECT_DOUBLE_EQ(cfg.ground_vz_sigma, 0.02);
}

// ---- mapping.frontend.planar (2026-12-10): 行为与旧开关一一对应 ----
// lock_zrp (= 旧的 planar_lock_enable + planar_lock_roll_pitch: true): 每帧把 IMU body 的世界 z 固定到
// planar.z + planar.sensor_height, v.z 清零. 激光更新把它带偏多少都拉回来.
TEST(LidarGround, LockZrpFixesBodyHeightEveryFrame) {
    GroundScene fx;
    fx.setup(false, 0.0, "lock_zrp", 1.25);
    EXPECT_DOUBLE_EQ(fx.kf->x().t_wi.z(), 1.25);
    fx.kf->x().t_wi.z() = 7.0;
    fx.kf->x().v.z() = 0.3;
    fx.run(0.2, fx.last_cloud);
    EXPECT_DOUBLE_EQ(fx.kf->x().t_wi.z(), 1.25);
    EXPECT_DOUBLE_EQ(fx.kf->x().v.z(), 0.0);
}

// 目标高度是两项之和: footprint 在 planar.z, 地面在 z=0.
TEST(LidarGround, LockZrpLocksToZPlusSensorHeight) {
    GroundScene fx;
    fx.setup(false, 0.0, "lock_zrp", 1.0, 0.5);
    EXPECT_DOUBLE_EQ(fx.kf->x().t_wi.z(), 1.5);
}

// 配置文件端到端: lock_zrp + 可用高度 -> 锁; lock_zrp 没有可用高度 -> 解析降级为 none, 前端不锁
// (不会把车体锁在 z<=0、地面建到 "-安装高度"), 也不会因为前端起不来让整条 pipeline 起不来。
TEST(LidarGround, LockZrpFromConfigFileLocksOnlyWithAUsableHeight) {
    const char* head = "mapping:\n  frontend:\n    planar:\n";
    struct Case { const char* body; const char* mode; double z_after; };
    const Case cases[] = {
        {"      mode: lock_zrp\n      z: 0.0\n      sensor_height: 1.25\n", "lock_zrp", 1.25},
        {"      mode: lock_zrp\n", "none", 7.0},                                  // 没有高度 (无 TF, 配置也没给)
        {"      mode: lock_zrp\n      z: 0.0\n      sensor_height: 0.0\n", "none", 7.0},
    };
    for (const Case& c : cases) {
        const std::string path = "/tmp/lg_planar.yaml";
        {
            std::ofstream f(path);
            f << head << c.body;
        }
        Config parsed;
        testing::internal::CaptureStderr();   // 降级的那几条会告警
        const bool ok = parseFastLio2Config(path, parsed);
        testing::internal::GetCapturedStderr();
        std::remove(path.c_str());
        ASSERT_TRUE(ok) << c.body;
        ASSERT_EQ(parsed.planar_mode, c.mode) << c.body;

        GroundScene fx;
        fx.setup(false, 0.0, nullptr, 0.0, 0.0, &parsed);
        fx.kf->x().t_wi.z() = 7.0;
        fx.run(0.2, fx.last_cloud);
        EXPECT_NEAR(fx.kf->x().t_wi.z(), c.z_after, 1e-6) << c.body;
    }
}

// lock_zrp 不做地面估计: ground_plane 的量测不施加.
TEST(LidarGround, LockZrpDoesNotApplyGroundMeasurement) {
    GroundScene fx;
    fx.setup(false, 0.0, "lock_zrp", 1.25);
    EXPECT_FALSE(fx.lp->groundValid());
}

// none: 高度和竖直速度都留给估计器, 也不做地面估计.
TEST(LidarGround, NoneLeavesBodyHeightToTheEstimator) {
    GroundScene fx;
    fx.setup(false, 0.0, "none", 1.25);
    EXPECT_FALSE(fx.lp->groundValid());
    fx.kf->x().t_wi.z() = 7.0;
    fx.kf->x().v.z() = 0.3;
    fx.run(0.2, fx.last_cloud);
    EXPECT_NE(fx.kf->x().t_wi.z(), 1.25);
    EXPECT_NEAR(fx.kf->x().t_wi.z(), 7.0, 1e-6);
    EXPECT_DOUBLE_EQ(fx.kf->x().v.z(), 0.3);
}

// 初始化 (所有模式): IMU body 的初始世界 z = planar.z + planar.sensor_height (取代旧键 init_z).
TEST(LidarGround, InitSetsBodyHeightToPlanarZPlusSensorHeight) {
    for (const char* mode : {"none", "lock_zrp", "ground_plane"}) {
        Config cfg;
        cfg.planar_mode = mode;
        cfg.planar_z = 0.5;
        cfg.planar_sensor_height = 1.0;
        auto kf = std::make_shared<IESKF>();
        IMUProcessor imu(cfg, kf);
        SyncPackage pkg;
        for (int i = 0; i < cfg.imu_calib_samples + 5; ++i) {
            IMUData d;
            d.acc = V3D(0.0, 0.0, -9.81);
            d.gyro = V3D::Zero();
            d.time = 0.005 * i;
            pkg.imus.push_back(d);
        }
        ASSERT_TRUE(imu.initialize(pkg)) << mode;
        EXPECT_DOUBLE_EQ(kf->x().t_wi.z(), 1.5) << mode;
    }
    // 配置里什么都没写: 从 z=0 起算 (与旧行为一致)
    Config cfg;
    auto kf = std::make_shared<IESKF>();
    IMUProcessor imu(cfg, kf);
    SyncPackage pkg;
    for (int i = 0; i < cfg.imu_calib_samples + 5; ++i) {
        IMUData d;
        d.acc = V3D(0.0, 0.0, -9.81);
        d.gyro = V3D::Zero();
        d.time = 0.005 * i;
        pkg.imus.push_back(d);
    }
    ASSERT_TRUE(imu.initialize(pkg));
    EXPECT_DOUBLE_EQ(kf->x().t_wi.z(), 0.0);
}

// 平地, 车带着 0.2 m/s 的竖直速度误差 (正是 z 漂移的驱动: 竖直速度的持续偏差): 约束把它往 0 拉,
// 水平速度不动. 单帧增益 = P_vz / (P_vz + sigma^2) 量级 (P 取实车的 4e-6).
TEST(LidarGround, VerticalVelocityIsRemovedOnFlatFloor) {
    GroundScene on;
    on.setup(true, 0.0);
    ASSERT_TRUE(on.lp->groundValid());
    EXPECT_NEAR(on.lp->groundNormal().z(), 1.0, 1e-3);
    on.kf->x().v = V3D(0.0, 0.5, 0.2);
    on.kf->P() = M21D::Identity() * 4e-6;
    on.run(0.2, on.last_cloud);
    const V3D v = on.kf->x().v;
    EXPECT_LT(v.z(), 0.2);
    EXPECT_GT(v.z(), 0.2 - 0.005);
    EXPECT_NEAR(v.x(), 0.0, 1e-9);
    EXPECT_NEAR(v.y(), 0.5, 1e-9);

    GroundScene off;
    off.setup(false, 0.0);
    ASSERT_FALSE(off.lp->groundValid());
    off.kf->x().v = V3D(0.0, 0.5, 0.2);
    off.kf->P() = M21D::Identity() * 4e-6;
    off.run(0.2, off.last_cloud);
    EXPECT_DOUBLE_EQ(off.kf->x().v.z(), 0.2);
}

// 坡道: 地面沿 y 上坡 5%, 车以 0.5 m/s 沿 +y 爬坡却没有竖直速度 (v.n != 0). 修正沿地面法向:
// v.z 变正 (爬坡分量 v*tan(坡度)), 不是把坡道压平.
TEST(LidarGround, SlopeGivesTheClimbingVelocity) {
    GroundScene s;
    s.setup(true, 0.05);
    ASSERT_TRUE(s.lp->groundValid());
    const V3D n = s.lp->groundNormal();
    EXPECT_LT((n - V3D(0.0, -0.05, 1.0).normalized()).norm(), 1e-6);
    s.kf->x().v = V3D(0.0, 0.5, 0.0);
    s.kf->P() = M21D::Identity() * 4e-6;
    s.run(0.2, s.last_cloud);
    const V3D v = s.kf->x().v;
    const V3D dv = v - V3D(0.0, 0.5, 0.0);
    EXPECT_GT(v.z(), 0.0);
    EXPECT_LT(v.z(), 0.005);
    // 修正量沿法向 (各向同性 P): dv ∝ n
    EXPECT_LT((dv.normalized() - n).norm(), 1e-6);
    EXPECT_LT(std::fabs(n.dot(v)), std::fabs(n.dot(V3D(0.0, 0.5, 0.0))));
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
