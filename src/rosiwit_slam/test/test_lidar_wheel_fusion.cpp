// test/test_lidar_wheel_fusion.cpp
//
// 建图前端里轮速量测与激光更新的先后顺序 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D1).
//
// 轮速量测在激光更新**之后**、入图之前施加. 放在激光更新之前时, 它通过 P 的位置-速度协方差把位置
// 往前推, 激光再把位置拉回到地图沿轴结构上, 而地图正是按拉回后的位姿入图的: 回拉被记进地图、前推
// 不被记, 长走廊里形成只朝后转的棘轮 (2026-12-07 回放: 120-130s 位移比 0.81; 换顺序后 0.94).
#include <gtest/gtest.h>

#include <memory>

#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/lidar_processor.h"

namespace {

// 地图是 x=5 的一面稠密墙, 扫描是同一面墙; 滤波器以 0.2 m/s 沿 +x 运动, 轮速量测说 1.0 m/s.
struct WheelOrderScene {
    Config cfg;
    std::shared_ptr<IESKF> kf;
    std::unique_ptr<LidarProcessor> lp;
    V3D v_at_first_lidar_call = V3D::Zero();
    int lidar_calls = 0;

    void build() {
        cfg = Config();
        cfg.scan_resolution = 0.0;
        cfg.enable_genz_weight = false;
        cfg.min_effective_points = 1;
        cfg.odom_mode = "fuse";
        cfg.odom_fuse = true;
        cfg.wheel_speed_sigma = 0.05;
        cfg.odom_vel_min_span = 0.05;
        cfg.odom_vel_max_span = 0.5;
        cfg.wheel_min_speed = 0.01;
        kf = std::make_shared<IESKF>();
        kf->P().setIdentity();
        kf->x().v = V3D(0.2, 0.0, 0.0);
        lp.reset(new LidarProcessor(cfg, kf));

        PointVec wall;
        for (int iy = 0; iy < 20; ++iy) {
            for (int iz = 0; iz < 20; ++iz) {
                PointType p;
                p.x = 5.0f;
                p.y = iy * 0.05f;
                p.z = iz * 0.05f;
                wall.push_back(p);
            }
        }
        lp->initCloudMap(wall);
        cloud.reset(new CloudType);
        for (const PointType& p : wall) cloud->push_back(p);
        cloud->width = static_cast<uint32_t>(cloud->size());
        cloud->height = 1;
        cloud->is_dense = true;

        kf->setLossFunction([this](State& s, SharedState& d) {
            lp->updateLossFunc(s, d);
            if (lidar_calls++ == 0) v_at_first_lidar_call = s.v;   // 激光更新的第一个线性化点 = 它的先验
        });
    }

    CloudType::Ptr cloud;

    void run() {
        // 里程计: IMU 原点在 odom 系沿 +x 以 1.0 m/s 运动
        for (int k = 0; k <= 10; ++k) {
            const double t = 0.01 * k;
            lp->pushWheelOdom(t, V3D(1.0 * t, 0.0, 0.0), M3D::Identity());
        }
        SyncPackage pkg;
        pkg.cloud = cloud;
        pkg.cloud_start_time = 0.0;
        pkg.cloud_end_time = 0.1;
        lp->process(pkg);
    }
};

}  // namespace

TEST(LidarWheelFusion, WheelSpeedDoesNotChangeLidarPrior) {
    WheelOrderScene scene;
    scene.build();
    const V3D v0 = scene.kf->x().v;
    scene.run();
    ASSERT_GE(scene.lidar_calls, 1);
    // 激光更新开始时速度还是进入本帧时的值: 轮速量测没有先于激光更新改状态
    EXPECT_DOUBLE_EQ(scene.v_at_first_lidar_call.x(), v0.x());
    EXPECT_DOUBLE_EQ(scene.v_at_first_lidar_call.y(), v0.y());
    EXPECT_DOUBLE_EQ(scene.v_at_first_lidar_call.z(), v0.z());
}

TEST(LidarWheelFusion, WheelSpeedMovesPosteriorVelocityTowardWheel) {
    WheelOrderScene scene;
    scene.build();
    scene.run();
    // 墙的法向是 x, 扫描与地图重合: 激光更新本身不改速度 (位置沿 x 的残差为 0).
    // 帧结束时速度被轮速量测 (1.0 m/s) 拉高, 但不会一步到位 (sigma 0.05 m/s, 增益 < 1).
    const double vx = scene.kf->x().v.x();
    EXPECT_GT(vx, 0.2 + 1e-6);
    EXPECT_LT(vx, 1.0);
    EXPECT_NEAR(scene.kf->x().v.y(), 0.0, 1e-12);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
