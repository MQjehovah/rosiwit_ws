// test/test_lidar_genz_p2p.cpp
//
// GenZ 加权下"非平面点"的去向 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D6).
//
// GenZ-ICP 把邻域协方差不够平面的点做成点到点残差 (对最近单个地图点, 3 行, 平移块雅可比是 I):
// 每个这样的点在**三个平移方向**各加同样的信息量. 走廊沿轴没有平面结构, 这部分"信息"全来自
// 地图采样 (点云入图的位置跟着当前估计走), 却按测距噪声计权 —— 实测走廊里它占沿车头信息的
// 55~65%, 是建图沿轴停滞的根因. 所以默认不用点到点残差 (FAST-LIO 语义: 平面度不够的点丢弃),
// genz_point_to_point=true 才恢复 GenZ-ICP 的原行为.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/lidar_processor.h"

namespace {

// 地图: x=5 的一面稠密墙 (平面点) + 离墙 1 m 的一小簇三维散点 (非平面点).
// 扫描: 墙沿 x 平移 0.03 (点到面残差 0.03), 散点簇沿 y 平移 0.05 (只有点到点残差能看见 y).
struct GenZScene {
    Config cfg;
    std::shared_ptr<IESKF> kf;
    std::unique_ptr<LidarProcessor> lp;
    int n_wall = 0;
    int n_cluster = 0;
    int n_far = 10;   // with_far 时: 扫描里前 n_far 个墙点被挪到离平面 0.8 m 处

    // 第一次求值 (状态还是单位位姿) 时的法方程
    SharedState run(bool point_to_point, bool with_far = false) {
        cfg = Config();
        cfg.scan_resolution = 0.0;
        cfg.enable_genz_weight = true;
        cfg.genz_point_to_point = point_to_point;
        cfg.genz_near_dist_sq = 1.0;
        cfg.lidar_cov_inv = 5000.0;
        cfg.min_effective_points = 1;
        kf = std::make_shared<IESKF>();
        kf->P().setIdentity();
        lp.reset(new LidarProcessor(cfg, kf));

        PointVec map_pts;
        for (int iy = 0; iy < 20; ++iy) {
            for (int iz = 0; iz < 20; ++iz) {
                PointType p;
                p.x = 5.0f;
                p.y = iy * 0.05f;
                p.z = iz * 0.05f;
                map_pts.push_back(p);
            }
        }
        n_wall = static_cast<int>(map_pts.size());
        // 正八面体的 6 个顶点: 每个点的 5 近邻是其余 5 点, 协方差平面度约 0.17~0.2 (> 阈值 0.1), 确定是非平面点
        const double c[6][3] = {{0.10, 0, 0}, {-0.10, 0, 0}, {0, 0.10, 0}, {0, -0.10, 0}, {0, 0, 0.10}, {0, 0, -0.10}};
        for (const auto& o : c) {
            PointType p;
            p.x = 5.2f + static_cast<float>(o[0]);
            p.y = 2.0f + static_cast<float>(o[1]);
            p.z = 1.0f + static_cast<float>(o[2]);
            p.intensity = 1.0f;   // 标记: 散点簇
            map_pts.push_back(p);
        }
        n_cluster = 6;
        lp->initCloudMap(map_pts);

        CloudType::Ptr cloud(new CloudType);
        int wall_idx = 0;
        for (const PointType& p : map_pts) {
            PointType q = p;
            if (p.intensity > 0.5f) {
                q.y += 0.05f;                       // 散点簇: 沿 y 错开
            } else if (with_far && wall_idx < n_far) {
                q.x += 0.80f;                       // 前 n_far 个墙点离平面 0.8 m: s = 1 - 0.9*0.8/|p| < 0.9
                ++wall_idx;
            } else {
                q.x += 0.03f;                       // 墙: 沿法向错开
                ++wall_idx;
            }
            cloud->push_back(q);
        }
        cloud->width = static_cast<uint32_t>(cloud->size());
        cloud->height = 1;
        cloud->is_dense = true;

        SharedState first;
        bool got = false;
        kf->setLossFunction([&](State& s, SharedState& d) {
            lp->updateLossFunc(s, d);
            if (!got) {
                first = d;
                got = true;
            }
        });
        SyncPackage pkg;
        pkg.cloud = cloud;
        pkg.cloud_start_time = 0.0;
        pkg.cloud_end_time = 0.1;
        lp->process(pkg);
        first.valid = first.valid && got;
        return first;
    }
};

}  // namespace

// 默认: 非平面点不进法方程. 只有墙的 400 个点到面残差; 墙的法向是 x, 平移 y/z 方向没有任何信息.
TEST(LidarGenZPointToPoint, DisabledByDefaultNonPlanarPointsContributeNothing) {
    GenZScene scene;
    EXPECT_FALSE(scene.cfg.genz_point_to_point);   // Config 的缺省值
    const SharedState d = scene.run(false);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall);
    EXPECT_GT(d.H(3, 3), 0.0);
    // 法向来自邻域协方差的特征分解, 不保证逐位是 (±1, 0, 0): 按相对量判"没有信息"
    EXPECT_NEAR(d.H(4, 4), 0.0, 1e-9 * d.H(3, 3));
    EXPECT_NEAR(d.H(5, 5), 0.0, 1e-9 * d.H(3, 3));
    EXPECT_NEAR(d.b(4), 0.0, 1e-9 * std::fabs(d.b(3)));
}

// "平面结构但离平面太远"的点 (s < 0.9): 默认与原始 FAST-LIO 一致, 丢点; 不然它 0.8 m 的残差会
// 把整面墙的解往 +x 带.
TEST(LidarGenZPointToPoint, FarFromPlanePointsAreDroppedWhenDisabled) {
    GenZScene scene;
    const SharedState d = scene.run(false, true);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall - scene.n_far);
    // 剩下的点全是 0.03 m 残差: 右端项与信息矩阵之比就是它 (离面点若混进来会明显偏大)
    EXPECT_NEAR(d.b(3) / d.H(3, 3), 0.03, 0.002);
}

// 打开后 (GenZ-ICP 原行为): 每个非平面点 3 行, 在 y 方向也加上信息, 右端项把它拉回原位.
// 离面太远的点同样降级成点到点 (3 行).
TEST(LidarGenZPointToPoint, EnabledAddsIsotropicRowsPerNonPlanarPoint) {
    GenZScene scene;
    const SharedState d = scene.run(true, true);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, (scene.n_wall - scene.n_far) + 3 * (scene.n_cluster + scene.n_far));
    EXPECT_GT(d.H(4, 4), 0.0);
    EXPECT_GT(d.b(4), 0.0);   // 残差 = 模型 - 量测 = +0.05 (y), 信息为正 -> 右端项为正
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
