// test/test_lidar_genz_p2p.cpp
//
// GenZ 加权下的点到点残差 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D6).
//
// 分类来自 GenZ-ICP (Lee, Lim, Han, RA-L 2025, III-B): 邻域协方差的平面度不够 -> 非平面 -> 点到点;
// 邻居数不足 -> 非平面 -> 点到点 (不是丢点). 残差的形式与权重来自作者自己的 LIO 版本
// GenZ-LIO (Lee et al., IEEE T-FR 2026, §V-D), 那才是"放进 iterated Kalman filter"的官方做法:
//   - 标量: 沿残差方向的范数 ‖R p + t − q‖ (1 行), 不是 3 行向量; 重合点没有方向, 不出残差;
//   - 协方差 R_po = λ_po (R_norm + R_disc) (式 (30)): R_norm = 扫描点与地图点两个测距噪声沿残差方向的
//     投影 (式 (26)), R_disc = 访问区域面积 / 参与评估的点数 (式 (29)), 即地图上每个点占的面积
//     ≈ 邻居间距². GenZ-LIO 7-E-2: 没有它, 个别点到点残差会拿到过大的逆协方差权重而主导状态更新.
// 此前仓库里的移植把点到点做成 3 行、与点到面同样的噪声, 比官方 LIO 版重两个数量级 —— 长走廊里 55~65%
// 的沿车头"信息"是它, 把速度一路往回拖到停滞 (2026-12-07 回放实测).
//
// 点到点是 GenZ 自适应切换的一半, 没有开关 (2026-12-07): GenZ 路径下非平面点始终走点到点.
// 要退回原始 FAST-LIO 的"丢点"语义用 enable_genz_weight=false.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>

#include "algorithms/fast_lio2/map_builder/commons.h"
#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/lidar_processor.h"

namespace {

struct GenZScene {
    Config cfg;
    std::shared_ptr<IESKF> kf;
    std::unique_ptr<LidarProcessor> lp;
    int n_wall = 0;
    int n_cluster = 0;
    int n_far = 10;        // with_far 时: 扫描里前 n_far 个墙点被挪到离平面 0.8 m 处
    static constexpr int kLone = 1;
    // 正八面体: 顶点到中心 0.3 m, 相邻顶点间距 sqrt(2)*0.3. 每个顶点的 5 近邻 = 自己 + 4 个相邻顶点
    // (对面的顶点更远, 墙点 > 1 m), 协方差特征值约 (0.0144, 0.036, 0.036), 平面度 0.29 > 阈值 0.1: 非平面点.
    // 原始 FAST-LIO 路径 (A·n = -1 最小二乘 + 逐点 0.1 m 容差) 拟合出的"平面"离其余 4 个顶点 0.3 m, 也丢掉它.
    static constexpr double kVertexSpacing = 0.4242640687119285;
    static constexpr double kLidarNoiseVar = 1.0 / 5000.0;

    // 第一次求值 (状态还是单位位姿) 时的法方程.
    //   genz           false = 原始 FAST-LIO 路径 (5 点共面拟合 + s>0.9, 非平面点丢)
    //   with_far       前 n_far 个墙点离面 0.8 m
    //   shift          散点簇 / 孤立点的整体错开量 (扫描点 = 地图点 + shift); 重合时不出点到点残差
    //   with_cluster / with_lone  地图里放不放散点簇 / 孤立点
    //   cov_scale      λ_po
    //   cfg_in         用解析出来的配置覆盖默认值 (场景必需的项仍由这里强制)
    SharedState run(bool genz, bool with_far = false, bool with_cluster = true,
                    Eigen::Vector3d shift = Eigen::Vector3d(0.0, 0.05, 0.0), bool with_lone = false,
                    double cov_scale = 0.05, const Config *cfg_in = nullptr) {
        cfg = cfg_in ? *cfg_in : Config();
        cfg.scan_resolution = 0.0;
        cfg.enable_genz_weight = genz;
        cfg.genz_p2p_cov_scale = cov_scale;
        cfg.lidar_cov_inv = 5000.0;
        cfg.map_resolution = 0.3;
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
        const double c[6][3] = {{0.30, 0, 0}, {-0.30, 0, 0}, {0, 0.30, 0}, {0, -0.30, 0}, {0, 0, 0.30}, {0, 0, -0.30}};
        if (with_cluster) {
            for (const auto& o : c) {
                PointType p;
                p.x = 5.2f + static_cast<float>(o[0]);
                p.y = 2.0f + static_cast<float>(o[1]);
                p.z = 1.0f + static_cast<float>(o[2]);
                p.intensity = 2.0f;   // 标记: 散点簇
                map_pts.push_back(p);
            }
            n_cluster = 6;
        } else {
            n_cluster = 0;
        }
        if (with_lone) {
            // 孤立点: 离墙 > 3.5 m, 离散点簇 > 1.8 m, 它的 5 近邻里只有它自己, 其余都超出近邻门限 (1 m)
            PointType p;
            p.x = 5.5f;
            p.y = 4.5f;
            p.z = 1.5f;
            p.intensity = 3.0f;   // 标记: 孤立点
            map_pts.push_back(p);
        }
        lp->initCloudMap(map_pts);

        CloudType::Ptr cloud(new CloudType);
        int wall_idx = 0;
        for (const PointType& p : map_pts) {
            PointType q = p;
            if (p.intensity > 2.5f) {
                q.y += static_cast<float>(shift.y());
            } else if (p.intensity > 1.5f) {
                q.x += static_cast<float>(shift.x());
                q.y += static_cast<float>(shift.y());
                q.z += static_cast<float>(shift.z());
            } else if (with_far && wall_idx < n_far) {
                q.x += 0.80f;                          // 离平面 0.8 m: s = 1 - 0.9*0.8/|p| < 0.9
                ++wall_idx;
            } else {
                q.x += 0.03f;                          // 墙: 沿法向错开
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

    // 与实现同一个 Geman-McClure 权重 (r=0 处为 1/k^2; 整体尺度与点到面一致)
    static double kernel(double residual) {
        const double k2 = 0.5 * 0.5;
        return k2 / ((k2 + residual * residual) * (k2 + residual * residual));
    }
    // GenZ 路径下一行点到面残差的信息量 (墙点沿法向错开 0.03 m)
    static double plane_row() { return 5000.0 * kernel(0.03); }
    // GenZ-LIO 式 (30): R_po = λ_po (2σ² + spacing²), 信息量 = geman(ρ²)/R_po
    static double p2p_row(double residual, double spacing, double cov_scale = 0.05) {
        const double r_po = cov_scale * (2.0 * kLidarNoiseVar + spacing * spacing);
        return kernel(residual) / r_po;
    }
};

}  // namespace

// GenZ 路径下非平面点始终走点到点, 没有开关: 散点簇沿 y 错开 0.05 m, 每个点 1 行 (不是 3 行),
// 只在 y 上有信息和右端项, z 上没有.
TEST(LidarGenZPointToPoint, NonPlanarPointsAlwaysConstrainAlongTheResidual) {
    GenZScene scene;
    const SharedState d = scene.run(true);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall + scene.n_cluster);
    EXPECT_GT(d.H(4, 4), 0.0);
    EXPECT_GT(d.b(4), 0.0);   // 残差 = 模型 - 量测 = +0.05 (y) -> 把它拉回原位
    EXPECT_NEAR(d.H(5, 5), 0.0, 1e-9 * d.H(3, 3));
    Config cfg;
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.05);   // λ_po: GenZ-LIO 表 8 的最优值
}

// 原始 FAST-LIO 路径 (enable_genz_weight=false): 非平面点不进法方程. 只有墙的 400 个点到面残差;
// 墙的法向是 x, 平移 y/z 方向没有任何信息.
TEST(LidarGenZPointToPoint, FastLioPathDropsNonPlanarPoints) {
    GenZScene scene;
    const SharedState d = scene.run(false);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall);
    EXPECT_GT(d.H(3, 3), 0.0);
    EXPECT_NEAR(d.H(4, 4), 0.0, 1e-9 * d.H(3, 3));
    EXPECT_NEAR(d.H(5, 5), 0.0, 1e-9 * d.H(3, 3));
    EXPECT_NEAR(d.b(4), 0.0, 1e-9 * std::fabs(d.b(3)));
}

// "平面结构但离平面太远"的点 (s < 0.9, FAST-LIO 原始的选点门限): 原始路径丢点 (不然它 0.8 m 的残差
// 会把整面墙的解往 +x 带), 剩下的点全是 0.03 m 残差: 右端项与信息矩阵之比就是它.
TEST(LidarGenZPointToPoint, FastLioPathDropsPointsFarFromPlane) {
    GenZScene scene;
    const SharedState d = scene.run(false, true);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall - scene.n_far);
    EXPECT_NEAR(d.b(3) / d.H(3, 3), 0.03, 0.002);
}

// GenZ 路径下同一批离面 0.8 m 的点按非平面处理, 走点到点 (残差方向 = 墙法向 x): 400 行都在,
// 信息量 = 390 行点到面 + 10 行点到点, 每行点到点按式 (30) 定权 (墙网格间距 0.05 m).
TEST(LidarGenZPointToPoint, PointsFarFromPlaneFallBackToPointToPoint) {
    GenZScene scene;
    const SharedState d = scene.run(true, true, false);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall);
    const double expected = (scene.n_wall - scene.n_far) * GenZScene::plane_row() +
                            scene.n_far * GenZScene::p2p_row(0.80, 0.05);
    EXPECT_NEAR(d.H(3, 3), expected, 0.02 * expected);
    EXPECT_GT(d.b(3), (scene.n_wall - scene.n_far) * GenZScene::plane_row() * 0.03);   // 10 行 +0.8 m
}

// 重合点没有残差方向: 不出点到点残差 (GenZ-LIO §V-D: ‖z_po‖ < ε 时去掉这一行).
TEST(LidarGenZPointToPoint, CoincidentPointsGiveNoPointToPointResidual) {
    GenZScene scene;
    const SharedState d = scene.run(true, false, true, Eigen::Vector3d::Zero());
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall);
    EXPECT_NEAR(d.H(4, 4), 0.0, 1e-9 * d.H(3, 3));
}

// 权重按 GenZ-LIO 式 (26)-(30): R_norm = 两个点的各向同性测距噪声 σ² 沿残差方向的投影 = 2σ²,
// R_disc = 地图邻居最短间距的平方 (正八面体: 相邻顶点 sqrt(2)*0.3).
// 散点簇整体错开 (0.05, 0.05, 0.05): 6 个点残差都是 ρ = 0.05√3, 方向 (1,1,1)/√3, 每个点在每个轴上
// 贡献 geman(ρ²)/R_po · 1/3. 它必须明显小于一行点到面残差的信息量.
TEST(LidarGenZPointToPoint, WeightFollowsGenZLioCovariance) {
    GenZScene scene;
    const SharedState wall = scene.run(true, false, false, Eigen::Vector3d::Zero());
    const Eigen::Vector3d shift(0.05, 0.05, 0.05);
    const SharedState d = scene.run(true, false, true, shift);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall + scene.n_cluster);

    const double per_row = GenZScene::p2p_row(shift.norm(), GenZScene::kVertexSpacing);
    const double expected = scene.n_cluster * per_row / 3.0;
    EXPECT_NEAR(d.H(3, 3) - wall.H(3, 3), expected, 0.02 * expected);
    EXPECT_NEAR(d.H(4, 4), expected, 0.02 * expected);
    EXPECT_NEAR(d.H(5, 5), expected, 0.02 * expected);
    EXPECT_LT(per_row, 0.5 * GenZScene::plane_row());
}

// 邻居不足 (5 近邻里只有它自己够近): GenZ-ICP III-B 判非平面, 走点到点而不是丢点. 没有邻居间距可用,
// 离散化尺度取地图体素尺寸 (0.3 m): R_po = λ_po (2σ² + 0.3²). λ_po 是可配的 (式 (30)).
TEST(LidarGenZPointToPoint, TooFewNeighboursFallBackToPointToPoint) {
    GenZScene scene;
    const SharedState wall = scene.run(true, false, false, Eigen::Vector3d::Zero());
    const SharedState d = scene.run(true, false, false, Eigen::Vector3d(0.0, 0.05, 0.0), true);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall + GenZScene::kLone);

    const double expected = GenZScene::p2p_row(0.05, scene.cfg.map_resolution);
    EXPECT_NEAR(d.H(4, 4), expected, 0.02 * expected);
    EXPECT_NEAR(d.H(3, 3), wall.H(3, 3), 1e-6 * wall.H(3, 3));

    // 原始 FAST-LIO 路径下同一个点被丢掉 (5 个近邻不全在 5 m² 内)
    GenZScene off;
    const SharedState e = off.run(false, false, false, Eigen::Vector3d(0.0, 0.05, 0.0), true);
    ASSERT_TRUE(e.valid);
    EXPECT_EQ(e.rows, off.n_wall);
    EXPECT_NEAR(e.H(4, 4), 0.0, 1e-9 * e.H(3, 3));
}

// 配置里残留的 genz_point_to_point 键 (2026-12-07 之前的开关, 现场配置里可能还有) 不起任何作用:
// GenZ 路径下非平面点照样走点到点.
TEST(LidarGenZPointToPoint, StalePointToPointKeyIsIgnored) {
    const std::string path = "/tmp/fl2_stale_p2p.yaml";
    {
        std::ofstream f(path);
        f << "mapping:\n"
             "  frontend:\n"
             "    enable_genz_weight: true\n"
             "    genz_point_to_point: false\n";
    }
    Config parsed;
    ASSERT_TRUE(parseFastLio2Config(path, parsed));
    std::remove(path.c_str());

    GenZScene scene;
    const SharedState d = scene.run(true, false, true, Eigen::Vector3d(0.0, 0.05, 0.0), false, 0.05, &parsed);
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.rows, scene.n_wall + scene.n_cluster);
    EXPECT_GT(d.H(4, 4), 0.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
