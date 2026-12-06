// test/test_ieskf_noise_scaling.cpp
//
// 激光量测噪声按后验方差因子定标 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D2).
//
// IEKF 收敛后, 有效点的加权残差平方和 chi2 = sum w_i * lidar_cov_inv * r_i^2 是"配置的量测噪声是否
// 如实"的直接检验: 如实时 chi2/(rows - 6) ≈ 1. s2 = max(1, chi2/(rows-6)) > 1 时, 激光信息矩阵与
// 右端项按 1/s2 缩放后再解一次, 后验协方差用同一个缩放后的信息矩阵求逆. 只放大不缩小.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/lidar_processor.h"

namespace {

// 合成的"激光量测": 只观测位置的 x 分量, 信息量 info, 右端项按当前残差填; chi2/rows 由用例给定.
struct Synth {
    double info = 1e6;
    double z = 1.0;
    double chi2 = 0.0;
    int rows = 0;
};

void setSynthLoss(IESKF& kf, const Synth& s) {
    kf.setLossFunction([&s](State& x, SharedState& d) {
        d.valid = true;
        d.H.setZero();
        d.b.setZero();
        d.H(3, 3) = s.info;
        // 与点到面残差 pd2 同号约定: 残差 = 模型 - 量测 = x - z (update() 里 delta = -H^-1 b)
        const double r = x.t_wi.x() - s.z;
        d.b(3) = s.info * r;
        d.chi2 = s.chi2;              // 由用例给定, 与残差无关 (单独测缩放这一步)
        d.rows = s.rows;
    });
    // 线性量测: 一次迭代就是精确解
    kf.setStopFunction([](const V21D&) { return true; });
}

IESKF makeFilter() {
    IESKF kf;
    kf.P().setIdentity();
    kf.x().t_wi.setZero();
    kf.setMaxVel(0.0);   // 关闭单帧位移限幅 (与这里要测的协方差更新无关); 合成量测的修正量接近 1 m
    return kf;
}

}  // namespace

// chi2=1700, rows=100 -> s2 = 1700/94: 激光信息按 1/s2 缩放, 后验方差与状态都是缩放后的 MAP 解.
TEST(IeskfNoiseScaling, ScalesLidarInformationByPosteriorVarianceFactor) {
    IESKF kf = makeFilter();
    Synth s;
    s.chi2 = 1700.0;
    s.rows = 100;
    setSynthLoss(kf, s);
    kf.setScaleLidarNoiseByResiduals(true);
    kf.update();
    const double s2 = 1700.0 / 94.0;
    const double info = s.info / s2;
    EXPECT_NEAR(kf.P()(3, 3), 1.0 / (1.0 + info), 1e-12);
    EXPECT_NEAR(kf.x().t_wi.x(), info * s.z / (1.0 + info), 1e-9);
    // 没被观测的状态方差不变
    EXPECT_DOUBLE_EQ(kf.P()(4, 4), 1.0);
    EXPECT_DOUBLE_EQ(kf.P()(12, 12), 1.0);
}

// chi2/(rows-6) < 1: 不缩小 (配置的 lidar_cov_inv 仍是被认为的下限噪声), 结果与关闭时逐位相同.
TEST(IeskfNoiseScaling, NeverShrinksNoise) {
    IESKF a = makeFilter();
    IESKF b = makeFilter();
    Synth s;
    s.chi2 = 10.0;
    s.rows = 100;
    setSynthLoss(a, s);
    setSynthLoss(b, s);
    a.setScaleLidarNoiseByResiduals(true);
    b.setScaleLidarNoiseByResiduals(false);
    a.update();
    b.update();
    EXPECT_DOUBLE_EQ(a.P()(3, 3), b.P()(3, 3));
    EXPECT_DOUBLE_EQ(a.x().t_wi.x(), b.x().t_wi.x());
    EXPECT_EQ(a.P(), b.P());
}

// 残差方程数不足以估计方差 (rows <= 6): 不缩放.
TEST(IeskfNoiseScaling, TooFewRowsLeavesResultUnchanged) {
    IESKF a = makeFilter();
    IESKF b = makeFilter();
    Synth s;
    s.chi2 = 1700.0;
    s.rows = 6;
    setSynthLoss(a, s);
    setSynthLoss(b, s);
    a.setScaleLidarNoiseByResiduals(true);
    b.setScaleLidarNoiseByResiduals(false);
    a.update();
    b.update();
    EXPECT_EQ(a.P(), b.P());
    EXPECT_DOUBLE_EQ(a.x().t_wi.x(), b.x().t_wi.x());
}

// 关闭 (或默认) 时就是原公式: P = (P^-1 + J^T R^-1 J)^-1, 这里 = 1/(1+info).
TEST(IeskfNoiseScaling, DisabledIsExactLegacyResult) {
    IESKF kf = makeFilter();
    Synth s;
    s.chi2 = 1700.0;
    s.rows = 100;
    setSynthLoss(kf, s);
    kf.update();                                   // 默认关闭
    EXPECT_DOUBLE_EQ(kf.P()(3, 3), 1.0 / (1.0 + s.info));
    EXPECT_NEAR(kf.x().t_wi.x(), s.info * s.z / (1.0 + s.info), 1e-15);
}

// LidarProcessor 的点到面残差累积要报告 chi2/rows (原始 FAST-LIO 路径: 每个有效点 1 行,
// 权重 = robustWeight(pd2)). 地图是 x=5 的一面稠密墙, 扫描是同一面墙平移 0.03 m: 每点残差都是 0.03.
TEST(IeskfNoiseScaling, LidarLossReportsChi2AndRows) {
    Config cfg;
    cfg.scan_resolution = 0.0;          // 不抽稀, 点数可控
    cfg.enable_genz_weight = false;     // 原始 FAST-LIO 路径
    cfg.robust_kernel = "cauchy";
    cfg.robust_scale = 0.5;
    cfg.lidar_cov_inv = 5000.0;
    cfg.min_effective_points = 1;
    auto kf = std::make_shared<IESKF>();
    kf->P().setIdentity();
    LidarProcessor lp(cfg, kf);

    PointVec wall;
    for (int iy = 0; iy < 20; ++iy) {
        for (int iz = 0; iz < 20; ++iz) {
            PointType p;
            p.x = 5.0;
            p.y = iy * 0.05;
            p.z = iz * 0.05;
            wall.push_back(p);
        }
    }
    lp.initCloudMap(wall);
    CloudType::Ptr cloud(new CloudType);
    for (const PointType& p : wall) {
        PointType q = p;
        q.x += 0.03;
        cloud->push_back(q);
    }
    cloud->width = static_cast<uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;

    SharedState first;
    bool got = false;
    kf->setLossFunction([&](State& s, SharedState& d) {
        lp.updateLossFunc(s, d);
        if (!got) {         // 只看第一次求值 (状态还是单位位姿, 残差全是 0.03)
            first = d;
            got = true;
        }
    });
    SyncPackage pkg;
    pkg.cloud = cloud;
    pkg.cloud_start_time = 0.0;
    pkg.cloud_end_time = 0.1;
    lp.process(pkg);
    ASSERT_TRUE(got);
    EXPECT_EQ(first.rows, static_cast<int>(wall.size()));
    const double r = 0.03;
    EXPECT_NEAR(first.chi2, first.rows * cfg.lidar_cov_inv * lp.robustWeight(r) * r * r,
                1e-3 * first.rows);   // 点坐标与平面拟合是单精度, 残差不严格等于 0.03
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
