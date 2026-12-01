#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "algorithms/localization/landmark/longitudinal_signature.h"

using namespace rosiwit_slam;

namespace {
LongitudinalSignatureConfig testCfg() {
    LongitudinalSignatureConfig c;
    c.bin_m = 0.1;
    c.window_m = 8.0;
    c.use_intensity = true;
    c.intensity_weight = 0.4;
    c.search_radius_m = 2.0;
    c.min_score = 0.3;
    c.min_margin = 0.08;
    c.min_overlap = 0.2;
    return c;
}

// 沿 x 的若干"结构簇" (门框/立柱/反光板), 带不同反射率。
struct Scene {
    std::vector<Eigen::Vector3d> pts;
    std::vector<float> intensity;
};

Scene makeScene(double shift_x) {
    Scene s;
    const double centers[] = {-4.0, -1.5, 0.0, 1.5, 4.0};
    const float inten[] = {120.0f, 20.0f, 90.0f, 15.0f, 110.0f};
    for (int c = 0; c < 5; ++c) {
        for (int i = 0; i < 30; ++i) {
            const double j = 0.005 * i;
            s.pts.emplace_back(centers[c] + shift_x + 0.12 * std::sin(1.3 * i),
                               0.4 * std::cos(0.7 * i + c),
                               0.3 + j);
            s.intensity.push_back(inten[c]);
        }
    }
    return s;
}
}  // namespace

// 扫描整体偏移 -0.5m (当前位姿落后真值 0.5m): 修正量应为 +0.5。
TEST(LongitudinalSignature, RecoversPositiveOffset) {
    const auto cfg = testCfg();
    const auto map = makeScene(0.0);
    const auto scan = makeScene(-0.5);
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    const auto ms = buildLongitudinalSignature(map.pts, &map.intensity, axis, 0.0, cfg);
    const auto ss = buildLongitudinalSignature(scan.pts, &scan.intensity, axis, 0.0, cfg);
    const auto m = correlateLongitudinal(ms, ss, cfg);
    ASSERT_TRUE(m.ok);
    EXPECT_NEAR(m.offset, 0.5, cfg.bin_m + 1e-9);
    EXPECT_GT(m.score, 0.5);
    EXPECT_GT(m.sigma, 0.0);
}

// 反向偏移 +0.7m: 修正量应为 -0.7。
TEST(LongitudinalSignature, RecoversNegativeOffset) {
    const auto cfg = testCfg();
    const auto map = makeScene(0.0);
    const auto scan = makeScene(0.7);
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    const auto ms = buildLongitudinalSignature(map.pts, &map.intensity, axis, 0.0, cfg);
    const auto ss = buildLongitudinalSignature(scan.pts, &scan.intensity, axis, 0.0, cfg);
    const auto m = correlateLongitudinal(ms, ss, cfg);
    ASSERT_TRUE(m.ok);
    EXPECT_NEAR(m.offset, -0.7, cfg.bin_m + 1e-9);
}

// 均匀/无结构: 不应给出峰。
TEST(LongitudinalSignature, UniformSceneHasNoPeak) {
    const auto cfg = testCfg();
    std::vector<Eigen::Vector3d> pts;
    for (int i = 0; i < 2000; ++i) {
        const double x = -8.0 + 16.0 * (i / 2000.0);
        pts.emplace_back(x, 0.1 * std::sin(3.0 * i), 0.2);
    }
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    const auto ms = buildLongitudinalSignature(pts, nullptr, axis, 0.0, cfg);
    const auto ss = buildLongitudinalSignature(pts, nullptr, axis, 0.0, cfg);
    const auto m = correlateLongitudinal(ms, ss, cfg);
    EXPECT_FALSE(m.ok);
}

// 空输入/窗口不一致: 明确失败。
TEST(LongitudinalSignature, InvalidInputsRejected) {
    const auto cfg = testCfg();
    LongitudinalSignature empty;
    const auto m = correlateLongitudinal(empty, empty, cfg);
    EXPECT_FALSE(m.ok);
}
