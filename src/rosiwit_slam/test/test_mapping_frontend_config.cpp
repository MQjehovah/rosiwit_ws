// test/test_mapping_frontend_config.cpp
//
// 建图前端的配置键 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D4/D6):
//   mapping.odom_mode: none | fuse | factor  (gate 已删除 -> 报错并按 none)
//   mapping.frontend.wheel_* / scale_lidar_noise_by_residuals / genz_p2p_cov_scale
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "algorithms/fast_lio2/map_builder/commons.h"

namespace {

std::string writeTempYaml(const std::string& name, const std::string& content) {
    const std::string path = std::string("/tmp/") + name;
    std::ofstream f(path);
    f << content;
    return path;
}

const char* kWheelYaml = R"(
mapping:
  odom_mode: fuse
  frontend:
    wheel_speed_sigma: 0.08
    wheel_zero_sigma: 0.02
    wheel_min_span: 0.12
    wheel_max_span: 0.3
    wheel_stop_span: 0.4
    wheel_min_speed: 0.08
    scale_lidar_noise_by_residuals: false
    genz_p2p_cov_scale: 0.2
)";

}  // namespace

TEST(MappingFrontendConfig, ReadsOdomModeAndWheelKeys) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_wheel.yaml", kWheelYaml), cfg));
    EXPECT_EQ(cfg.odom_mode, "fuse");
    EXPECT_TRUE(cfg.odom_fuse);
    EXPECT_DOUBLE_EQ(cfg.wheel_speed_sigma, 0.08);
    EXPECT_DOUBLE_EQ(cfg.wheel_zero_sigma, 0.02);
    EXPECT_DOUBLE_EQ(cfg.wheel_min_span, 0.12);
    EXPECT_DOUBLE_EQ(cfg.wheel_max_span, 0.3);
    EXPECT_DOUBLE_EQ(cfg.wheel_stop_span, 0.4);
    EXPECT_DOUBLE_EQ(cfg.wheel_min_speed, 0.08);
    EXPECT_FALSE(cfg.scale_lidar_noise_by_residuals);
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.2);
}

// 配置里没写: 轮速融合关 (手持建图仪这类没有 /odom 的设备), 激光噪声定标开, 窗口取设计值,
// λ_po 取 GenZ-LIO 的默认值 (GenZ 路径下非平面点的点到点残差没有开关, 见 test_lidar_genz_p2p).
TEST(MappingFrontendConfig, DefaultsWhenAbsent) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_empty.yaml", "global:\n  input:\n    lidar_min_range: 0.5\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_FALSE(cfg.odom_fuse);
    EXPECT_DOUBLE_EQ(cfg.wheel_speed_sigma, 0.05);
    EXPECT_DOUBLE_EQ(cfg.wheel_zero_sigma, 0.03);
    EXPECT_DOUBLE_EQ(cfg.wheel_min_span, 0.1);
    EXPECT_DOUBLE_EQ(cfg.wheel_max_span, 0.2);
    EXPECT_DOUBLE_EQ(cfg.wheel_stop_span, 0.25);
    EXPECT_DOUBLE_EQ(cfg.wheel_min_speed, 0.05);
    EXPECT_TRUE(cfg.scale_lidar_noise_by_residuals);
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.05);
}

TEST(MappingFrontendConfig, RemovedGateModeFallsBackToNone) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_gate.yaml", "mapping:\n  odom_mode: gate\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_FALSE(cfg.odom_fuse);
}

TEST(MappingFrontendConfig, UnknownModeFallsBackToNone) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_typo.yaml", "mapping:\n  odom_mode: fused\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_FALSE(cfg.odom_fuse);
}

// 配置里没写 odom_mode (旧配置 / 没有轮速的设备) 是合法的: 静默按 none, 不报错.
TEST(MappingFrontendConfig, AbsentOdomModeIsSilentlyNone) {
    Config cfg;
    testing::internal::CaptureStderr();
    const bool ok = parseFastLio2Config(writeTempYaml("fl2_absent.yaml", "mapping:\n  frontend:\n    lidar_min_range: 0.5\n"), cfg);
    const std::string err = testing::internal::GetCapturedStderr();
    ASSERT_TRUE(ok);
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_EQ(err.find("odom_mode"), std::string::npos) << err;
}

// 写错的取值要报出来 (现场配置改错时能从日志看到).
TEST(MappingFrontendConfig, UnknownModeIsReported) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_typo2.yaml", "mapping:\n  odom_mode: fused\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("fused"), std::string::npos) << err;
}

// factor = 只给后端加因子, 前端不用轮速.
TEST(MappingFrontendConfig, FactorModeDoesNotFuseInFrontend) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_factor.yaml", "mapping:\n  odom_mode: factor\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "factor");
    EXPECT_FALSE(cfg.odom_fuse);
}

// 旧配置位置 (global.input.odom_mode) 仍兼容.
TEST(MappingFrontendConfig, LegacyLocationStillRead) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_legacy.yaml", "global:\n  input:\n    odom_mode: fuse\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "fuse");
    EXPECT_TRUE(cfg.odom_fuse);
}

// 已删除的键留在配置文件里不报错 (现场配置里可能还有). genz_point_to_point 被忽略后的行为见
// test_lidar_genz_p2p 的 StalePointToPointKeyIsIgnored.
TEST(MappingFrontendConfig, RemovedKeysAreIgnored) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_oldkeys.yaml", R"(
mapping:
  frontend:
    odom_sigma_pos: 0.02
    odom_velocity_sigma: 0.15
    odom_speed_sigma: 0.1
    zupt_sigma: 0.03
    genz_point_to_point: false
)"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.05);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
