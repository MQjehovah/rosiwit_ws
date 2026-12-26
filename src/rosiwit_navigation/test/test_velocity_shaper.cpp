#include <gtest/gtest.h>

#include "rosiwit_navigation/nav_core/velocity_shaper.hpp"

namespace
{
using rosiwit_navigation::core::VelocityCommand;
using rosiwit_navigation::core::VelocityShaper;
using rosiwit_navigation::core::VelocityShaperConfig;

VelocityShaperConfig MakeConfig()
{
  VelocityShaperConfig cfg;
  cfg.max_v = 0.8;
  cfg.max_w = 1.5;
  cfg.max_acc_v = 0.5;
  cfg.max_acc_w = 1.0;
  cfg.deadband_v = 0.0;
  cfg.deadband_w = 0.0;
  return cfg;
}

}  // namespace

TEST(VelocityShaper, AccelLimitPerStep)
{
  VelocityShaper shaper;
  shaper.configure(MakeConfig());
  // 从 0 起步, 目标 0.8, dt=0.1, 加速度 0.5 -> 每步 0.05
  auto v = shaper.shape(VelocityCommand(0.8, 0.0, 0.0), 0.1);
  EXPECT_NEAR(v.linear_x, 0.05, 1e-9);
  v = shaper.shape(VelocityCommand(0.8, 0.0, 0.0), 0.1);
  EXPECT_NEAR(v.linear_x, 0.10, 1e-9);
}

TEST(VelocityShaper, DtIndependent)
{
  VelocityShaper a;
  VelocityShaper b;
  a.configure(MakeConfig());
  b.configure(MakeConfig());
  // 两次 0.05 与一次 0.1 应该等价
  a.shape(VelocityCommand(0.8, 0.0, 0.0), 0.05);
  const auto va = a.shape(VelocityCommand(0.8, 0.0, 0.0), 0.05);
  const auto vb = b.shape(VelocityCommand(0.8, 0.0, 0.0), 0.1);
  EXPECT_NEAR(va.linear_x, vb.linear_x, 1e-9);
}

TEST(VelocityShaper, AbsoluteClamp)
{
  VelocityShaper shaper;
  auto cfg = MakeConfig();
  cfg.max_acc_v = 100.0;   // 不限制加速度, 只看绝对上限
  cfg.max_acc_w = 100.0;
  shaper.configure(cfg);
  const auto v = shaper.shape(VelocityCommand(5.0, 0.0, -5.0), 0.1);
  EXPECT_DOUBLE_EQ(v.linear_x, cfg.max_v);
  EXPECT_DOUBLE_EQ(v.angular_z, -cfg.max_w);
}

TEST(VelocityShaper, DeadbandZeroesSmallCommands)
{
  VelocityShaper shaper;
  auto cfg = MakeConfig();
  cfg.max_acc_v = 100.0;
  cfg.deadband_v = 0.05;
  cfg.deadband_w = 0.05;
  shaper.configure(cfg);
  const auto v = shaper.shape(VelocityCommand(0.02, 0.0, 0.03), 0.1);
  EXPECT_DOUBLE_EQ(v.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(v.angular_z, 0.0);
}

TEST(VelocityShaper, RampDownToZeroIsSmooth)
{
  VelocityShaper shaper;
  auto cfg = MakeConfig();
  cfg.max_acc_v = 0.5;
  shaper.configure(cfg);
  shaper.shape(VelocityCommand(0.25, 0.0, 0.0), 0.5);   // 直接到 0.25
  const auto v = shaper.shape(VelocityCommand(0.0, 0.0, 0.0), 0.1);
  EXPECT_NEAR(v.linear_x, 0.20, 1e-9);                  // 只降 0.05
  EXPECT_GT(v.linear_x, 0.0);
}


TEST(VelocityShaper, JerkJumpsUsePredictiveRampWithoutOvershoot)
{
  VelocityShaperConfig cfg;
  cfg.max_v = 0.8;
  cfg.max_w = 1.5;
  cfg.max_acc_v = 0.8;
  cfg.max_acc_w = 1.0;
  cfg.max_jerk_v = 4.0;
  cfg.max_jerk_w = 4.0;
  VelocityShaper shaper;
  shaper.configure(cfg);
  std::vector<double> seq;
  for (int i = 0; i < 6; ++i) {
    seq.push_back(shaper.shape(VelocityCommand(0.12, 0.0, 0.0), 0.1).linear_x);
  }
  const std::vector<double> expected{0.04, 0.10, 0.12, 0.12, 0.12, 0.12};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(seq[i], expected[i], 1e-9) << "step=" << i;
  }
  // Symmetric negative target.
  VelocityShaper neg;
  neg.configure(cfg);
  const auto n1 = neg.shape(VelocityCommand(-0.12, 0.0, 0.0), 0.1).linear_x;
  EXPECT_NEAR(n1, -0.04, 1e-9);
}

TEST(VelocityShaper, JerkReversalNeverOvershootsZeroAcceleration)
{
  VelocityShaperConfig cfg;
  cfg.max_v = 1.0;
  cfg.max_w = 1.0;
  cfg.max_acc_v = 0.8;
  cfg.max_jerk_v = 4.0;
  VelocityShaper shaper;
  shaper.configure(cfg);
  for (int i = 0; i < 8; ++i) {
    shaper.shape(VelocityCommand(0.5, 0.0, 0.0), 0.1);
  }
  double prev = shaper.last().linear_x;
  // Sudden reverse target must brake within configured limits and never
  // retain a lingering acceleration that later pushes past the target.
  for (int i = 0; i < 40; ++i) {
    const double v = shaper.shape(VelocityCommand(-0.2, 0.0, 0.0), 0.1).linear_x;
    EXPECT_LE(v, 0.5 + 1e-9);
    EXPECT_LE(std::fabs(v - prev), 0.08 + 1e-9);
    prev = v;
  }
  EXPECT_NEAR(prev, -0.2, 0.02);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
