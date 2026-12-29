#include <gtest/gtest.h>

#include "rosiwit_navigation/nav_core/localization_health.hpp"

namespace
{
using rosiwit_navigation::core::localizationSpeedScale;
using rosiwit_navigation::core::SlamMode;
using rosiwit_navigation::core::LocalizationHealth;
using rosiwit_navigation::core::evaluateLocalizationHealth;

// 生产改动会让这些测试失败的情形:
//   * 去掉 "mapping/unknown + matching<=0 -> 1.0" 守卫 -> MappingZeroMatchingIsNotDegraded 失败
//   * 把 "localization + matching<=0" 也放行 -> LocalizationWithoutScoreDegrades 失败
//   * 把 fresh 判断写反 -> NoInfoMeansFullSpeed 失败
//   * 边界 < / <= 写错 -> AtThresholdIsHealthy 失败
TEST(LocalizationHealth, NoInfoMeansFullSpeed)
{
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(false, 0.10, 0.65, 0.5, SlamMode::Localization), 1.0);
}

TEST(LocalizationHealth, MappingZeroMatchingIsNotDegraded)
{
  // 建图模式没有定位分, 不是退化 (2026-11-01: 这里误判导致整条导航被乘 0.5)
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(true, 0.0, 0.65, 0.5, SlamMode::Mapping), 1.0);
  // 没有 slam_state (老部署 / 未接入) 也按"没有匹配语义"处理
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(true, 0.0, 0.65, 0.5, SlamMode::Unknown), 1.0);
}

TEST(LocalizationHealth, LocalizationWithoutScoreDegrades)
{
  // 定位模式下 matching 还是 0 (刚启动/重定位) -> 位姿没有匹配依据, 必须降速
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(true, 0.0, 0.65, 0.5, SlamMode::Localization), 0.5);
}

TEST(LocalizationHealth, LowMatchingDegrades)
{
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(true, 0.40, 0.65, 0.5, SlamMode::Localization), 0.5);
}

TEST(LocalizationHealth, AtThresholdIsHealthy)
{
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(true, 0.65, 0.65, 0.5, SlamMode::Localization), 1.0);
}

TEST(LocalizationHealth, GoodMatchingFullSpeed)
{
  // 实车当前状态: matching_degree ≈ 0.97
  EXPECT_DOUBLE_EQ(
    localizationSpeedScale(true, 0.97, 0.65, 0.5, SlamMode::Localization), 1.0);
}


TEST(LocalizationHealth, StateGateFourModes)
{
  EXPECT_EQ(evaluateLocalizationHealth(false, false, 1, SlamMode::Localization,
    0.0, 0.65, false, true), LocalizationHealth::HOLD);
  EXPECT_EQ(evaluateLocalizationHealth(true, false, 0, SlamMode::Localization,
    0.9, 0.65, false, true), LocalizationHealth::HOLD);
  EXPECT_EQ(evaluateLocalizationHealth(true, true, 2, SlamMode::Localization,
    0.0, 0.65, false, true), LocalizationHealth::LOST);
  EXPECT_EQ(evaluateLocalizationHealth(true, true, 1, SlamMode::Localization,
    0.9, 0.65, false, true), LocalizationHealth::HOLD);
  EXPECT_EQ(evaluateLocalizationHealth(true, true, 0, SlamMode::Localization,
    0.4, 0.65, false, true), LocalizationHealth::LIMITED);
  EXPECT_EQ(evaluateLocalizationHealth(true, true, 0, SlamMode::Localization,
    0.9, 0.65, false, true), LocalizationHealth::READY);
  EXPECT_EQ(evaluateLocalizationHealth(true, true, 0, SlamMode::Localization,
    0.9, 0.65, true, true), LocalizationHealth::HOLD);
  EXPECT_EQ(evaluateLocalizationHealth(false, false, 1, SlamMode::Localization,
    0.0, 0.65, false, false), LocalizationHealth::READY);
}

TEST(LocalizationHealth, PolicyCannotOverrideStaleSourceJumpOrFailure)
{
  for (int policy : {1,2}) {
    for (auto mode : {SlamMode::Mapping, SlamMode::Localization}) {
      EXPECT_EQ(evaluateLocalizationHealth(true,false,1,mode,0,.65,false,true,policy,policy),
                LocalizationHealth::HOLD);
      EXPECT_EQ(evaluateLocalizationHealth(true,true,1,mode,0,.65,true,true,policy,policy),
                LocalizationHealth::HOLD);
    }
    EXPECT_EQ(evaluateLocalizationHealth(true,true,1,SlamMode::Error,0,.65,false,true,policy,policy),
              LocalizationHealth::LOST);
  }
  EXPECT_EQ(evaluateLocalizationHealth(true,true,1,SlamMode::Localization,.94,.65,false,true,1,2),
            LocalizationHealth::LIMITED);
  EXPECT_EQ(evaluateLocalizationHealth(true,true,1,SlamMode::Localization,0,.65,false,true,0,2),
            LocalizationHealth::HOLD);
  EXPECT_EQ(evaluateLocalizationHealth(true,true,1,SlamMode::Mapping,0,.65,false,true,0,0),
            LocalizationHealth::READY);
}

TEST(LocalizationHealth, IndependentMotionRisk)
{
  rosiwit_navigation::core::MotionRisk r;
  EXPECT_EQ(r.health(4,.5,.5), LocalizationHealth::HOLD);
  r.stamp = 4;
  r.blocked = false;
  EXPECT_EQ(r.health(4.2,.5,.5), LocalizationHealth::READY);
  EXPECT_EQ(r.health(4.6,.5,.5), LocalizationHealth::HOLD);
  EXPECT_EQ(r.health(3.9,.5,.5), LocalizationHealth::HOLD);
  r.error_m = .15;
  EXPECT_EQ(r.health(4.1,.5,.5), LocalizationHealth::LIMITED);
  EXPECT_EQ(r.health(4.1,.5,.1), LocalizationHealth::HOLD);
  r.blocked = true;
  EXPECT_EQ(r.health(4.1,.5,.5), LocalizationHealth::HOLD);
}

}  // namespace

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
