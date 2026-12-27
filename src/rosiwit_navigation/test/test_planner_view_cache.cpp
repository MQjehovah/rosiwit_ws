#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/planner_view_cache.hpp"

using namespace rosiwit_navigation::core;

TEST(PlannerViewCache, ExactDiskRestoresCostsAndIgnoresMotionAcrossFreeSpace)
{
  LayerConfig cfg;
  cfg.width = 7;
  cfg.height = 3;
  cfg.resolution = 0.5;
  cfg.map_origin_x = -2.0;
  cfg.map_origin_y = -1.0;
  std::vector<int8_t> base(21, kCostFree), view;
  base[0] = kCostLethal;
  base[1] = kCostUnknown;
  base[7] = 65;
  base[8] = kCostLethal;
  PlannerViewCache cache;
  cache.reset(cfg, base);
  ASSERT_TRUE(cache.refresh(true, 0, 0, .5, view));
  EXPECT_EQ(base, view);
  EXPECT_FALSE(cache.refresh(true, 1, 0, .5, view));
  ASSERT_TRUE(cache.refresh(true, -2, -1, .5, view));
  EXPECT_EQ(kCostFree, view[0]);
  EXPECT_EQ(kCostFree, view[7]);
  EXPECT_EQ(kCostUnknown, view[1]);
  EXPECT_EQ(kCostLethal, view[8]);
  EXPECT_FALSE(cache.refresh(true, -1.9, -.9, .5, view));
  ASSERT_TRUE(cache.refresh(false, 0, 0, .5, view));
  EXPECT_EQ(base, view);
  EXPECT_FALSE(cache.refresh(false, 0, 0, .5, view));
  base[17] = kCostLethal;
  cache.reset(cfg, base);
  ASSERT_TRUE(cache.refresh(false, 0, 0, .5, view));
  EXPECT_EQ(base, view);
}

TEST(PlannerViewCache, MatchesRebuildAtEveryStepIncludingClippedDisks)
{
  LayerConfig cfg;
  cfg.width = 37;
  cfg.height = 29;
  cfg.resolution = 1;
  std::vector<int8_t> base(37 * 29), actual, view;
  for (size_t i = 0; i < base.size(); ++i) {
    base[i] = i % 11 == 1 ? kCostUnknown : (i % 7 == 5 ? kCostLethal : kCostFree);
  }
  PlannerViewCache cache;
  cache.reset(cfg, base);
  for (int y = -3; y <= 31; y += 2) {
    for (int x = -3; x <= 39; ++x) {
      auto expected = base;
      for (int i = 0; i < 37 * 29; ++i) {
        int dx = i % 37 - x, dy = i / 37 - y;
        if (expected[i] > 0 && dx * dx + dy * dy <= 9) { expected[i] = kCostFree; }
      }
      const bool changed = cache.refresh(true, x, y, 3, view);
      EXPECT_EQ(expected != actual, changed);
      if (changed) { actual = view; }
      EXPECT_EQ(expected, actual);
    }
  }
}
