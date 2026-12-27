#include <gtest/gtest.h>
#include "rosiwit_navigation/nav_core/obstacle_window.hpp"

using rosiwit_navigation::core::ObstacleWindow;

TEST(ObstacleWindow, MatchesFullMapMasksForClippedAndOffMapWindows)
{
  const int w = 25, h = 17, half = 4;
  std::vector<int8_t> map(w * h);
  for (int i = 0; i < w * h; ++i) {
    map[i] = i % 9 == 0 ? 100 : (i % 13 == 0 ? -1 : 99);
  }
  for (int cy : {-10, -1, 0, 9, 16, 30}) {
    for (int cx : {-7, 0, 11, 25, 38}) {
      for (int radius : {-1, 0, 1, 2}) {
        ObstacleWindow window(w, h, cx, cy, half);
        std::vector<uint8_t> scan(w * h);
        if (radius >= 0) {
          for (int x : {cx - half - 1, cx, cx + half + 1}) {
            window.markScan(x, cy, radius);
            for (int y = 0; y < h; ++y) {
              for (int i = 0; i < w; ++i) {
                if (std::abs(i - x) <= radius && std::abs(y - cy) <= radius) {
                  scan[y * w + i] = 1;
                }
              }
            }
          }
        }
        for (int y = -1; y <= h; ++y) {
          for (int x = -1; x <= w; ++x) {
            const bool expected = x >= 0 && x < w && y >= 0 && y < h &&
              std::abs(x - cx) <= half && std::abs(y - cy) <= half &&
              (map[y * w + x] >= 100 || scan[y * w + x]);
            EXPECT_EQ(expected, window.claim(x, y, map));
            EXPECT_FALSE(window.claim(x, y, map));
          }
        }
      }
    }
  }
}
