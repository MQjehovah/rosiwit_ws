#include <gtest/gtest.h>

#include "slam_core/grid_merge.h"

using namespace rosiwit_slam;

namespace {
GridInfo makeGrid(int w, int h, double res, double ox, double oy,
                  std::initializer_list<int8_t> cells) {
    GridInfo g;
    g.width = w;
    g.height = h;
    g.resolution = res;
    g.origin_x = ox;
    g.origin_y = oy;
    g.data.assign(cells.begin(), cells.end());
    return g;
}
}  // namespace

// 同分辨率同原点: 旧图只填新图的 unknown 格, 已有结论不动。
TEST(GridMerge, FillsOnlyUnknownCells) {
    // 新图: [0(free), -1(unknown), 100(occ)]
    auto cur = makeGrid(3, 1, 0.05, 0.0, 0.0, {0, -1, 100});
    // 旧图: [100, 0, 0]  -> 第 0 格不覆盖, 第 1 格补成 free, 第 2 格不覆盖
    const auto prior = makeGrid(3, 1, 0.05, 0.0, 0.0, {100, 0, 0});
    const size_t n = overlayGrid(cur, prior);
    EXPECT_EQ(n, 1u);
    EXPECT_EQ(cur.data[0], 0);
    EXPECT_EQ(cur.data[1], 0);
    EXPECT_EQ(cur.data[2], 100);
}

// 原点偏移: 旧图整体在新图右侧 2 格。
TEST(GridMerge, HonorsOriginOffset) {
    // 新图 x 覆盖 [0, 0.4): 4 格全 unknown
    auto cur = makeGrid(4, 1, 0.1, 0.0, 0.0, {-1, -1, -1, -1});
    // 旧图 x 覆盖 [0.2, 0.4): 2 格 occupied
    const auto prior = makeGrid(2, 1, 0.1, 0.2, 0.0, {100, 100});
    EXPECT_EQ(overlayGrid(cur, prior), 2u);
    EXPECT_EQ(cur.data[0], -1);   // 0.0~0.1 旧图没有
    EXPECT_EQ(cur.data[1], -1);   // 0.1~0.2 旧图没有
    EXPECT_EQ(cur.data[2], 100);  // 0.2~0.3 旧图 occupied
    EXPECT_EQ(cur.data[3], 100);  // 0.3~0.4 旧图 occupied
}

// 分辨率不同: 旧图 0.1m 格落到新图 0.05m 格上。
TEST(GridMerge, DifferentResolution) {
    auto cur = makeGrid(4, 1, 0.05, 0.0, 0.0, {-1, -1, -1, -1});
    const auto prior = makeGrid(1, 1, 0.2, 0.0, 0.0, {100});   // [0, 0.2) occupied
    EXPECT_EQ(overlayGrid(cur, prior), 4u);
    for (auto v : cur.data) EXPECT_EQ(v, 100);
}

// 完全不重叠: 一格都不填, 也不越界写。
TEST(GridMerge, OutsideNoop) {
    auto cur = makeGrid(2, 2, 0.1, 0.0, 0.0, {-1, -1, -1, -1});
    const auto prior = makeGrid(2, 2, 0.1, 10.0, 10.0, {100, 100, 100, 100});
    EXPECT_EQ(overlayGrid(cur, prior), 0u);
    for (auto v : cur.data) EXPECT_EQ(v, -1);
}

// 空栅格 / 非法分辨率: 安全返回 0。
TEST(GridMerge, Degenerate) {
    auto cur = makeGrid(1, 1, 0.05, 0.0, 0.0, {-1});
    GridInfo empty;
    EXPECT_EQ(overlayGrid(cur, empty), 0u);
    GridInfo bad = makeGrid(1, 1, 0.0, 0.0, 0.0, {100});
    EXPECT_EQ(overlayGrid(cur, bad), 0u);
    GridInfo bad_cur;
    EXPECT_EQ(overlayGrid(bad_cur, makeGrid(1, 1, 0.05, 0.0, 0.0, {100})), 0u);
}

// unionGrid: 会话图画布小, 旧图画布大 -> 画布扩到并集, 旧图内容全部保留。
TEST(GridMerge, UnionExpandsCanvas) {
    // 会话图: x∈[1.0,1.2) y∈[1.0,1.1), 2x1 @0.1, 一格 occupied
    auto cur = makeGrid(2, 1, 0.1, 1.0, 1.0, {-1, 100});
    // 旧图: x∈[0,1.2) y∈[0,1.1), 12x11 @0.1 全 free + 最右列 occupied
    GridInfo prior;
    prior.width = 12;
    prior.height = 11;
    prior.resolution = 0.1;
    prior.origin_x = 0.0;
    prior.origin_y = 0.0;
    prior.data.assign(12 * 11, 0);
    for (int y = 0; y < 11; ++y) prior.data[y * 12 + 11] = 100;

    const size_t copied = unionGrid(cur, prior);
    EXPECT_GT(copied, 0u);
    // 并集画布: x∈[0,1.2) y∈[0,1.1) -> 12x11
    EXPECT_EQ(cur.width, 12);
    EXPECT_EQ(cur.height, 11);
    EXPECT_NEAR(cur.origin_x, 0.0, 1e-9);
    EXPECT_NEAR(cur.origin_y, 0.0, 1e-9);
    // 会话图原来那格 occupied 仍在 (x∈[1.1,1.2) y∈[1.0,1.1) -> col 11, row 10)
    EXPECT_EQ(cur.data[10 * 12 + 11], 100);
    // 旧图的 free 填充: (0.05, 0.05) -> row0 col0
    EXPECT_EQ(cur.data[0], 0);
    // 旧图未知、会话也没覆盖的格子仍是 unknown
    EXPECT_EQ(cur.data[5 * 12 + 5], 0);   // 旧图是 free -> 已补
}

// unionGrid: 画布已覆盖旧图时只做 overlay (尺寸不变)。
TEST(GridMerge, UnionNoGrowth) {
    auto cur = makeGrid(3, 1, 0.1, 0.0, 0.0, {-1, -1, -1});
    const auto prior = makeGrid(2, 1, 0.1, 0.0, 0.0, {100, 0});
    EXPECT_EQ(unionGrid(cur, prior), 2u);
    EXPECT_EQ(cur.width, 3);
    EXPECT_EQ(cur.height, 1);
    EXPECT_EQ(cur.data[0], 100);
    EXPECT_EQ(cur.data[1], 0);
    EXPECT_EQ(cur.data[2], -1);
}
