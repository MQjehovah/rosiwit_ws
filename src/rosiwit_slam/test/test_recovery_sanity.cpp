// test/test_recovery_sanity.cpp
//
// 有界恢复候选的合理性检查 (2026-12-03)。
// 实机 13:16: 网格恢复挑中一个"机器人站在货架内部"的解 (fitness 很高, 因为
// 正好是货架自己的点)。isSolid 用候选周围 3×3 的占用格数识别这种解; score 让
// fitness 相近时离预测位姿近的候选胜出。
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/recovery_sanity.h"

using namespace rosiwit_slam;

namespace {

// 以 (0,0) 为中心、cell=0.2 的 1 m 半径栅格。
RecoverySanity makeGrid(double cell = 0.2, int solid_cells = 6, double near = 0.03) {
    RecoverySanity s;
    RecoverySanityConfig c;
    c.solid_cells = solid_cells;
    c.near_weight = near;
    s.configure(c);
    s.resize(11, 11, -1.0, -1.0, cell);   // 覆盖 [-1, 1.2)
    return s;
}

void fillCells(RecoverySanity& s, double cx, double cy, int n, double cell = 0.2) {
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            // 落在格中心, 一个点占一个格
            s.addPoint(cx + (i + 0.5) * cell, cy + (j + 0.5) * cell);
        }
    }
}

}  // namespace

// 货架内部: 3×3 格全满 -> 实心; 通道里 (没点) -> 不实心。
TEST(RecoverySanity, SolidBlockIsRejectedOpenSpaceIsNot) {
    RecoverySanity s = makeGrid();
    fillCells(s, -0.4, -0.4, 3);   // 覆盖 (-0.4..0.0)^2 的 3×3 格
    EXPECT_TRUE(s.isSolid(-0.2, -0.2));
    EXPECT_FALSE(s.isSolid(0.7, 0.7));  // 通道
}

// 贴墙: 只有一排格子 -> 2~3 格, 不到 solid_cells, 不能误伤正常位姿。
TEST(RecoverySanity, WallIsNotSolid) {
    RecoverySanity s = makeGrid();
    for (int i = 0; i < 5; ++i) s.addPoint(-0.4 + i * 0.2, 0.2);   // 一排 (y=0.2)
    EXPECT_FALSE(s.isSolid(0.0, 0.2));
    EXPECT_FALSE(s.isSolid(0.1, 0.1));
}

// 阈值可配; 关闭后不再剔除。
TEST(RecoverySanity, ConfigurableAndDisableable) {
    RecoverySanity strict = makeGrid(0.2, 9, 0.03);
    fillCells(strict, -0.2, -0.2, 3);
    EXPECT_TRUE(strict.isSolid(0.0, 0.0));

    RecoverySanity off = makeGrid(0.2, 0, 0.03);
    fillCells(off, -0.2, -0.2, 3);
    EXPECT_FALSE(off.isSolid(0.0, 0.0));
}

// 栅格外不判实心 (搜索半径外没建格; 由 fitness/其它门控负责)。
TEST(RecoverySanity, OutsideGridIsNotSolid) {
    RecoverySanity s = makeGrid();
    EXPECT_FALSE(s.isSolid(10.0, 10.0));
    EXPECT_FALSE(s.isSolid(std::nan(""), 0.0));
}

// fitness 相近时优先离预测近: 0.9@5m 与 0.89@0.5m (半径 6) -> 近的赢。
// 不加权重时仍然是 fitness 高的赢 (旧行为)。
TEST(RecoverySanity, NearCandidateWinsWhenFitnessIsClose) {
    RecoverySanity s = makeGrid(0.2, 6, 0.03);
    const double far = s.score(0.90, 5.0, 6.0);
    const double near = s.score(0.89, 0.5, 6.0);
    EXPECT_GT(near, far);

    RecoverySanity plain = makeGrid(0.2, 6, 0.0);   // 0 = 只看 fitness
    EXPECT_GT(plain.score(0.90, 5.0, 6.0), plain.score(0.89, 0.5, 6.0));
}

// 远处的大优势仍然应该赢 (近距只是 tie-break, 不压倒真实重合度差异)。
TEST(RecoverySanity, NearBonusDoesNotOverwhelmRealFitnessGap) {
    RecoverySanity s = makeGrid();
    EXPECT_LT(s.score(0.70, 0.5, 6.0), s.score(0.90, 6.0, 6.0));
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
