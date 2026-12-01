// test/test_realtime_grid_accumulator.cpp
// 2026-12-01: 增量 2D 栅格的正确性契约。
// 它替代的是"每个周期从整幅点云重推 grid", 所以必须钉住三件事:
//   1) 分辨率/原点/尺寸 = 点覆盖的格子范围 (不多不少)
//   2) 命中数没到 min_hits 的格子是软占据 (40), 到了是占据 (100), 没点的是未知 (-1)
//   3) setTransform 会把会话系的点搬到地图系 (拓展建图的 initial_pose 语义)
#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>

#include "algorithms/grid_map/realtime_grid_accumulator.h"

using namespace rosiwit_slam;

namespace {

CloudType::Ptr mkCloud(std::initializer_list<Eigen::Vector3d> pts)
{
    CloudType::Ptr c(new CloudType());
    for (const auto& p : pts) {
        PointType q;
        q.x = static_cast<float>(p.x());
        q.y = static_cast<float>(p.y());
        q.z = static_cast<float>(p.z());
        c->push_back(q);
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

RealtimeGridAccumulator::Config cfg(double res = 0.1, int hits = 2)
{
    RealtimeGridAccumulator::Config c;
    c.resolution = res;
    c.min_height = 0.1;
    c.max_height = 2.0;
    c.min_hits = hits;
    c.voxel = res;
    return c;
}

}  // namespace

TEST(RealtimeGridAccumulator, EmptyUntilFed)
{
    RealtimeGridAccumulator a;
    a.configure(cfg());
    GridInfo g;
    EXPECT_FALSE(a.build(g));
    EXPECT_TRUE(a.empty());
}

// \u5c3a\u5bf8/\u539f\u70b9 = \u70b9\u8986\u76d6\u7684\u683c\u5b50\u8303\u56f4: (0.15,0.05) 0.1m -> \u683c(1,0); (0.35,0.25) -> \u683c(3,2)
TEST(RealtimeGridAccumulator, GeometryMatchesCoveredCells)
{
    RealtimeGridAccumulator a;
    a.configure(cfg(0.1, 1));
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.15, 0.05, 0.5)}));
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.35, 0.25, 0.5)}));
    GridInfo g;
    ASSERT_TRUE(a.build(g));
    EXPECT_EQ(g.width, 3);      // x: 1..3
    EXPECT_EQ(g.height, 3);     // y: 0..2
    EXPECT_DOUBLE_EQ(g.resolution, 0.1);
    EXPECT_DOUBLE_EQ(g.origin_x, 0.1);
    EXPECT_DOUBLE_EQ(g.origin_y, 0.0);
    ASSERT_EQ(g.data.size(), 9u);
    EXPECT_EQ(g.data[0 * 3 + 0], 100);   // (1,0)
    EXPECT_EQ(g.data[2 * 3 + 2], 100);   // (3,2)
    EXPECT_EQ(g.data[1 * 3 + 1], -1);    // \u4e2d\u95f4\u6ca1\u70b9 -> \u672a\u77e5
}

// min_hits=2: \u7b2c\u4e00\u6b21\u89c1\u5230\u662f\u8f6f\u5360\u636e(40), \u7b2c\u4e8c\u6b21\u624d\u5347\u4e3a\u5360\u636e(100)
TEST(RealtimeGridAccumulator, HitsPromoteSoftToOccupied)
{
    RealtimeGridAccumulator a;
    a.configure(cfg(0.1, 2));
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.05, 0.05, 0.5)}));
    GridInfo g1;
    ASSERT_TRUE(a.build(g1));
    ASSERT_EQ(g1.data.size(), 1u);
    EXPECT_EQ(g1.data[0], 40) << "\u5355\u6b21\u89c2\u6d4b\u53ea\u80fd\u662f\u8f6f\u5360\u636e";

    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.05, 0.05, 0.5)}));
    GridInfo g2;
    ASSERT_TRUE(a.build(g2));
    EXPECT_EQ(g2.data[0], 100);
}

// \u9ad8\u5ea6\u5e26\u5916\u7684\u70b9\u4e0d\u8fdb\u6805\u683c (\u5730\u9762 / \u5929\u82b1\u677f)
TEST(RealtimeGridAccumulator, PointsOutsideHeightBandIgnored)
{
    RealtimeGridAccumulator a;
    a.configure(cfg(0.1, 1));
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.05, 0.05, 0.02)}));   // \u5730\u9762
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.15, 0.05, 3.00)}));   // \u5929\u82b1\u677f
    GridInfo g;
    EXPECT_FALSE(a.build(g)) << "\u9ad8\u5ea6\u5e26\u5916\u7684\u70b9\u4e0d\u5e94\u4ea7\u751f\u6805\u683c";
}

// setTransform = \u4f1a\u8bdd\u7cfb -> \u5730\u56fe\u7cfb (\u6269\u5c55\u5efa\u56fe init \u4f4d\u59ff)
TEST(RealtimeGridAccumulator, TransformMovesSessionPointsIntoMapFrame)
{
    RealtimeGridAccumulator a;
    a.configure(cfg(0.1, 1));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 1>(0, 3) = Eigen::Vector3f(10.0f, 0.0f, 0.0f);   // +10 m
    a.setTransform(T);
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.05, 0.05, 0.5)}));
    GridInfo g;
    ASSERT_TRUE(a.build(g));
    EXPECT_NEAR(g.origin_x, 10.0, 1e-6) << "\u5e94\u6309\u5730\u56fe\u7cfb\u51fa\u6805\u683c";
    ASSERT_EQ(g.data.size(), 1u);
    EXPECT_EQ(g.data[0], 100);
}

// reset \u5fc5\u987b\u6e05\u5e72\u51c0 (\u6362\u56fe\u540e\u4e0d\u80fd\u628a\u65e7\u56fe\u683c\u5b50\u5e26\u8fc7\u53bb)
TEST(RealtimeGridAccumulator, ResetClearsAll)
{
    RealtimeGridAccumulator a;
    a.configure(cfg(0.1, 1));
    a.addCloudPtr(mkCloud({Eigen::Vector3d(0.05, 0.05, 0.5)}));
    EXPECT_FALSE(a.empty());
    a.reset();
    EXPECT_TRUE(a.empty());
    GridInfo g;
    EXPECT_FALSE(a.build(g));
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
