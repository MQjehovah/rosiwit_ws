#include <gtest/gtest.h>

#include <vector>

#include "algorithms/localization/dynamic/visibility_core.h"

using namespace rosiwit_slam;

TEST(VisibilityCore, VoxelKeyMatchesFloor) {
    const double voxel = 0.3;
    const Eigen::Vector3d a(0.31, 0.29, -0.01);
    const Eigen::Vector3d b(0.29, 0.31, 0.01);
    // 同一体素: floor(0.31/0.3)=1, floor(0.29/0.3)=0 ... a 与 b 不在同一格
    EXPECT_NE(dynamicVoxelKeyForPoint(a, voxel), dynamicVoxelKeyForPoint(b, voxel));
    // 轻度抖动仍落在同一格
    const Eigen::Vector3d a2(0.35, 0.29, -0.02);
    EXPECT_EQ(dynamicVoxelKeyForPoint(a, voxel), dynamicVoxelKeyForPoint(a2, voxel));
}

TEST(VisibilityCore, FiltersOnlyPointsInsideDynamicVoxels) {
    const double voxel = 0.3;
    std::unordered_set<int64_t> keys;
    keys.insert(dynamicVoxelKeyForPoint(Eigen::Vector3d(1.0, 2.0, 0.5), voxel));

    const std::vector<Eigen::Vector3d> pts = {
        Eigen::Vector3d(1.02, 2.03, 0.51),   // dynamic (inside)
        Eigen::Vector3d(5.0, 5.0, 0.5),      // static
        Eigen::Vector3d(1.0, 2.0, 5.0),      // same x/y, different z
    };
    EXPECT_TRUE(isDynamicWorldPoint(pts[0], voxel, keys));
    EXPECT_FALSE(isDynamicWorldPoint(pts[1], voxel, keys));
    EXPECT_FALSE(isDynamicWorldPoint(pts[2], voxel, keys));

    const auto keep = filterDynamicPoints(pts, voxel, keys);
    ASSERT_EQ(keep.size(), 2u);
    EXPECT_EQ(keep[0], 1);
    EXPECT_EQ(keep[1], 2);
}

TEST(VisibilityCore, EmptyEvidenceKeepsEverything) {
    const std::unordered_set<int64_t> keys;
    const std::vector<Eigen::Vector3d> pts = {
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 1, 1)};
    EXPECT_EQ(filterDynamicPoints(pts, 0.3, keys).size(), pts.size());
    EXPECT_FALSE(isDynamicWorldPoint(pts[0], 0.3, keys));
}
