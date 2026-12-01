#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "algorithms/descriptor/triangle_descriptor.h"

using namespace rosiwit_slam;

namespace {
TriangleRelocConfig testCfg() {
    TriangleRelocConfig c;
    c.max_keypoints = 80;
    c.neighbors = 4;
    c.keypoint_voxel = 1.0;
    c.min_side = 0.3;
    c.max_side = 50.0;
    c.min_angle_deg = 5.0;
    c.max_triangles = 600;
    c.shape_bin = 0.02;
    c.vote_xy = 1.0;
    c.vote_yaw_deg = 5.0;
    c.min_votes = 3;
    c.max_matches = 20000;
    return c;
}

std::vector<Eigen::Vector3d> makePoints() {
    std::vector<Eigen::Vector3d> pts;
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            for (int k = 0; k < 3; ++k) {
                // 确定性抖动: 避免规则网格产生大量全等三角形 (投票会互相干扰)。
                const double jx = 0.13 * std::sin(1.3 * i + 2.1 * j + 0.7 * k);
                const double jy = 0.11 * std::cos(0.9 * i + 1.7 * j + 2.3 * k);
                const double jz = 0.09 * std::sin(2.7 * i + 0.5 * j + 1.9 * k);
                pts.emplace_back(i * 1.5 + 0.1 * k + jx,
                                 j * 1.7 - 0.2 * i + jy,
                                 k * 1.2 + 0.05 * i * j + jz);
            }
        }
    }
    return pts;
}
}  // namespace

// 刚体变换后的同一组点: 三角形形状不变, 匹配必须恢复出原来的平移+yaw。
TEST(TriangleDescriptor, RecoversRigidTransform) {
    const auto cfg = testCfg();
    const auto pts = makePoints();
    const auto map_desc = buildTriangleDescriptors(pts, cfg);
    ASSERT_GE(map_desc.size(), 10u);

    const double yaw = 30.0 * M_PI / 180.0;
    const Eigen::Matrix3d R = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d t(10.0, -4.0, 0.5);
    std::vector<Eigen::Vector3d> query_pts;
    query_pts.reserve(pts.size());
    for (const auto& p : pts) query_pts.push_back(R * p + t);

    const auto q_desc = buildTriangleDescriptors(query_pts, cfg);
    ASSERT_GE(q_desc.size(), 10u);
    const auto index = buildTriangleIndex(map_desc);
    const auto cands = matchTriangles(q_desc, map_desc, index, cfg);
    ASSERT_FALSE(cands.empty());
    EXPECT_GE(cands.front().votes, cfg.min_votes);

    // query_pts = R*map + t, 所以候选是 query -> map (逆变换)。
    const Eigen::Matrix3d Rt = R.transpose();
    const Eigen::Vector3d tt = -Rt * t;
    const auto& c = cands.front();
    const double ang = std::atan2(c.rot(1, 0), c.rot(0, 0));
    const double expected_ang = std::atan2(Rt(1, 0), Rt(0, 0));
    EXPECT_NEAR(ang, expected_ang, 1e-3);
    EXPECT_NEAR(c.trans.x(), tt.x(), 0.05);
    EXPECT_NEAR(c.trans.y(), tt.y(), 0.05);
    EXPECT_NEAR(c.trans.z(), tt.z(), 0.05);
}

// 三角形退化 (共线/太近) 必须被过滤, 不能产生描述子。
TEST(TriangleDescriptor, RejectsDegenerateTriangles) {
    auto cfg = testCfg();
    std::vector<Eigen::Vector3d> line = {
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(2, 0, 0),
        Eigen::Vector3d(3, 0, 0), Eigen::Vector3d(4, 0, 0)};
    EXPECT_TRUE(buildTriangleDescriptors(line, cfg).empty());
}

// 关键点体素去重 + 上限。
TEST(TriangleDescriptor, KeypointSelectionDeduplicatesAndCaps) {
    std::vector<Eigen::Vector3d> dense;
    for (int i = 0; i < 1000; ++i) {
        dense.emplace_back(0.01 * (i % 10), 0.01 * ((i / 10) % 10), 0.0);
    }
    const auto kps = selectKeypoints(dense, 1.0, 3);
    EXPECT_LE(kps.size(), 3u);
    EXPECT_FALSE(kps.empty());
}

// 时序: 最近 N 个地点都在容忍半径内才算一致; 中间断一帧就失败。
TEST(TriangleDescriptor, PlaceSequenceConsistency) {
    using V = Eigen::Vector3d;
    const std::vector<V> ok = {V(0, 0, 0), V(0.5, 0, 0), V(-0.5, 1.0, 0)};
    EXPECT_TRUE(placeSequenceConsistent(ok, 3, 3.0));
    EXPECT_FALSE(placeSequenceConsistent(ok, 4, 3.0));

    const std::vector<V> jump = {V(0, 0, 0), V(0.5, 0, 0), V(20, 0, 0)};
    EXPECT_FALSE(placeSequenceConsistent(jump, 3, 3.0));
}
