#include <gtest/gtest.h>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "algorithms/scan_context/scan_context_lc.h"

using namespace rosiwit_slam;

namespace {

CloudType::Ptr makeRoomCloud(float cx = 0.0f, float cy = 0.0f) {
    CloudType::Ptr c(new CloudType());
    for (int i = -20; i <= 20; ++i) {
        const float t = static_cast<float>(i) * 0.1f;
        for (float z : {0.5f, 1.0f}) {
            PointType p;
            // 方形房间四面墙, 局部坐标系
            p.x = cx + 2.0f; p.y = cy + t; p.z = z; c->push_back(p);
            p.x = cx - 2.0f; p.y = cy + t; p.z = z; c->push_back(p);
            p.x = cx + t; p.y = cy + 2.0f; p.z = z; c->push_back(p);
            p.x = cx + t; p.y = cy - 2.0f; p.z = z; c->push_back(p);
        }
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

KeyFrame makeKf(const std::string& id, double x, double y, float yaw) {
    KeyFrame kf;
    kf.id = id;
    kf.timestamp = 1;
    kf.pose.time = 1.0;
    kf.pose.trans = Eigen::Vector3d(x, y, 0.0);
    kf.pose.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    kf.cloud = makeRoomCloud();
    return kf;
}

std::string writeLoopConfig(bool batch_enabled) {
    const std::string path = "/tmp/rosiwit_test_scan_context_lc.yaml";
    std::ofstream f(path);
    f << "mapping:\n"
      << "  loop_closure:\n"
      << "    min_keyframe_gap: 0\n"
      << "    spatial_loop_radius_m: 3.0\n"
      << "    max_spatial_candidates: 24\n"
      << "    odom_gate_m: 10.0\n"
      << "    loop_min_index_gap: 1\n"
      << "    match_range: 8.0\n"
      << "    match_inlier_min: 0.5\n"
      << "    match_inlier_rev_min: 0.35\n"
      << "    batch:\n"
      << "      enabled: " << (batch_enabled ? "true" : "false") << "\n"
      << "      radius: 3.0\n"
      << "      gap: 1\n";
    return path;
}

}  // namespace

// 扩展建图 seeded 的旧图关键帧只用于跨会话回环, 不能出现在本会话关键帧导出里
// (否则 finalizeExtendMapping 会把旧图关键帧再加一次 init 变换 -> 重复/错位).
TEST(ScanContextLoopClosureTest, PriorKeyframesNotExportedAsSessionKeyframes) {
    ScanContextLoopClosure lc;
    ASSERT_TRUE(lc.init(writeLoopConfig(false)));
    lc.addPriorKeyFrames({makeKf("prior:old0", 0.0, 0.0, 0.0f)});
    lc.addKeyFrame(makeKf("new0", 0.2, 0.0, 0.0f));

    std::vector<KeyFrame> out;
    ASSERT_TRUE(lc.getKeyframes(out));
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].id, "new0");
}

// 旧图关键帧作为固定锚点加入后, 新会话重访旧区域时回环约束应指向旧图关键帧 id.
TEST(ScanContextLoopClosureTest, DetectsLoopAgainstPriorKeyframe) {
    ScanContextLoopClosure lc;
    ASSERT_TRUE(lc.init(writeLoopConfig(false)));
    lc.addPriorKeyFrames({makeKf("prior:old0", 0.0, 0.0, 0.0f)});
    lc.addKeyFrame(makeKf("new0", 0.25, 0.0, 0.0f));

    bool any = false;
    const std::vector<Constraint> cs = lc.detectConstraints(any);
    ASSERT_TRUE(any);
    ASSERT_FALSE(cs.empty());
    EXPECT_EQ(cs.front().from_kf, "prior:old0");
    EXPECT_EQ(cs.front().to_kf, "new0");
}
