// 长走廊不标定强度 landmark (2D/3D 激光高强回波) 的自学习 landmark 地图与沿轴匹配测试.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "algorithms/localization/landmark/intensity_landmark_map.h"
#include "algorithms/localization/landmark/landmark_axis_tracker.h"

using namespace rosiwit_slam;

TEST(IntensityLandmarkMap, DedupsSameVoxelAndKeepsMaxIntensity) {
    IntensityLandmarkMap m(0.2, 100);
    m.addWorldPoint(IntensityLandmarkPoint{1.00f, 2.00f, 0.5f, 80.0f});
    m.addWorldPoint(IntensityLandmarkPoint{1.05f, 1.98f, 0.5f, 200.0f});
    m.addWorldPoint(IntensityLandmarkPoint{5.00f, 2.00f, 0.5f, 90.0f});
    EXPECT_EQ(2u, m.size());
    EXPECT_NEAR(200.0f, m.points()[0].intensity, 1e-3f);
}

TEST(IntensityLandmarkMap, TransformsBodyPointsByPose) {
    IntensityLandmarkMap m(0.2, 100);
    PoseStamped pose;
    pose.time = 1.0;
    pose.trans = Eigen::Vector3d(10.0, 2.0, 0.0);
    pose.rot = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    std::vector<IntensityLandmarkPoint> body = {
        {1.0f, 0.0f, 0.0f, 150.0f},
    };
    EXPECT_EQ(1u, m.addBodyScan(body, pose));
    ASSERT_EQ(1u, m.size());
    EXPECT_NEAR(10.0, m.points()[0].x, 1e-4);
    EXPECT_NEAR(3.0, m.points()[0].y, 1e-4);
}

TEST(IntensityLandmarkMap, RejectsInvalidAndCapsSize) {
    IntensityLandmarkMap m(0.2, 2);
    m.addWorldPoint(IntensityLandmarkPoint{0.0f, 0.0f, 0.0f, 0.0f});
    m.addWorldPoint(IntensityLandmarkPoint{std::nanf(""), 0.0f, 0.0f, 100.0f});
    m.addWorldPoint(IntensityLandmarkPoint{0.0f, 0.0f, 0.0f, 100.0f});
    m.addWorldPoint(IntensityLandmarkPoint{1.0f, 0.0f, 0.0f, 100.0f});
    m.addWorldPoint(IntensityLandmarkPoint{2.0f, 0.0f, 0.0f, 100.0f});
    EXPECT_EQ(2u, m.size());
}

TEST(IntensityLandmark, AxisTrackerMatchesLearnedReflectors) {
    IntensityLandmarkMap lm(0.15, 1000);
    const float xs[] = {-15.0f, -11.0f, -7.5f, -4.0f, -1.0f, 2.5f, 6.0f, 10.0f, 14.0f};
    for (float x : xs) {
        lm.addWorldPoint(IntensityLandmarkPoint{x, 1.0f, 0.5f, 500.0f});
        lm.addWorldPoint(IntensityLandmarkPoint{x, -1.0f, 0.5f, 400.0f});
    }
    CloudType::Ptr map_cloud(new CloudType());
    for (const auto& p : lm.points()) {
        PointType q;
        q.x = p.x; q.y = p.y; q.z = p.z; q.intensity = p.intensity;
        map_cloud->push_back(q);
    }
    map_cloud->width = static_cast<uint32_t>(map_cloud->size());
    map_cloud->height = 1;

    // 机器人估计位姿 0, 真实位姿 +0.6: 扫描转回 world 后整体偏 -0.6, 修正应为 +0.6.
    CloudType::Ptr scan(new CloudType());
    for (float x : xs) {
        if (x < -8.0f || x > 11.0f) continue;
        for (float y : {1.0f, -1.0f}) {
            PointType q;
            q.x = x - 0.6f; q.y = y; q.z = 0.5f; q.intensity = (y > 0) ? 500.0f : 400.0f;
            scan->push_back(q);
        }
    }
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;

    LandmarkAxisConfig cfg;
    cfg.enabled = true;
    cfg.shadow = true;
    cfg.signature.bin_m = 0.1;
    cfg.signature.window_m = 15.0;
    cfg.signature.use_intensity = true;
    cfg.signature.intensity_weight = 0.4;
    cfg.signature.search_radius_m = 2.0;
    cfg.signature.min_score = 0.3;
    cfg.signature.min_margin = 0.05;
    cfg.signature.min_overlap = 0.2;
    LandmarkAxisTracker tracker(cfg);
    PoseStamped pose;
    pose.time = 1.0;
    pose.rot = Eigen::Matrix3d::Identity();
    const AxisObservation obs =
        tracker.observe(scan, pose, map_cloud, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 0.6, 0.15);
}
