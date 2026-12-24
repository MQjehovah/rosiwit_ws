// 长走廊不标定强度 landmark (2D/3D 激光高强回波) 的自学习 landmark 地图与沿轴匹配测试.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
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

TEST(IntensityLandmarkMap, ConfirmsLandmarksOnlyAcrossMultipleFrames) {
    IntensityLandmarkMap m(0.30, 100);
    PoseStamped pose;
    pose.time = 1.0;
    pose.rot = Eigen::Matrix3d::Identity();
    // 同一帧里同一块反光贴的多个高强点只能算 1 次观测.
    std::vector<IntensityLandmarkPoint> body = {
        {0.90f, 0.00f, 0.5f, 900.0f},
        {1.00f, 0.05f, 0.5f, 950.0f},
        {1.10f, -0.05f, 0.5f, 1000.0f},
    };
    EXPECT_EQ(1u, m.addBodyScan(body, pose));
    EXPECT_EQ(1u, m.size());
    EXPECT_EQ(0u, m.confirmedCount(2)) << "同一帧多束回波不能重复累计成确认";
    EXPECT_EQ(0u, m.confirmedCount(3));

    body = {{1.00f, 0.02f, 0.5f, 1000.0f},
            {1.05f, 0.00f, 0.5f, 1000.0f}};
    m.addBodyScan(body, pose);
    EXPECT_EQ(0u, m.confirmedCount(3));
    m.addBodyScan(body, pose);
    EXPECT_EQ(1u, m.confirmedCount(3));
    const auto cp = m.confirmedPoints(3);
    ASSERT_EQ(1u, cp.size());
    EXPECT_NEAR(cp[0].x, 1.0, 0.06);
    EXPECT_NEAR(cp[0].y, 0.0, 0.06);
}

TEST(IntensityLandmark, OffsetConsistencyRequiresConsecutiveAgreement) {
    LandmarkAxisConfig cfg;
    cfg.confirm_frames = 2;
    cfg.confirm_timeout_s = 0.8;
    cfg.confirm_consistency_m = 0.25;
    LandmarkOffsetConsistency c;
    EXPECT_FALSE(c.update(1.0, 0.30, 0.1, cfg));
    EXPECT_FALSE(c.update(1.1, -0.30, 0.1, cfg)) << "符号翻转必须打断确认";
    EXPECT_FALSE(c.update(1.2, 0.30, 0.1, cfg));
    EXPECT_TRUE(c.update(1.3, 0.34, 0.1, cfg));
    c.reset();
    EXPECT_FALSE(c.update(2.0, 0.20, 0.1, cfg));
    EXPECT_FALSE(c.update(3.0, 0.20, 0.1, cfg)) << "超时必须重新确认";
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

namespace {
LandmarkAxisConfig sparseCfg() {
    LandmarkAxisConfig cfg;
    cfg.enabled = true;
    cfg.shadow = true;
    cfg.max_offset_m = 0.8;
    cfg.learn_voxel_m = 0.35;
    cfg.min_landmark_points = 1;
    cfg.min_match_landmarks = 1;
    cfg.signature.search_radius_m = 3.0;
    cfg.match_lateral_tol_m = 0.5;
    cfg.match_cluster_m = 0.25;
    cfg.match_inlier_m = 0.30;
    return cfg;
}
PoseStamped identityPose() {
    PoseStamped p;
    p.time = 1.0;
    p.rot = Eigen::Matrix3d::Identity();
    return p;
}
}  // namespace

TEST(IntensityLandmark, SparseTrackerRecoversAlongAxisOffset) {
    // 真实 landmark 在 map 系; 观测世界坐标整体偏 -0.6 (位姿低估) -> 修正 +0.6.
    std::vector<IntensityLandmarkPoint> map = {
        {-6.0f, 0.8f, 0.0f, 500.0f}, {-1.0f, 0.8f, 0.0f, 500.0f},
        {3.0f, 0.8f, 0.0f, 500.0f},  {7.0f, -0.8f, 0.0f, 500.0f},
    };
    std::vector<IntensityLandmarkPoint> body = map;
    for (auto& p : body) p.x -= 0.6f;

    LandmarkAxisTracker tracker(sparseCfg());
    const AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 0.6, 0.05);
    EXPECT_GT(obs.sigma, 0.02);
    EXPECT_GT(obs.score, 1.5);
}

TEST(IntensityLandmark, SparseTrackerClustersDuplicateBeams) {
    std::vector<IntensityLandmarkPoint> map = {
        {0.0f, 0.8f, 0.0f, 1000.0f}, {5.0f, 0.8f, 0.0f, 1000.0f},
    };
    // 同一个反光贴的 3 束激光点聚成一个 landmark.
    std::vector<IntensityLandmarkPoint> body = {
        {-0.22f, 0.80f, 0.0f, 1000.0f},
        {-0.18f, 0.82f, 0.0f, 1000.0f},
        {-0.19f, 0.78f, 0.0f, 1000.0f},
    };
    LandmarkAxisTracker tracker(sparseCfg());
    const AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 0.2, 0.05);
    EXPECT_NEAR(obs.score, 1.0, 1e-6);
}

TEST(IntensityLandmark, SparseTrackerRejectsAmbiguousAndOutOfRange) {
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.max_offset_m = 0.8;
    LandmarkAxisTracker tracker(cfg);
    const PoseStamped pose = identityPose();

    // 同一侧面 max_offset_m 内有两个候选 -> 不唯一, 拒绝.
    std::vector<IntensityLandmarkPoint> map2 = {
        {0.0f, 0.8f, 0.0f, 1000.0f}, {0.5f, 0.8f, 0.0f, 1000.0f},
    };
    std::vector<IntensityLandmarkPoint> body = {{0.2f, 0.8f, 0.0f, 1000.0f}};
    AxisObservation obs = tracker.observeSparse(
        body, pose, map2, Eigen::Vector3d::UnitX());
    EXPECT_FALSE(obs.valid);
    EXPECT_STREQ("no_unique_match", obs.reason);

    // 唯一候选但偏移 1.0m > max_offset_m -> 拒绝 (可能是未学习的新反光贴);
    // 注意关联窗也被 max_offset_m 限制, 所以直接判为未匹配.
    std::vector<IntensityLandmarkPoint> map1 = {
        {2.0f, 0.8f, 0.0f, 1000.0f},
    };
    body = {{1.0f, 0.8f, 0.0f, 1000.0f}};
    obs = tracker.observeSparse(body, pose, map1, Eigen::Vector3d::UnitX());
    EXPECT_FALSE(obs.valid);
    EXPECT_STREQ("offset", obs.reason);
}

TEST(IntensityLandmark, SparseTrackerWideSearchRejectsSingleClusterAmbiguity) {
    // 关联搜索窗由 search_radius_m 决定: 窗内两个候选对单簇是同等可信的假设, 必须拒绝.
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.max_offset_m = 3.0;
    cfg.signature.search_radius_m = 3.0;
    LandmarkAxisTracker tracker(cfg);
    std::vector<IntensityLandmarkPoint> map = {
        {0.2f, 0.8f, 0.0f, 1000.0f}, {2.5f, 0.8f, 0.0f, 1000.0f},
    };
    std::vector<IntensityLandmarkPoint> body = {{0.0f, 0.8f, 0.0f, 1000.0f}};
    AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    EXPECT_FALSE(obs.valid);
    EXPECT_STREQ("no_unique_match", obs.reason);

    // 窗外候选 (3.5m > search_radius 3.0m) 不参与关联, 近处唯一候选恢复.
    map = {{0.2f, 0.8f, 0.0f, 1000.0f}, {3.5f, 0.8f, 0.0f, 1000.0f}};
    obs = tracker.observeSparse(body, identityPose(), map, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 0.2, 0.05);
    EXPECT_NEAR(obs.score, 1.0, 1e-6);
}

TEST(IntensityLandmark, SparseTrackerRecoversDriftBeyondOldCap) {
    // 多簇联合配准应能恢复 >0.8m 的沿轴漂移, 不再被 max_offset_m 限制搜索窗.
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.max_offset_m = 3.0;
    cfg.signature.search_radius_m = 3.0;
    cfg.min_match_landmarks = 2;
    LandmarkAxisTracker tracker(cfg);
    std::vector<IntensityLandmarkPoint> map = {
        {-8.0f, 0.8f, 0.0f, 1000.0f}, {-4.0f, -0.8f, 0.0f, 1000.0f},
        {0.0f, 0.8f, 0.0f, 1000.0f},  {4.0f, -0.8f, 0.0f, 1000.0f},
        {8.0f, 0.8f, 0.0f, 1000.0f},
    };
    std::vector<IntensityLandmarkPoint> body = map;
    for (auto& p : body) p.x -= 2.0f;
    const AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 2.0, 0.05);
    EXPECT_GE(obs.score, 2.0);
}

TEST(IntensityLandmark, SparseTrackerSearchWindowIndependentOfMaxOffset) {
    // max_offset_m 只做最终安全门: 应能在 3m 搜索窗内找到 2m 偏移, 但被 0.8m 安全门拒绝,
    // 原因必须是 offset (找到了但超限), 而不是 no_match (没找到).
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.max_offset_m = 0.8;
    cfg.signature.search_radius_m = 3.0;
    cfg.min_match_landmarks = 2;
    LandmarkAxisTracker tracker(cfg);
    std::vector<IntensityLandmarkPoint> map = {
        {-6.0f, 0.8f, 0.0f, 1000.0f}, {0.0f, -0.8f, 0.0f, 1000.0f},
        {6.0f, 0.8f, 0.0f, 1000.0f},
    };
    std::vector<IntensityLandmarkPoint> body = map;
    for (auto& p : body) p.x -= 2.0f;
    const AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    EXPECT_FALSE(obs.valid);
    EXPECT_STREQ("offset", obs.reason);
}

TEST(IntensityLandmark, SparseTrackerJointVotesDenseReflectors) {
    // 密集反光贴: 每个观测簇附近都有多个 map 锚点, 单簇都是模糊的;
    // 两个簇的候选偏移集合只在 +0.3 处有公共交集 -> 联合投票应恢复 +0.3.
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    cfg.joint_vote_tol_m = 0.10;
    cfg.joint_min_margin = 1;
    LandmarkAxisTracker tracker(cfg);
    std::vector<IntensityLandmarkPoint> map = {
        {0.0f, 0.8f, 0.0f, 1000.0f}, {0.3f, 0.8f, 0.0f, 1000.0f},
        {0.5f, 0.8f, 0.0f, 1000.0f}, {1.3f, 0.8f, 0.0f, 1000.0f},
        {1.7f, 0.8f, 0.0f, 1000.0f}, {1.9f, 0.8f, 0.0f, 1000.0f},
    };
    // 估算位姿偏移 -0.3 (观测世界坐标整体偏 -0.3): 簇 s=0.0 和 s=1.0.
    std::vector<IntensityLandmarkPoint> body = {
        {0.0f, 0.8f, 0.0f, 1000.0f}, {1.0f, 0.8f, 0.0f, 1000.0f},
    };
    const AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 0.3, 0.05);
    EXPECT_NEAR(obs.score, 2.0, 1e-6);
}

TEST(IntensityLandmark, SparseTrackerRejectsCompetingConsistentHypotheses) {
    // 4 个观测簇分别支持两个同样有 2 票的沿轴偏移 (+0.3 / -0.5);
    // 旧实现只找票数最多的唯一候选簇组, 平票时会任选一个接受 -> 误修正.
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    LandmarkAxisTracker tracker(cfg);
    std::vector<IntensityLandmarkPoint> map = {
        {0.3f, 0.8f, 0.0f, 1000.0f},  {5.3f, 0.8f, 0.0f, 1000.0f},
        {19.5f, 0.8f, 0.0f, 1000.0f}, {24.5f, 0.8f, 0.0f, 1000.0f},
    };
    std::vector<IntensityLandmarkPoint> body = {
        {0.0f, 0.8f, 0.0f, 1000.0f},  {5.0f, 0.8f, 0.0f, 1000.0f},
        {20.0f, 0.8f, 0.0f, 1000.0f}, {25.0f, 0.8f, 0.0f, 1000.0f},
    };
    const AxisObservation obs = tracker.observeSparse(
        body, identityPose(), map, Eigen::Vector3d::UnitX());
    EXPECT_FALSE(obs.valid) << "两个同等支持的假设不能任选一个";
    EXPECT_STREQ("no_unique_match", obs.reason);
}

TEST(IntensityLandmark, SparseTrackerNeedsConsistentInliers) {
    LandmarkAxisConfig cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    LandmarkAxisTracker tracker(cfg);
    std::vector<IntensityLandmarkPoint> map = {
        {-5.0f, 0.8f, 0.0f, 1000.0f}, {5.0f, -0.8f, 0.0f, 1000.0f},
    };
    // 只有一个观测匹配 -> 少于 min_match_landmarks, 拒绝.
    std::vector<IntensityLandmarkPoint> one = {{-5.3f, 0.8f, 0.0f, 1000.0f}};
    AxisObservation obs = tracker.observeSparse(
        one, identityPose(), map, Eigen::Vector3d::UnitX());
    EXPECT_FALSE(obs.valid);
    EXPECT_STREQ("few_matches", obs.reason);

    // 两个观测都与同一偏移 +0.3 一致 -> 通过.
    std::vector<IntensityLandmarkPoint> two = {
        {-5.3f, 0.8f, 0.0f, 1000.0f}, {4.7f, -0.8f, 0.0f, 1000.0f},
    };
    obs = tracker.observeSparse(two, identityPose(), map, Eigen::Vector3d::UnitX());
    ASSERT_TRUE(obs.valid) << obs.reason;
    EXPECT_NEAR(obs.offset, 0.3, 0.05);
}

TEST(IntensityLandmarkMap, AddWorldScanClustersPerFrameAndDedupsAcrossFrames) {
    IntensityLandmarkMap m(0.30, 100);
    std::vector<IntensityLandmarkPoint> scan = {
        {1.00f, 2.00f, 0.5f, 1000.0f}, {1.08f, 2.02f, 0.5f, 1000.0f},
        {1.04f, 1.98f, 0.5f, 1000.0f}, {9.00f, 2.00f, 0.5f, 254.0f},
    };
    EXPECT_EQ(2u, m.addWorldScan(scan)) << "同一帧同一反光贴多个点只算一个 landmark";
    EXPECT_EQ(2u, m.size());
    EXPECT_EQ(0u, m.confirmedCount(2));
    // 第二帧带轻微漂移抖动，仍应合并到原 landmark，而不是产生重复锚点。
    scan = {{1.12f, 2.03f, 0.5f, 1000.0f}, {9.04f, 1.99f, 0.5f, 254.0f}};
    m.addWorldScan(scan);
    m.addWorldScan(scan);
    EXPECT_EQ(2u, m.size());
    EXPECT_EQ(2u, m.confirmedCount(3));
    EXPECT_NEAR(1.08, m.confirmedPoints(3)[0].x, 0.15);
}

TEST(IntensityLandmarkMap, SpreadAwareTrackAbsorbsDriftWithoutDuplicating) {
    IntensityLandmarkMap m(0.30, 100);
    m.addWorldScan({{0.00f, 2.0f, 0.0f, 1000.0f}});
    m.addWorldScan({{0.25f, 2.0f, 0.0f, 1000.0f}});
    // 轨迹已有观测散布 spread≈0.18m 后，关联合并半径随散布增长，0.55m 处仍吸收进同一锚点.
    EXPECT_EQ(0u, m.addWorldScan({{0.55f, 2.0f, 0.0f, 1000.0f}}));
    EXPECT_EQ(1u, m.size());
    EXPECT_EQ(1u, m.confirmedCount(3));
}

TEST(IntensityLandmark, LearningPoseConfidenceRequiresLongitudinalAnchor) {
    // 走廊弱轴下没有 2D/landmark 锚点、且匹配器给不出小纵向 sigma 时，不允许把观测写进地图.
    EXPECT_FALSE(landmarkLearningPoseConfident(true, false, false, -1.0, 0.35));
    EXPECT_FALSE(landmarkLearningPoseConfident(true, false, false, 0.50, 0.35));
    EXPECT_TRUE(landmarkLearningPoseConfident(true, false, false, 0.20, 0.35));
    EXPECT_TRUE(landmarkLearningPoseConfident(true, true, false, -1.0, 0.35));
    EXPECT_TRUE(landmarkLearningPoseConfident(true, false, true, -1.0, 0.35));
    EXPECT_TRUE(landmarkLearningPoseConfident(false, false, false, -1.0, 0.35));
}

TEST(IntensityLandmark, LearningGateRejectsLandmarkConflictAndAmbiguity) {
    EXPECT_TRUE(landmarkLearningGate(true, false, false, 0.0, 0.30, "no_landmark_map"));
    EXPECT_TRUE(landmarkLearningGate(true, true, true, 0.20, 0.30, "ok"));
    EXPECT_FALSE(landmarkLearningGate(true, true, true, 0.50, 0.30, "ok"));
    EXPECT_FALSE(landmarkLearningGate(true, true, false, 0.0, 0.30, "no_unique_match"));
    // few_matches 只是当前帧证据不足(不是冲突), 不能因此停止学习, 否则地图稀疏区永远长不出来.
    EXPECT_TRUE(landmarkLearningGate(true, true, false, 0.0, 0.30, "few_matches"));
    EXPECT_FALSE(landmarkLearningGate(true, true, false, 0.0, 0.30, "offset"));
    EXPECT_TRUE(landmarkLearningGate(true, true, false, 0.0, 0.30, "no_match"));
    EXPECT_FALSE(landmarkLearningGate(false, true, false, 0.0, 0.30, "no_match"));
}

TEST(IntensityLandmarkMap, SaveAndLoadRoundTrip) {
    IntensityLandmarkMap m(0.30, 100);
    for (int i = 0; i < 3; ++i) {
        m.addWorldScan({{1.50f, 2.50f, 0.2f, 1000.0f}, {10.0f, 4.0f, 0.0f, 254.0f}});
    }
    const std::string path = "/tmp/rosiwit_test_landmarks.txt";
    ASSERT_TRUE(m.saveFile(path));
    IntensityLandmarkMap m2(0.30, 100);
    ASSERT_TRUE(m2.loadFile(path));
    EXPECT_EQ(2u, m2.size());
    EXPECT_EQ(2u, m2.confirmedCount(3));
    ASSERT_EQ(2u, m2.confirmedPoints(3).size());
    EXPECT_NEAR(1.50, m2.confirmedPoints(3)[0].x, 1e-3);
    // 已加载地图应可继续合并近邻观测, 而不是生成重复锚点.
    EXPECT_EQ(0u, m2.addWorldScan({{1.55f, 2.45f, 0.2f, 1000.0f}}));
    EXPECT_EQ(2u, m2.size());
    std::remove(path.c_str());
}

TEST(IntensityLandmark, ReprojectPointCompensatesMeasurementTimePose) {
    // 点在时刻 t0 的体坐标系量到 (1,0)；到时刻 t1 车身沿 x 前进 1m，
    // 转换到 t1 体坐标系后应为 (0,0)，而不是被误当成 t1 的观测落到 (2,0).
    PoseStamped p0, p1;
    p0.time = 1.0; p0.rot = Eigen::Matrix3d::Identity(); p0.trans = Eigen::Vector3d::Zero();
    p1.time = 2.0; p1.rot = Eigen::Matrix3d::Identity(); p1.trans = Eigen::Vector3d(1.0, 0.0, 0.0);
    IntensityLandmarkPoint pt;
    pt.x = 1.0f; pt.y = 0.0f; pt.z = 0.0f; pt.intensity = 1000.0f; pt.stamp = 1.0;
    const IntensityLandmarkPoint rel = reprojectLandmarkPoint(pt, p0, p1);
    EXPECT_NEAR(rel.x, 0.0, 1e-5);
    EXPECT_NEAR(rel.y, 0.0, 1e-5);
    EXPECT_DOUBLE_EQ(rel.stamp, 1.0);
}
