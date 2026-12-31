// 长走廊不标定强度 landmark (2D/3D 激光高强回波) 的自学习 landmark 地图与沿轴匹配测试.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <vector>

#include "algorithms/localization/landmark/intensity_landmark_map.h"
#include "algorithms/localization/landmark/reflector_tracking.h"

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

namespace {
using Markers = std::vector<IntensityLandmarkPoint>;
PoseStamped stripPose(double t, double x, double yaw = 0.) {
    PoseStamped p;
    p.time = t;
    p.trans.x() = x;
    p.rot = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix();
    return p;
}
Markers stripsAt(const Markers& world, const PoseStamped& p) {
    auto local = world;
    for (auto& q : local) {
        const V3D x = p.rot.transpose() * (V3D(q.x, q.y, q.z) - p.trans);
        q.x = x.x();
        q.y = x.y();
        q.z = x.z();
    }
    return local;
}
const Markers walls = {{2.f, 1.f, .3f, 500.f}, {4.f, -1.3f, 1.f, 600.f}};
const V3D along = V3D::UnitX();

TEST(ReflectorTrack, LidarExtrinsicsAndHeightSeparation) {
    Eigen::Matrix4f tf = Eigen::Matrix4f::Identity();
    tf.block<3, 3>(0, 0) = Eigen::AngleAxisf(float(M_PI_2), Eigen::Vector3f::UnitZ()).toRotationMatrix();
    tf(0, 3) = .1f;
    tf(2, 3) = .3f;
    const auto p = lidarReflectorInBody({1, 0, 0, 500, 1.5}, tf);
    EXPECT_NEAR(p.x, .1, 1e-5);
    EXPECT_NEAR(p.y, 1., 1e-5);
    EXPECT_NEAR(p.z, .3, 1e-5);
    EXPECT_DOUBLE_EQ(p.stamp, 1.5);
    IntensityLandmarkMap m;
    m.addWorldScan({p, p, {.1f, 1.f, 1.f, 700.f, 1.5}});
    EXPECT_EQ(m.size(), 2u);
    m.addWorldScan({p});
    EXPECT_EQ(m.confirmedCount(2), 0u);
    auto cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    auto map = walls;
    map[1].z += .8;
    EXPECT_FALSE(LandmarkAxisTracker(cfg).observeSparse(walls, identityPose(), map, along).valid);
}

TEST(ReflectorTrack, RelativeTranslationAndRotationAreIndependentOfMapOrigin) {
    MotionQuality wheel;
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    ReflectorDelta d;
    for (int i = 0; i <= 5; ++i) {
        auto p = stripPose(.1 * i, 12. + .08 * i, .025 * i);
        d = m.update(stripsAt(walls, stripPose(.1 * i, .05 * i, .025 * i)), p, along, cfg, wheel);
        if (d.valid) break;
    }
    ASSERT_TRUE(d.valid);
    EXPECT_EQ(d.pairs, 2);
    EXPECT_NEAR(d.distance, .2, 1e-5);
    EXPECT_NEAR(d.offset, -.12, 1e-5);
    EXPECT_FALSE(d.wheel_ok);
    EXPECT_FALSE(d.slipping);
}

TEST(ReflectorTrack, OneStripRequiresPersistentSlipAndNeverVerifiesExit) {
    MotionQuality wheel;
    wheel.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    cfg.enabled = true;
    cfg.shadow = false;
    cfg.relative_window_s = .38;
    ReflectorWalls support(along);
    Markers surface;
    for(int i=-6;i<=6;++i) surface.push_back({2.f+.5f*i,1.f,.5f,20.f});
    support.build(surface,surface,identityPose(),200.);
    ReflectorDelta d;
    for (int i = 0; i < 10; ++i) {
        auto p = stripPose(.1 * i, .05 * i);
        wheel.onWheel(p);
        d = m.update({walls.front()}, p, along, cfg, wheel, &support);
        if (i == 4) {
            EXPECT_TRUE(d.wheel_ok);
            EXPECT_FALSE(d.slipping);
            EXPECT_FALSE(d.valid);
        }
    }
    ASSERT_TRUE(d.valid);
    EXPECT_TRUE(d.slipping);
    EXPECT_TRUE(d.stationary);
    EXPECT_NEAR(d.wheel, .20, 1e-6);
    EXPECT_NEAR(d.offset, -.20, 1e-6);
    auto choice = selectCorridorCorrection({}, {}, false, {}, false, d, cfg, along, true);
    EXPECT_TRUE(choice.active());
    EXPECT_FALSE(choice.absolute());
    EXPECT_LE(choice.cap, .03);
    EXPECT_FALSE(selectCorridorCorrection({}, {}, false, {}, false, d, cfg, along, false).active());
    cfg.shadow = true;
    EXPECT_FALSE(selectCorridorCorrection({}, {}, false, {}, false, d, cfg, along, true).active());
}

TEST(ReflectorTrack, AmbiguousTrackMissingViewAndTimeJumpCannotCorrect) {
    MotionQuality wheel;
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    for (double t : {.0, .1, .2, .3, .4}) {
        Markers ambiguous = {{2.f, 1.f, .3f, 400.f}, {2.3f, 1.f, .3f, 400.f}};
        if (t == .1)
            for (auto& p : ambiguous) p.x -= .15f;
        EXPECT_FALSE(m.update(ambiguous, stripPose(t, 0.), along, cfg, wheel).valid);
    }
    EXPECT_FALSE(m.update(walls, stripPose(1., 0.), along, cfg, wheel).valid);
    EXPECT_FALSE(m.update(walls, stripPose(.9, 0.), along, cfg, wheel).valid);
    EXPECT_FALSE(m.update(walls, stripPose(1.3, 0.), along, cfg, wheel).valid);
}

TEST(ReflectorTrack, SequentialSingleStripsResolveSpacingButSameStripCannot) {
    auto cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    cfg.max_offset_m = 2.5;
    LandmarkAxisTracker t(cfg);
    ReflectorSequence s;
    auto view = [&](int k, double time, double x) {
        auto p = stripPose(time, x);
        auto a = t.observeSparse(stripsAt({walls[k]}, stripPose(time, x + .35)), p, walls, along);
        EXPECT_FALSE(a.valid);
        return s.confirm(a, p, along, cfg);
    };
    EXPECT_FALSE(view(0, 1., 0.));
    EXPECT_FALSE(view(0, 1.4, .4));
    EXPECT_TRUE(view(1, 1.8, .8));
    EXPECT_FALSE(view(1, 2., 1.));
}

TEST(ReflectorTrack, RepeatedSequenceNeedsIndependentGeometryAndBaseline) {
    auto cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    cfg.max_offset_m = 2.5;
    LandmarkAxisTracker t(cfg);
    ReflectorSequence s;
    auto map = walls;
    for (auto p : walls) {
        p.x += 1.5f;
        map.push_back(p);
    }
    corridor_fp::Observation g;
    g.sampled = true;
    g.axis = -along;
    g.result.alternatives = {-.35, 1.4};
    auto confirm = [&](double time, double x, bool joint) {
        auto pose = stripPose(time, x);
        auto a = t.observeSparse(stripsAt(walls, stripPose(time, x + .35)), pose, map, along);
        EXPECT_FALSE(a.valid);
        EXPECT_STREQ(a.reason, "no_unique_match");
        const bool ok = s.confirm(a, pose, along, cfg, joint ? &g : nullptr);
        if (ok) EXPECT_NEAR(a.offset, .35, .01);
        return ok;
    };
    EXPECT_FALSE(confirm(1., 0., false));
    EXPECT_FALSE(confirm(1.4, .3, false));
    s.reset();
    EXPECT_FALSE(confirm(2., 0., true));
    EXPECT_FALSE(confirm(2.2, 0., true));
    EXPECT_TRUE(confirm(2.5, .35, true));
}

TEST(ReflectorTrack, SingleMovingObjectDoesNotPullStationaryRobot) {
    MotionQuality wheel;
    wheel.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    cfg.relative_window_s = .38;
    for (int i = 0; i < 10; ++i) {
        const auto p = stripPose(.1 * i, 0.);
        wheel.onWheel(p);
        const auto r =
            m.update(stripsAt({walls.front()}, stripPose(.1 * i, .04 * i)), p, along, cfg, wheel);
        EXPECT_FALSE(r.valid);
        EXPECT_FALSE(r.slipping);
    }
}

TEST(ReflectorTrack, FilteredStartPoseAndReverseTravel) {
    MotionQuality wheel;
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    m.update(walls, stripPose(1., .4), along, cfg, wheel);
    m.commitStart(stripPose(1., 0.));
    ReflectorDelta d;
    for (int i = 1; i <= 5; ++i) {
        const auto p = stripPose(1. + .1 * i, -.04 * i);
        d = m.update(stripsAt(walls, p), p, along, cfg, wheel);
        if (d.valid) break;
    }
    ASSERT_TRUE(d.valid);
    EXPECT_LT(d.distance, 0.);
    EXPECT_NEAR(d.offset, 0., 1e-5);
}

TEST(ReflectorTrack, VerticalStripAndMovingCartAreNotIndependentAnchors) {
    auto cfg = sparseCfg();
    cfg.min_match_landmarks = 2;
    Markers tall = {{2.f, 1.f, .3f, 500.f}, {2.f, 1.f, 1.2f, 500.f}};
    auto a = LandmarkAxisTracker(cfg).observeSparse(tall, identityPose(), tall, along);
    EXPECT_FALSE(a.valid);
    EXPECT_EQ(a.score, 1.);
    MotionQuality wheel;
    wheel.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    ReflectorMotion single, cart;
    cfg.relative_window_s = .38;
    for (int i = 0; i < 10; ++i) {
        const auto p = stripPose(.1 * i, 0.);
        wheel.onWheel(p);
        auto r = single.update(tall, p, along, cfg, wheel);
        EXPECT_FALSE(r.valid);
        EXPECT_LE(r.pairs, 1);
        r = cart.update(stripsAt(walls, stripPose(.1 * i, .04 * i)), p, along, cfg, wheel);
        EXPECT_FALSE(r.valid);
        EXPECT_FALSE(r.slipping);
    }
}

TEST(ReflectorTrack, InconsistentMiddleViewRestartsConfirmation) {
    ReflectorSequence sequence;
    LandmarkAxisConfig cfg;
    cfg.confirm_frames = 3;
    AxisObservation obs;
    obs.valid = true;
    for (int i = 0; i < 3; ++i) {
        obs.offset = i == 1 ? .8 : .1;
        EXPECT_FALSE(sequence.confirm(obs, stripPose(1. + i * .2, .2 * i), along, cfg));
    }
}

TEST(ReflectorTrack, ExactlyOneObservationAndShadowIsolation) {
    LandmarkAxisConfig cfg;
    cfg.enabled = true;
    cfg.shadow = false;
    AxisObservation lm;
    lm.valid = true;
    lm.offset = .4;
    lm.sigma = .09;
    lm.axis = along;
    corridor_fp::Observation geo;
    geo.confirmed = geo.result.valid = true;
    geo.axis = -along;
    geo.result.offset = -.42;
    geo.result.sigma = .17;
    ReflectorDelta delta;
    delta.valid = true;
    delta.pairs = 2;
    auto select = [&]() {
        return selectCorridorCorrection(geo, {}, true, lm, true, delta, cfg, along, true);
    };
    EXPECT_EQ(select().source, CorridorCorrection::Source::Reflector);
    geo.result.offset = .6;
    EXPECT_TRUE(select().conflict);
    EXPECT_FALSE(select().active());
    cfg.shadow = true;
    EXPECT_EQ(select().source, CorridorCorrection::Source::Geometry);
}
}  // namespace

TEST(ReflectorTrack, CoMovingCartDoesNotProveWheelSpin) {
    const Markers cart = {{1.f, 1.2f, .4f, 700.f}, {1.6f, 1.2f, .4f, 700.f}};
    LandmarkAxisConfig cfg;
    MotionQuality wheel;
    wheel.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    ReflectorMotion m;
    int bad = 0;
    for (int i = 0; i < 50; ++i) {
        auto p = stripPose(.1 * i, .05 * i);
        wheel.onWheel(p);
        const auto d = m.update(cart, p, along, cfg, wheel);
        bad += d.valid || d.slipping;
    }
    EXPECT_EQ(bad, 0);
}

TEST(ReflectorTrack, MissingWheelDoesNotStartStationaryRobot) {
    MotionQuality wheel;
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    int bad = 0;
    for (int i = 0; i < 20; ++i) {
        auto points = stripsAt(walls, stripPose(.1 * i, .03 * i));
        const auto d = m.update(points, stripPose(.1 * i, 0.), along, cfg, wheel);
        bad += d.valid || d.slipping;
    }
    EXPECT_EQ(bad, 0);
}

TEST(ReflectorTrack, SlowSlipAndReversal) {
    LandmarkAxisConfig cfg;
    for (double speed : {.38, .46, .5, -.38, -.5}) {
        MotionQuality wheel;
        wheel.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
        ReflectorMotion m;
        int detected = 0;
        for (int i = 0; i < 81; ++i) {
            auto p = stripPose(.1 * i, std::copysign(.05 * i, speed));
            wheel.onWheel(p);
            const auto d =
                m.update(stripsAt(walls, stripPose(p.time, .1 * i * speed)), p, along, cfg, wheel);
            detected += d.slipping;
        }
        EXPECT_EQ(detected > 0, std::abs(speed) < .50) << speed;
    }
}

TEST(ReflectorTrack, AsynchronousAbsoluteSourcesMustAgreeBeforeReleasing) {
    LandmarkAxisConfig cfg;
    cfg.enabled = true;
    cfg.shadow = false;
    CorridorEvidence memory;
    corridor_fp::Observation g;
    AxisObservation a;
    auto step = [&](double t, double x, double predicted, bool geo, double offset) {
        g.confirmed = g.result.valid = geo;
        g.axis = -along;
        g.result.offset = -offset;
        g.result.sigma = .15;
        a.valid = !geo;
        a.axis = along;
        a.offset = offset;
        a.sigma = .10;
        auto choice = selectCorridorCorrection(g, {}, true, a, !geo, {}, cfg, along, false);
        memory.check(choice, g, a, !geo, stripPose(t, x), predicted * along, cfg);
        memory.commit(x * along);
        return choice;
    };
    EXPECT_TRUE(step(1., 0., 0., true, .55).active());
    auto opposed = step(1.2, .1, .1, false, -.5);
    EXPECT_TRUE(opposed.fresh_conflict);
    EXPECT_FALSE(opposed.active());
    EXPECT_FALSE(memory.needsRelock());
    EXPECT_TRUE(step(1.6, .3, .3, true, .55).conflict);
    EXPECT_TRUE(memory.needsRelock());
    EXPECT_TRUE(step(1.9, .45, .45, false, .54).active());
    EXPECT_FALSE(memory.needsRelock());
    const auto close = step(2.1, .55, .55, true, .37);
    EXPECT_TRUE(close.active());
    EXPECT_LT(close.cap, .10);
    // A stale prior, or an observer, cannot veto a new confirmation.
    EXPECT_TRUE(step(4., 1., 1., false, -.6).active());
    cfg.shadow = true;
    EXPECT_TRUE(step(4.2, 1.1, 1.1, true, .7).active());
}

TEST(ReflectorTrack, PollingIsNotConfirmationAndCorrectionsAreNotTravel) {
    LandmarkAxisConfig cfg;
    cfg.enabled = true;
    cfg.shadow = false;
    CorridorEvidence history;
    corridor_fp::Observation g;
    g.confirmed = g.result.valid = true;
    g.axis = along;
    g.result.offset = .45;
    AxisObservation a;
    CorridorCorrection choice;
    history.check(choice, g, a, false, stripPose(1., 0.), V3D::Zero(), cfg);
    history.commit(.10 * along);
    g = {};
    a.axis = along;
    a.valid = true;
    a.offset = .35;
    history.check(choice, g, a, true, stripPose(1.2, .2), .2 * along, cfg);
    EXPECT_FALSE(choice.conflict);
    history.commit(.2 * along);
    a.offset = -.6;
    history.check(choice, g, a, true, stripPose(1.3, .25), .25 * along, cfg);
    EXPECT_TRUE(choice.fresh_conflict);
    history.commit(.25 * along);
    history.check(choice, g, a, false, stripPose(1.7, .45), .45 * along, cfg);
    EXPECT_TRUE(choice.conflict);
    EXPECT_FALSE(choice.fresh_conflict);
    EXPECT_FALSE(history.needsRelock());
}

TEST(ReflectorTrack, NoSingleStripWithoutLiveAndReferenceWallSupport) {
    ReflectorWalls support(along);
    Markers surface;
    for (int i = -6; i <= 6; ++i) surface.push_back({2.f + i * .5f, 1.f, .4f, 20.f});
    support.build(surface, walls, identityPose(), 200.);
    EXPECT_FALSE(support.supports({2., 1., .4}));
    MotionQuality wheel;
    wheel.setMount(V3D::Zero(), M3D::Identity(), V3D::UnitZ());
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    for (int i = 0; i < 30; ++i) {
        auto p = stripPose(.1 * i, .05 * i);
        wheel.onWheel(p);
        const auto d = m.update({walls.front()}, p, along, cfg, wheel, &support);
        EXPECT_FALSE(d.slipping);
        EXPECT_FALSE(d.valid);
    }
}

TEST(ReflectorTrack, ShortDropoutIsBridgedButTeleportRestartsHistory) {
    MotionQuality wheel;
    ReflectorMotion m;
    LandmarkAxisConfig cfg;
    for (int i = 0; i <= 4; ++i) {
        auto p = stripPose(.1 * i, .05 * i);
        auto d = m.update(i == 2 ? Markers{} : stripsAt(walls, p), p, along, cfg, wheel);
        EXPECT_EQ(d.valid, i == 4);
    }
    for (int i = 0; i <= 4; ++i) {
        auto p = stripPose(1. + .1 * i, .05 * i + (i >= 2 ? 2. : 0.));
        EXPECT_FALSE(m.update(stripsAt(walls, p), p, along, cfg, wheel).valid);
    }
}

TEST(ReflectorTrack, OneSpikeAfterCleanTravelIsNotPersistentSlip) {
    ReflectorSlip slip;
    for (int i = 0; i < 16; ++i) {
        const double actual = i == 10 ? .04 : .201;
        EXPECT_EQ(slip.update(.5 * i, .5 * i + .4, .2, actual, .07, true), 0);
    }
}

TEST(ReflectorTrack, SlipEvidenceCannotCrossReversalOrInconsistentNoise) {
    ReflectorSlip slip;
    for (int i = 0; i < 40; ++i) {
        const double sign = i % 2 ? 1. : -1.;
        EXPECT_EQ(slip.update(.5 * i, .5 * i + .4, .2, .2 + .05 * sign, .07, true), 0);
    }
    slip.reset();
    for (int i = 0; i < 40; ++i) {
        const double sign = i % 2 ? 1. : -1.;
        EXPECT_EQ(slip.update(.5 * i, .5 * i + .4, .2 * sign, .05 * sign, .07, true), 0);
    }
    slip.reset();
    for (int i = 0; i < 40; ++i) EXPECT_EQ(slip.update(.5 * i, .5 * i + .4, .2, .15, .07, false), 0);
}
