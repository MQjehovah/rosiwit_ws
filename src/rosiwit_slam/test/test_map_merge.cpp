#include <gtest/gtest.h>

#include <cmath>

#include "slam_core/map_merge.h"

using namespace rosiwit_slam;

namespace {
CloudType::Ptr makeCloud(std::initializer_list<Eigen::Vector3f> pts) {
    CloudType::Ptr c(new CloudType());
    for (const auto& p : pts) {
        PointType q;
        q.x = p.x(); q.y = p.y(); q.z = p.z();
        c->push_back(q);
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}
PoseStamped makePose(float x, float y, float yaw) {
    PoseStamped p;
    p.time = 0.0;
    p.trans = Eigen::Vector3d(x, y, 0.0);
    p.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
}
}  // namespace

// 新会话点云/关键帧按 init_pose 变换后与旧图合并。
TEST(MapMerge, TransformsNewSessionAndKeepsPrior) {
    const auto prior_cloud = makeCloud({{0, 0, 0}, {1, 0, 0}});
    const auto new_cloud = makeCloud({{0, 0, 0}, {2, 0, 0}});
    KeyFrame kf_prior;
    kf_prior.pose = makePose(0, 0, 0);
    kf_prior.cloud = makeCloud({{0, 0, 0}});
    KeyFrame kf_new;
    kf_new.pose = makePose(10, 0, 0);      // 新会话自身坐标系
    kf_new.cloud = makeCloud({{1, 0, 0}});    // 机体系点: 世界系 = pose ∘ cloud = (11,0,0)

    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const PoseStamped init = makePose(100, 200, static_cast<float>(M_PI / 2.0));

    const auto st = mergeExtendedMap(merged, kfs, obs, prior_cloud, {kf_prior}, {},
                                     new_cloud, {kf_new}, {}, init, 0.05f);
    ASSERT_TRUE(st.ok);
    EXPECT_EQ(kfs.size(), 2u);
    EXPECT_EQ(st.prior_kf, 1u);
    EXPECT_EQ(st.new_kf, 1u);

    // 旧关键帧不动
    EXPECT_NEAR(kfs[0].pose.trans.x(), 0.0, 1e-5);
    // 新关键帧: R(90°)*(10,0) + (100,200) = (100,210)
    EXPECT_NEAR(kfs[1].pose.trans.x(), 100.0, 1e-4);
    EXPECT_NEAR(kfs[1].pose.trans.y(), 210.0, 1e-4);
    const double yaw = std::atan2(kfs[1].pose.rot(1, 0), kfs[1].pose.rot(0, 0));
    EXPECT_NEAR(yaw, M_PI / 2.0, 1e-4);
    // 2026-12-02 审计 C2: 关键帧点云是机体系, 合并时不动; 变换后的世界系点 = pose ∘ cloud
    //   = init ∘ (P ∘ C) = (100,200) + R(90°)·(11,0) = (100, 211)。
    //   之前的断言把 cloud 当世界系点又乘一次 init (二次变换), 已纠正。
    EXPECT_NEAR(kfs[1].cloud->points[0].x, 1.0, 1e-5) << "机体系点不应被改写";
    EXPECT_NEAR(kfs[1].cloud->points[0].y, 0.0, 1e-5);
    const Eigen::Vector3d w = kfs[1].pose.rot * Eigen::Vector3d(kfs[1].cloud->points[0].x,
                                                                kfs[1].cloud->points[0].y, 0.0)
                            + kfs[1].pose.trans;
    EXPECT_NEAR(w.x(), 100.0, 1e-4);
    EXPECT_NEAR(w.y(), 211.0, 1e-4);
    // 点云并集: 新点 (2,0) -> (100,202)
    bool found_new = false;
    for (const auto& p : merged->points) {
        if (std::fabs(p.x - 100.0) < 1e-3 && std::fabs(p.y - 202.0) < 1e-3) found_new = true;
    }
    EXPECT_TRUE(found_new);
    // 旧点保留: (1,0)
    bool found_prior = false;
    for (const auto& p : merged->points) {
        if (std::fabs(p.x - 1.0) < 1e-3 && std::fabs(p.y) < 1e-3) found_prior = true;
    }
    EXPECT_TRUE(found_prior);
}

// 体素去重: 重合区域的点只保留一份。
TEST(MapMerge, VoxelDedupOverlap) {
    const auto prior_cloud = makeCloud({{0, 0, 0}, {0.01f, 0.01f, 0}});
    const auto new_cloud = makeCloud({{0, 0, 0}});   // 与旧图同一点
    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const auto st = mergeExtendedMap(merged, kfs, obs, prior_cloud, {}, {},
                                     new_cloud, {}, {}, makePose(0, 0, 0), 0.10f);
    ASSERT_TRUE(st.ok);
    EXPECT_EQ(merged->size(), 1u);   // 同体素只留一份
}

// 观测 (射线证据) 的原点与端点一起变换。
TEST(MapMerge, TransformsObservations) {
    Observation o;
    o.origin = Eigen::Vector3d(1, 0, 0);
    o.cloud = makeCloud({{2, 0, 0}});
    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const PoseStamped init = makePose(100, 200, static_cast<float>(M_PI / 2.0));
    const auto st = mergeExtendedMap(merged, kfs, obs, nullptr, {}, {},
                                     makeCloud({{0, 0, 0}}), {}, {o}, init, 0.05f);
    ASSERT_TRUE(st.ok);
    ASSERT_EQ(obs.size(), 1u);
    EXPECT_NEAR(obs[0].origin.x(), 100.0, 1e-4);
    EXPECT_NEAR(obs[0].origin.y(), 201.0, 1e-4);
    EXPECT_NEAR(obs[0].cloud->points[0].x, 100.0, 1e-4);
    EXPECT_NEAR(obs[0].cloud->points[0].y, 202.0, 1e-4);
}

// 缺云的关键帧被丢弃并计数。
TEST(MapMerge, DropsKeyframesWithoutCloud) {
    KeyFrame bad;
    bad.pose = makePose(0, 0, 0);   // 无 cloud
    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const auto st = mergeExtendedMap(merged, kfs, obs, makeCloud({{0, 0, 0}}), {bad}, {},
                                     makeCloud({{0, 0, 0}}), {}, {}, makePose(0, 0, 0), 0.05f);
    EXPECT_TRUE(st.ok);
    EXPECT_EQ(st.dropped_kf, 1u);
    EXPECT_TRUE(kfs.empty());
}

// 2026-12-03: 本次会话重走过的区域, prior 观测/关键帧要被去重, 否则同一面墙
// 被两套观测 (配准差几厘米) 各栅格化一次 -> 双线/重块
TEST(MapMerge, DropsPriorDataCoveredBySession) {
    const auto prior_cloud = makeCloud({{0, 0, 0}, {10, 0, 0}});
    const auto session_cloud = makeCloud({{0, 0, 0}});
    KeyFrame kf_prior_a;
    kf_prior_a.pose = makePose(0, 0, 0);
    kf_prior_a.cloud = makeCloud({{0, 0, 0}});
    KeyFrame kf_prior_b;
    kf_prior_b.pose = makePose(10, 0, 0);
    kf_prior_b.cloud = makeCloud({{10, 0, 0}});
    KeyFrame kf_new;
    kf_new.pose = makePose(0.2f, 0.1f, 0);
    kf_new.cloud = makeCloud({{0, 0, 0}});
    Observation oa;
    oa.origin = Eigen::Vector3d(0, 0, 0);
    oa.cloud = makeCloud({{0, 0, 0}});
    Observation ob;
    ob.origin = Eigen::Vector3d(10, 0, 0);
    ob.cloud = makeCloud({{10, 0, 0}});
    Observation on;
    on.origin = Eigen::Vector3d(0.2, 0.1, 0);
    on.cloud = makeCloud({{0, 0, 0}});

    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const auto st = mergeExtendedMap(merged, kfs, obs, prior_cloud, {kf_prior_a, kf_prior_b},
                                     {oa, ob}, session_cloud, {kf_new}, {on}, makePose(0, 0, 0), 0.05f);
    ASSERT_TRUE(st.ok);
    EXPECT_EQ(st.dropped_obs, 1u);   // oa covered by this session
    EXPECT_EQ(st.dropped_kf, 1u);    // kf_prior_a likewise
    EXPECT_EQ(kfs.size(), 2u);       // prior_b + new
    EXPECT_EQ(obs.size(), 2u);       // ob + on
}

// 已覆盖区域内的旧点必须由本次会话点云替换, 不能只做 0.1m 体素去重保留旧点
// (两次建图相差 > 体素时旧墙和新墙都会留下 -> 叠图/双墙).
TEST(MapMerge, ReplacesPriorPointsCoveredBySession) {
    const auto prior_cloud = makeCloud({{0.60f, 0.60f, 0}, {10, 0, 0}});
    const auto session_cloud = makeCloud({{0.70f, 0.70f, 0}});
    KeyFrame kf_new;
    kf_new.pose = makePose(0.0f, 0.0f, 0);
    kf_new.cloud = makeCloud({{0, 0, 0}});

    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const auto st = mergeExtendedMap(merged, kfs, obs, prior_cloud, {}, {},
                                     session_cloud, {kf_new}, {}, makePose(0, 0, 0), 0.10f);
    ASSERT_TRUE(st.ok);
    bool has_old = false, has_new = false, has_far = false;
    for (const auto& p : merged->points) {
        if (std::fabs(p.x - 0.60f) < 1e-3 && std::fabs(p.y - 0.60f) < 1e-3) has_old = true;
        if (std::fabs(p.x - 0.70f) < 1e-3 && std::fabs(p.y - 0.70f) < 1e-3) has_new = true;
        if (std::fabs(p.x - 10.0f) < 1e-3 && std::fabs(p.y) < 1e-3) has_far = true;
    }
    EXPECT_FALSE(has_old) << "covered prior point must be dropped";
    EXPECT_TRUE(has_new) << "fresh session point must be kept";
    EXPECT_TRUE(has_far) << "uncovered prior point must be kept";
}

// 重访时远处墙面 (离关键帧轨迹 > 1.5m) 的旧点也必须由新会话观测点替换,
// 否则仅按关键帧位置 3x3 覆盖只能清掉机器人脚下的条带, 两侧墙面新旧共存仍会叠图。
TEST(MapMerge, ReplacesPriorWallPointsFarFromSessionKeyframes) {
    const auto prior_cloud = makeCloud({{5.0f, 0.0f, 0}, {20.0f, 0.0f, 0}});
    const auto session_cloud = makeCloud({{5.2f, 0.0f, 0}});
    KeyFrame kf_new;
    kf_new.pose = makePose(0.0f, 0.0f, 0);   // 关键帧在原点, 离 (5,0) 的墙 5m
    kf_new.cloud = makeCloud({{0, 0, 0}});

    CloudType::Ptr merged;
    std::vector<KeyFrame> kfs;
    std::vector<Observation> obs;
    const auto st = mergeExtendedMap(merged, kfs, obs, prior_cloud, {}, {},
                                     session_cloud, {kf_new}, {}, makePose(0, 0, 0), 0.10f);
    ASSERT_TRUE(st.ok);
    bool has_old_wall = false, has_new_wall = false, has_unobserved = false;
    for (const auto& p : merged->points) {
        if (std::fabs(p.x - 5.0f) < 1e-3) has_old_wall = true;
        if (std::fabs(p.x - 5.2f) < 1e-3) has_new_wall = true;
        if (std::fabs(p.x - 20.0f) < 1e-3) has_unobserved = true;
    }
    EXPECT_FALSE(has_old_wall) << "prior wall replaced by session observation";
    EXPECT_TRUE(has_new_wall);
    EXPECT_TRUE(has_unobserved) << "old point far from session observation must be kept";
}
