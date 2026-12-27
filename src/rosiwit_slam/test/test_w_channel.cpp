// test/test_w_channel.cpp
//
// w 唯一真源 (2026-12-02): w 从 MapModel::meta[i].w 出发, 经"点云 + 并行 w 数组"
// 两条通道进入配准目标, 由 evaluateCoverage 算出 w_support —— **不再借用 intensity**。
// 这条链路以前断开在局部地图: 目标点云的 intensity 是反射率(多为 0), 配准器却按
// intensity 取 w -> w_support 恒 0 -> anchorOk 永不过 -> 写图死锁 (2026-11-29 实机)。
//
// 覆盖:
//   1. KeyframeSubmapProvider::getLocalMap(pose, w): w 与点同 index, intensity 保持反射率
//   2. downsampleCloudWithWeights: 降采样后 w 仍与输出点同 index (体素内均值)
//   3. IMapMaintainer::filterDeadBaseWithW: 判死点剔除时 w 同步剔除
//   4. evaluateCoverage: 传 w 才算 w_support; 不传保持 -1 (未填, 锚定判据跳过)
//   5. frameHardUnhealthy: 弱观测 (低覆盖率但被接收判据认可) 不算丢定位

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>

#include "algorithms/localization/localization_health.h"
#include "algorithms/localization/localization_utils.h"
#include "algorithms/localization/local_map/keyframe_submap_provider.h"
#include "algorithms/localization/registration_metrics.h"
#include "slam_core/i_map_maintainer.h"
#include "slam_core/map_evidence.h"
#include "slam_core/map_model.h"

using namespace rosiwit_slam;

namespace {

// W 的公开刻度是 0～1；下面写的是格数（旧刻度），乘一格换算。期望值里的格数与归一化之前完全相同。
constexpr float kT = map_evidence::kTickUnit;

PointType mkPt(float x, float y, float z = 0.5f) {
    PointType p;
    p.x = x;
    p.y = y;
    p.z = z;
    return p;   // intensity 默认 0 = 反射率 (不是 w)
}

PoseStamped mkPose(double x, double y) {
    PoseStamped p;
    p.trans = V3D(x, y, 0.0);
    p.rot = M3D::Identity();
    return p;
}

}  // namespace

// ---- 1. 关键帧子图: w 走并行数组, 不占 intensity ----
TEST(WChannel, KeyframeSubmapCarriesParallelW) {
    CloudType::Ptr map(new CloudType());
    map->push_back(mkPt(0.0f, 0.0f));
    map->push_back(mkPt(0.2f, 0.0f));
    map->push_back(mkPt(0.4f, 0.0f));
    map->push_back(mkPt(0.6f, 0.0f));
    auto model = std::make_shared<MapModel>(map);
    model->syncMeta();
    model->meta[0].w = 128.0f * kT;
    model->meta[1].w = 8.0f * kT;     // 未确认 -> 不进目标
    model->meta[2].w = 200.0f * kT;
    model->meta[3].w = 128.0f * kT;

    KeyframeSubmapProvider provider;
    LocalMapConfig cfg;
    cfg.voxel_resolution = 0.0;   // 关降采样, 便于逐点断言
    cfg.radius = 60.0;
    cfg.max_keyframes = 5;
    cfg.cell_size = 10.0;
    provider.configure(cfg);
    provider.setModel("", model);

    std::vector<float> w;
    auto local = provider.getLocalMap(mkPose(0.0, 0.0), w);
    ASSERT_GT(local->size(), 0u);
    ASSERT_EQ(w.size(), local->size());
    // intensity 仍是反射率 (这里就是 0)
    for (const auto& p : local->points) EXPECT_FLOAT_EQ(p.intensity, 0.0f);
    // w 与点一一对应; 未确认点已被过滤
    for (size_t i = 0; i < local->size(); ++i) {
        EXPECT_NE(w[i], 8.0f * kT);
        EXPECT_TRUE(w[i] == 128.0f * kT || w[i] == 200.0f * kT);
    }
}

// ---- 1b. 载图门 (兜底虚拟关键帧) = mapPointMatchable, 与 map store 共用:
//         提交点 (kNovel) 要 w >= w_min (= maintainer.match_w_min) —— 上次会话提交后没确认完的
//         点, 重启后不能凭"重启"进目标; 底图点不受 w_min 约束 (只按历史口径 w >= 64) ----
TEST(WChannel, FallbackVirtualKeyframesFollowMatchable) {
    const auto mk = [](std::uint8_t flags, std::initializer_list<float> ws) {
        auto model = std::make_shared<MapModel>();
        float x = 0.0f;
        for (const float w : ws) {
            PointType p = mkPt(x, 0.0f);
            VoxelMeta m;
            m.w = w;
            m.flags = flags;
            model->push(p, m);
            x += 1.0f;
        }
        return model;
    };
    const auto count = [&](const MapModelPtr& model, int w_min) {
        KeyframeSubmapProvider provider;
        LocalMapConfig cfg;
        cfg.voxel_resolution = 0.0;
        cfg.w_min = w_min * kT;   // w_min 是格数
        provider.configure(cfg);
        provider.setModel("", model);
        std::vector<float> w;
        return provider.getLocalMap(mkPose(0.0, 0.0), w)->size();
    };
    // 提交点: 8 (刚提交) / 64 (半确认) / 128 (已确认) / 255
    const MapModelPtr commits = mk(VoxelMeta::kNovel, {8.0f * kT, 64.0f * kT, 128.0f * kT, 255.0f * kT});
    EXPECT_EQ(count(commits, 128), 2u) << "w < match_w_min 的提交点不能凭重启进目标";
    EXPECT_EQ(count(commits, 64), 3u) << "门 = 64 (无维护器时的历史值): 只挡 8";
    EXPECT_EQ(count(commits, 0), 3u) << "w_min=0: 提交点也只按历史口径 (w >= 64)";
    // 底图点: 偶尔挨一两张自由票 (w 127) 不能因为重启掉出目标; 侵蚀到 64 以下才算没了
    const MapModelPtr base = mk(0, {8.0f * kT, 63.0f * kT, 64.0f * kT, 127.0f * kT, 128.0f * kT});
    EXPECT_EQ(count(base, 128), 3u) << "底图点不受提交点确认门约束";
}

// ---- 2. 降采样: 几何与 w 同步 (体素内均值) ----
TEST(WChannel, DownsampleKeepsWAlignedPerVoxel) {
    CloudType::Ptr in(new CloudType());
    in->push_back(mkPt(0.01f, 0.01f, 0.01f));
    in->push_back(mkPt(0.02f, 0.02f, 0.02f));
    in->push_back(mkPt(0.51f, 0.51f, 0.51f));
    std::vector<float> w{100.0f * kT, 200.0f * kT, 40.0f * kT};
    std::vector<float> out_w;
    CloudType::Ptr out = downsampleCloudWithWeights(in, w, 0.2, out_w);
    ASSERT_EQ(out->size(), 2u);
    ASSERT_EQ(out_w.size(), out->size());
    float a = out_w[0], b = out_w[1];
    if (a > b) std::swap(a, b);
    EXPECT_NEAR(a, 40.0f * kT, 1e-6f);
    EXPECT_NEAR(b, 150.0f * kT, 1e-6f);   // (100+200)/2
}

// ---- 3. 判死剔除: 点与 w 同步剔除, 不错位 ----
TEST(WChannel, DeadBaseFilterKeepsWAligned) {
    CloudType::Ptr c(new CloudType());
    c->push_back(mkPt(0.1f, 0.0f));   // 体素 (0,0,1) @0.3m -> 判死
    c->push_back(mkPt(5.0f, 0.0f));   // 保留
    std::vector<float> w{10.0f * kT, 20.0f * kT};
    IMapMaintainer::DeadSet dead;
    dead.insert(IMapMaintainer::voxelKeyOf(0, 0, 1));
    IMapMaintainer::filterDeadBaseWithW(dead, c, w, 0.3);
    ASSERT_EQ(c->size(), 1u);
    ASSERT_EQ(w.size(), 1u);
    EXPECT_FLOAT_EQ(w[0], 20.0f * kT);     // 权重跟着它自己的点走
    EXPECT_NEAR(c->points[0].x, 5.0f, 1e-4f);
}

// ---- 4. w_support: 只认并行 w; intensity 不再参与 ----
TEST(WChannel, CoverageUsesParallelW) {
    CloudType::Ptr target(new CloudType());
    {
        PointType p = mkPt(0.0f, 0.0f);
        p.intensity = 255.0f;            // 故意把反射率写成 255
        target->push_back(p);
        target->push_back(mkPt(10.0f, 0.0f));
    }
    pcl::KdTreeFLANN<PointType> kd;
    kd.setInputCloud(target);

    CloudType::Ptr scan(new CloudType());
    scan->push_back(mkPt(0.0f, 0.0f));   // 配上 (w=128)
    scan->push_back(mkPt(10.0f, 5.0f));  // 配不上 (最近点 w=128)
    std::vector<float> w{128.0f * kT, 128.0f * kT};
    const Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    const CoverageStats with_w = evaluateCoverage(kd, *scan, T, 0.5, 3000, &w);
    EXPECT_NEAR(with_w.coverage, 0.5, 1e-6);
    EXPECT_NEAR(with_w.w_support, 0.5, 1e-6);   // 128 / (128+128)

    // 不传 w: 未填 (-1), 而不是按 intensity(=255) 猜出 1.0
    const CoverageStats no_w = evaluateCoverage(kd, *scan, T, 0.5, 3000, nullptr);
    EXPECT_NEAR(no_w.coverage, 0.5, 1e-6);
    EXPECT_LT(no_w.w_support, 0.0);
}

// ---- 4b. 变化学习的旁算诊断 (2026-12-27, 任务书 5.2): q_support / stable_coverage 只认旁算通道;
//          目标里没有已学习的点 (ΣQ = 0) 或没有通道时报未知 (-1), 不报 0 ----
TEST(WChannel, CoverageReportsQAndStableCoverage) {
    CloudType::Ptr target(new CloudType());
    target->push_back(mkPt(0.0f, 0.0f));    // 学习锚, Q = 0.8
    target->push_back(mkPt(10.0f, 0.0f));   // 可匹配但不是锚, Q = 0.2
    pcl::KdTreeFLANN<PointType> kd;
    kd.setInputCloud(target);
    CloudType::Ptr scan(new CloudType());
    scan->push_back(mkPt(0.0f, 0.0f));      // 配上锚点
    scan->push_back(mkPt(10.0f, 5.0f));     // 配不上
    std::vector<float> w{128.0f * kT, 128.0f * kT};
    TargetQual qual;
    qual.q = {0.8f, 0.2f};
    qual.anchor = {1u, 0u};
    const Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    const CoverageStats with = evaluateCoverage(kd, *scan, T, 0.5, 3000, &w, &qual);
    EXPECT_NEAR(with.q_support, 0.8, 1e-6);          // 0.8 / (0.8 + 0.2)
    EXPECT_NEAR(with.stable_coverage, 0.5, 1e-6);    // 1 个内点落在锚上 / 2 个参与评估的扫描点
    const CoverageStats no_qual = evaluateCoverage(kd, *scan, T, 0.5, 3000, &w, nullptr);
    EXPECT_LT(no_qual.q_support, 0.0);
    EXPECT_LT(no_qual.stable_coverage, 0.0);
    TargetQual unlearned;                             // 没有已学习的点: ΣQ = 0
    unlearned.q = {0.0f, 0.0f};
    unlearned.anchor = {0u, 0u};
    const CoverageStats none = evaluateCoverage(kd, *scan, T, 0.5, 3000, &w, &unlearned);
    EXPECT_LT(none.q_support, 0.0);
    EXPECT_LT(none.stable_coverage, 0.0);
    EXPECT_NEAR(none.w_support, 0.5, 1e-6);           // 原 W 支撑率不受影响
}

// ---- 6. 资格下降 (2026-12-27, 任务书第 6 节): 退出匹配的点从局部地图里消失, 其余点的 w 下标不错位 ----
TEST(WChannel, KeyframeProviderKeepsNormalsAndDoesNotEraseAcrossVoxelBoundaries) {
    auto model = std::make_shared<MapModel>();
    auto a = mkPt(1.19f, .2f), b = mkPt(1.21f, .2f);
    a.normal_x = b.normal_y = 1.f;
    model->push(a, 1.f);
    model->push(b, 1.f);
    KeyframeSubmapProvider provider;
    LocalMapConfig cfg;
    cfg.voxel_resolution = .3;
    provider.configure(cfg);
    provider.setModel("", model);
    auto cloud = provider.getLocalMap(mkPose(0, 0));
    ASSERT_EQ(cloud->size(), 2u);
    provider.removeWorldPoint(a.x, a.y, a.z, .3);
    cloud = provider.getLocalMap(mkPose(0, 0));
    ASSERT_EQ(cloud->size(), 1u);
    EXPECT_NEAR(cloud->front().normal_y, 1.f, .01f);
}

TEST(WChannel, DeletedBinDoesNotReturnViaAnotherKeyframeOrAfterRestart) {
    KeyframeSubmapProvider provider;
    LocalMapConfig cfg;
    cfg.voxel_resolution = 0;
    provider.configure(cfg);
    provider.setWorkingVoxel(.3);
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(1.f,0.f), .8f);
    provider.setModel("",model);
    LocalKeyframe k;
    k.pose = mkPose(0,0);
    k.cloud.reset(new CloudType);
    k.cloud->push_back(mkPt(1.f,0.f));
    k.cloud->push_back(mkPt(2.f,0.f)); // deleted before restart
    provider.setKeyframes({k,k});
    auto cloud = provider.getLocalMap(k.pose);
    ASSERT_EQ(cloud->size(),2u);
    for (const auto& p : cloud->points) EXPECT_FLOAT_EQ(p.x,1.f);
    provider.removeWorldPoint(1.f,0.f,.5f,.3);
    EXPECT_TRUE(provider.getLocalMap(k.pose)->empty());
    auto fresh = mkPt(1.1f,0.f);
    fresh.normal_y = 1.f;
    provider.upsertWorldPoint(fresh,.9f,.3);
    provider.upsertWorldPoint(fresh,.9f,.3);
    cloud = provider.getLocalMap(k.pose);
    ASSERT_EQ(cloud->size(),1u);
    EXPECT_FLOAT_EQ(cloud->front().x,1.1f);
    EXPECT_FLOAT_EQ(cloud->front().normal_y,1.f);
}

TEST(WChannel, RemovedWorldPointLeavesTheLocalMap) {
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(0.0f, 0.0f), VoxelMeta{0, 128.0f * kT, 0.5f});
    model->push(mkPt(1.0f, 0.0f), VoxelMeta{0, 128.0f * kT, 0.5f});
    KeyframeSubmapProvider provider;
    LocalMapConfig cfg;
    cfg.voxel_resolution = 0.0;
    cfg.radius = 60.0;
    cfg.max_keyframes = 5;
    provider.configure(cfg);
    provider.setModel("", model);
    {
        std::vector<float> w0;
        provider.getLocalMap(mkPose(0.0, 0.0), w0);   // 兜底虚拟关键帧在第一次查询时才建; 之后才能往上加
    }
    provider.addWorldPoint(2.0f, 0.0f, 0.0f, 100.0f * kT);    // 升格的新结构
    std::vector<float> w;
    auto local = provider.getLocalMap(mkPose(0.0, 0.0), w);
    ASSERT_EQ(local->size(), 3u);
    ASSERT_EQ(w.size(), 3u);
    int n2 = 0;
    for (size_t i = 0; i < local->size(); ++i)
        if (std::fabs(local->points[i].x - 2.0f) < 1e-3f) {
            ++n2;
            EXPECT_FLOAT_EQ(w[i], 100.0f * kT);
        }
    EXPECT_EQ(n2, 1);

    provider.removeWorldPoint(2.0f, 0.0f, 0.0f, 0.3);        // 退出匹配
    local = provider.getLocalMap(mkPose(0.0, 0.0), w);
    ASSERT_EQ(local->size(), 2u);
    ASSERT_EQ(w.size(), 2u);
    for (size_t i = 0; i < local->size(); ++i) {
        EXPECT_TRUE(std::fabs(local->points[i].x) < 1e-4f || std::fabs(local->points[i].x - 1.0f) < 1e-4f);
        EXPECT_FLOAT_EQ(w[i], 128.0f * kT);
    }
}

// ---- 5. 弱观测 != 丢定位 ----
// 2026-12-04: 内点数不再参与健康判定. 一帧低分扫描只要被接收判据认可 (ICP 明显更优, 或预测
// 位姿本身已被地图解释并通过新息检验), 就是可用证据; 点数只保留匹配器 "够不够解算" 的下限.
// 实测 (remap_20261203 轿厢): 内点 83~147, 上限正好卡在旧的 150 下面, 位姿稳在 6cm 却被判丢.
TEST(WChannel, WeakCoverageAcceptedIsNotLost) {
    FrameHealthInput h;
    h.converged = true;
    h.fitness = 0.42;      // 2026-12-02 15:45 实机: 底图稀疏段
    h.accepted = true;     // mode=1 仲裁通过
    h.inliers = 812;
    EXPECT_FALSE(frameHardUnhealthy(h, 0.60));

    h.accepted = false;    // 没被接受 -> 仍是"没有可用证据"
    EXPECT_TRUE(frameHardUnhealthy(h, 0.60));

    h.accepted = true;
    h.inliers = 40;        // 点少不再单独否决: 是否可用由接收判据决定 (2026-12-04)
    EXPECT_FALSE(frameHardUnhealthy(h, 0.60));

    h.inliers = 900;
    h.fitness = 0.90;      // 覆盖率够 -> 不归"覆盖率不健康"
    h.accepted = false;
    EXPECT_FALSE(frameHardUnhealthy(h, 0.60));

    h.converged = false;   // 没收敛 -> 硬不健康
    EXPECT_TRUE(frameHardUnhealthy(h, 0.60));
}

// 长走廊退化段: 匹配仍收敛/无分歧时, 低覆盖率 coast 耐心按倍数放大 (默认 3x).
// 防止底图稀疏段连续 30 帧低覆盖率在末尾误判 LOST, 触发有界恢复跳到 8~12m 别名.
TEST(WChannel, CorridorCoastExtendsLostPatience) {
    EXPECT_EQ(30, effectiveLostPatience(30, false, 3.0));
    EXPECT_EQ(90, effectiveLostPatience(30, true, 3.0));
    EXPECT_EQ(30, effectiveLostPatience(30, true, 1.0));
    EXPECT_EQ(30, effectiveLostPatience(30, true, 0.0));
    EXPECT_EQ(30, effectiveLostPatience(30, true, std::nan("")));
    EXPECT_EQ(1, effectiveLostPatience(0, false, 3.0));
    EXPECT_EQ(3, effectiveLostPatience(0, true, 3.0));
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
