// test/test_map_model.cpp
//
// MapModel 契约 (2026-11-30): 点云 + 下标对齐元数据, w 与 intensity 解耦。
//   1. push() 保持 points/meta 等长 (不存在"有点没 w"的中间态)
//   2. syncMeta() 补齐/截断到 points 长度
//   3. toWeightedCloud() 是派生视图: intensity=w, 不改本模型 (反射率仍在本模型里)
//   4. save()/load() 往返: 反射率留在 intensity, w/flags 留在 meta
//   5. filterMinWeight() 只保留 w >= 阈值的点
//   6. points/meta 长度不一致时拒绝写盘

#include <gtest/gtest.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdio>
#include <cstddef>
#include <string>

#include "slam_core/map_evidence.h"
#include "slam_core/map_model.h"
#include "algorithms/map_store/working_map_io.h"

namespace {

// W 的公开刻度是 0～1；下面写的是格数（旧刻度），乘一格换算。期望值里的格数与归一化之前完全相同。
constexpr float kT = rosiwit_slam::map_evidence::kTickUnit;

std::string tmpPath(const char* name) {
    return std::string("/tmp/rosiwit_model_") + name + ".pcd";
}

rosiwit_slam::PointType mkPoint(float x, float intensity) {
    rosiwit_slam::PointType p;
    p.x = x;
    p.y = 2.0f * x;
    p.z = 1.0f;
    p.intensity = intensity;   // 反射率
    p.normal_z = 0.9f;
    p.curvature = 0.01f;
    return p;
}

}  // namespace

TEST(MapModel, SpatialHashIsNotVoxelIdentity) {
    rosiwit_slam::MapModel m;
    auto p = mkPoint(58.95f, 1.f);
    p.y = 4.95f; p.z = .45f;
    m.push(p, 1.f);
    p.x = 57.15f; p.y = 1.65f; p.z = .75f;
    m.push(p, .5f);
    auto ds = m.downsampleVoxel(.3f);
    ASSERT_EQ(ds->size(), 2u);
    EXPECT_EQ(ds->meta[1].w, .5f);
}

TEST(MapModel, PushKeepsAlignment) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 30.0f), 128.0f * kT);
    m.push(mkPoint(1.0f, 40.0f), 64.0f * kT);
    EXPECT_EQ(m.size(), 2u);
    EXPECT_TRUE(m.aligned());
    EXPECT_FLOAT_EQ(m.points->points[0].intensity, 30.0f);   // 反射率没被 w 覆盖
    EXPECT_FLOAT_EQ(m.meta[0].w, 128.0f * kT);
    EXPECT_FLOAT_EQ(m.meta[1].w, 64.0f * kT);
}

TEST(MapModel, SyncMetaPadsAndTruncates) {
    rosiwit_slam::MapModel m;
    m.points->push_back(mkPoint(0.0f, 10.0f));
    m.points->push_back(mkPoint(1.0f, 11.0f));
    m.points->push_back(mkPoint(2.0f, 12.0f));
    m.meta.resize(1);                       // 故意短一条
    rosiwit_slam::VoxelMeta fill;
    fill.w = 7.0f;
    m.syncMeta(fill);
    ASSERT_EQ(m.meta.size(), 3u);
    EXPECT_FLOAT_EQ(m.meta[1].w, 7.0f);
    EXPECT_FLOAT_EQ(m.meta[2].w, 7.0f);

    m.meta.resize(5);                       // 故意长两条
    m.syncMeta();
    EXPECT_EQ(m.meta.size(), 3u);
    EXPECT_TRUE(m.aligned());
}

TEST(MapModel, WeightedCloudIsDerivedView) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 30.0f), 128.0f * kT);
    m.push(mkPoint(1.0f, 40.0f), 0.0f);

    rosiwit_slam::CloudType::Ptr view = m.toWeightedCloud();
    ASSERT_EQ(view->size(), 2u);
    EXPECT_FLOAT_EQ(view->points[0].intensity, 128.0f);   // 视图里 intensity = w
    EXPECT_FLOAT_EQ(view->points[1].intensity, 0.0f);
    // 本模型不动: 反射率还在, w 还在
    EXPECT_FLOAT_EQ(m.points->points[0].intensity, 30.0f);
    EXPECT_FLOAT_EQ(m.meta[0].w, 128.0f * kT);
}

TEST(MapModel, SaveLoadRoundTrip) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 30.0f), 128.5f * kT);
    m.push(mkPoint(1.0f, 41.25f), 12.0f * kT);
    m.push(mkPoint(2.0f, 0.0f), 255.0f * kT);
    // 标志往返: 取一个不含 kDead 的组合 (带 kDead 的记录读入时剔除, 见 test_working_map_io)
    const std::uint8_t kFlags = static_cast<std::uint8_t>(rosiwit_slam::VoxelMeta::kStatic |
                                                          rosiwit_slam::VoxelMeta::kNovel);
    m.meta[2].flags = kFlags;
    m.meta[0].v = 0.25f;                    // 变化率随文件往返
    m.meta[0].flags = static_cast<std::uint8_t>(rosiwit_slam::VoxelMeta::kNovel |
                                                 rosiwit_slam::VoxelMeta::kOccConfirmed);

    const std::string path = tmpPath("roundtrip");
    ASSERT_TRUE(m.save(path));

    rosiwit_slam::MapModel back;
    rosiwit_slam::WorkingMapLoadResult info;
    ASSERT_TRUE(back.load(path, &info));
    EXPECT_FALSE(info.legacy);
    EXPECT_EQ(info.format, rosiwit_slam::WorkingMapFormat::U2);   // 生产 writer 只写 U2
    EXPECT_FALSE(info.needs_rewrite);
    ASSERT_EQ(back.size(), 3u);
    EXPECT_TRUE(back.aligned());
    EXPECT_FLOAT_EQ(back.points->points[1].intensity, 41.25f);   // 反射率
    EXPECT_FLOAT_EQ(back.meta[1].w, 12.0f * kT);                      // w 是 float, 不掉精度
    EXPECT_FLOAT_EQ(back.meta[0].w, 128.5f * kT);
    EXPECT_EQ(back.meta[2].flags, kFlags);
    EXPECT_FLOAT_EQ(back.meta[0].v, 0.25f);
    EXPECT_EQ(back.meta[0].flags, static_cast<std::uint8_t>(rosiwit_slam::VoxelMeta::kNovel |
                                                              rosiwit_slam::VoxelMeta::kOccConfirmed));
    EXPECT_FLOAT_EQ(back.meta[1].v, 0.5f);   // 没有设置过的点保持未知
    std::remove(path.c_str());
}

TEST(MapModel, FilterMinWeight) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 1.0f), 8.0f * kT);
    m.push(mkPoint(1.0f, 1.0f), 64.0f * kT);
    m.push(mkPoint(2.0f, 1.0f), 128.0f * kT);

    auto kept = m.filterMinWeight(64.0f * kT);
    ASSERT_EQ(kept->size(), 2u);
    EXPECT_FLOAT_EQ(kept->meta[0].w, 64.0f * kT);
    EXPECT_FLOAT_EQ(kept->meta[1].w, 128.0f * kT);
    EXPECT_EQ(m.size(), 3u);   // 原模型不动
}

TEST(MapModel, RefusesUnalignedSave) {
    rosiwit_slam::MapModel m;
    m.points->push_back(mkPoint(0.0f, 1.0f));
    m.points->push_back(mkPoint(1.0f, 1.0f));
    m.meta.resize(1);
    EXPECT_FALSE(m.save(tmpPath("unaligned")));
}

// ---- 变化率 v 与占空状态位（任务书 2.1）。字段顺序是 flags、w、v（用户定）：状态位在前，
// 分数依次排在后面，以后再增加分数直接追加到末尾 ----
TEST(MapModel, VoxelDefaultsAndAggregateOrder) {
    using rosiwit_slam::VoxelMeta;
    VoxelMeta m;
    EXPECT_EQ(m.flags, 0);
    EXPECT_FLOAT_EQ(m.w, 0.0f);     // 未播种占位；可信底图由 seedFreshMap 显式初始化
    EXPECT_FLOAT_EQ(m.v, 0.5f);     // 是否已知由 flags 的状态位判断，值本身是 0.5

    const VoxelMeta a{VoxelMeta::kNovel, 0.5f, 0.25f};   // 带值的聚合初始化按 flags、w、v 解释
    EXPECT_EQ(a.flags, VoxelMeta::kNovel);
    EXPECT_FLOAT_EQ(a.w, 0.5f);
    EXPECT_FLOAT_EQ(a.v, 0.25f);

    // 状态位在最前，两个分数紧挨着排在它后面
    EXPECT_LT(offsetof(VoxelMeta, flags), offsetof(VoxelMeta, w));
    EXPECT_EQ(offsetof(VoxelMeta, v), offsetof(VoxelMeta, w) + sizeof(float));

    EXPECT_EQ(VoxelMeta::kOccUnknown, 0x00);
    EXPECT_EQ(VoxelMeta::kOccEmpty, 0x10);
    EXPECT_EQ(VoxelMeta::kOccOccupied, 0x20);
    EXPECT_EQ(VoxelMeta::kOccConfirmed, 0x30);
    EXPECT_EQ(VoxelMeta::kOccStateMask, 0x30);
    EXPECT_EQ(VoxelMeta::kVolatile, 0x40);
    // 新位不与原有位重叠
    const uint8_t legacy = VoxelMeta::kStatic | VoxelMeta::kDead | VoxelMeta::kDynamic | VoxelMeta::kNovel |
                           VoxelMeta::kDrop;
    EXPECT_EQ(static_cast<uint8_t>((VoxelMeta::kOccStateMask | VoxelMeta::kVolatile) & legacy), 0);
}

TEST(MapModel, CloneDownsampleSuppressCarryV) {
    using rosiwit_slam::VoxelMeta;
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 1.0f), 128.0f * kT);
    m.push(mkPoint(0.01f, 1.0f), 8.0f * kT);      // 与上一点同体素（相差 0.01 m）
    m.push(mkPoint(2.0f, 1.0f), 64.0f * kT);
    m.meta[0].v = 0.25f;
    m.meta[0].flags = VoxelMeta::kOccConfirmed;
    m.meta[1].v = 0.75f;
    m.meta[2].v = 0.125f;
    m.meta[2].flags = static_cast<uint8_t>(VoxelMeta::kVolatile | VoxelMeta::kOccEmpty);

    const auto c = m.clone();
    ASSERT_EQ(c->size(), 3u);
    EXPECT_FLOAT_EQ(c->meta[0].v, 0.25f);
    EXPECT_EQ(c->meta[0].flags, VoxelMeta::kOccConfirmed);
    EXPECT_FLOAT_EQ(c->meta[1].v, 0.75f);
    EXPECT_FLOAT_EQ(c->meta[2].v, 0.125f);
    EXPECT_EQ(c->meta[2].flags, static_cast<uint8_t>(VoxelMeta::kVolatile | VoxelMeta::kOccEmpty));

    const auto d = m.downsampleVoxel(0.3f);
    ASSERT_EQ(d->size(), 2u);               // 同体素只留第一个点，带着它的 v
    EXPECT_FLOAT_EQ(d->meta[0].v, 0.25f);
    EXPECT_EQ(d->meta[0].flags, VoxelMeta::kOccConfirmed);
    EXPECT_FLOAT_EQ(d->meta[1].v, 0.125f);

    rosiwit_slam::CloudType overlay;        // 压掉 x = 2 的点
    overlay.push_back(mkPoint(2.0f, 1.0f));
    m.suppressNear(overlay, 0.1);
    ASSERT_EQ(m.size(), 2u);
    EXPECT_TRUE(m.aligned());
    EXPECT_FLOAT_EQ(m.meta[1].v, 0.75f);    // 点与元数据同序搬迁
}

// 载图门的第三档（任务书 5.2；P3）：apply 下带 kVolatile 的点不进匹配目标，off / observe 下照旧。
// 判据本身在证据内核里（test_map_evidence 的 MapEligibility.*），这里只钉住 MapModel 这一层透传了开关。
TEST(MapModel, MatchableHonoursVolatileIsolation) {
    using rosiwit_slam::VoxelMeta;
    VoxelMeta base;
    base.w = 128.0f * kT;
    base.flags = static_cast<uint8_t>(VoxelMeta::kStatic | VoxelMeta::kVolatile);
    EXPECT_TRUE(rosiwit_slam::mapPointMatchable(base, 128.0f * kT));
    EXPECT_TRUE(rosiwit_slam::mapPointMatchable(base, 128.0f * kT, false));
    EXPECT_FALSE(rosiwit_slam::mapPointMatchable(base, 128.0f * kT, true));

    VoxelMeta novel;
    novel.w = 120.0f * kT;
    novel.flags = VoxelMeta::kNovel;
    EXPECT_FALSE(rosiwit_slam::mapPointMatchable(novel, 128.0f * kT, true));
    EXPECT_TRUE(rosiwit_slam::mapPointMatchable(novel, 0.0f, true));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
