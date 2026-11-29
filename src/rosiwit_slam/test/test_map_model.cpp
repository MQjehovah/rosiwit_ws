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
#include <string>

#include "slam_core/map_model.h"
#include "algorithms/map_store/working_map_io.h"

namespace {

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

TEST(MapModel, PushKeepsAlignment) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 30.0f), 128.0f);
    m.push(mkPoint(1.0f, 40.0f), 64.0f);
    EXPECT_EQ(m.size(), 2u);
    EXPECT_TRUE(m.aligned());
    EXPECT_FLOAT_EQ(m.points->points[0].intensity, 30.0f);   // 反射率没被 w 覆盖
    EXPECT_FLOAT_EQ(m.meta[0].w, 128.0f);
    EXPECT_FLOAT_EQ(m.meta[1].w, 64.0f);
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
    m.push(mkPoint(0.0f, 30.0f), 128.0f);
    m.push(mkPoint(1.0f, 40.0f), 0.0f);

    rosiwit_slam::CloudType::Ptr view = m.toWeightedCloud();
    ASSERT_EQ(view->size(), 2u);
    EXPECT_FLOAT_EQ(view->points[0].intensity, 128.0f);   // 视图里 intensity = w
    EXPECT_FLOAT_EQ(view->points[1].intensity, 0.0f);
    // 本模型不动: 反射率还在, w 还在
    EXPECT_FLOAT_EQ(m.points->points[0].intensity, 30.0f);
    EXPECT_FLOAT_EQ(m.meta[0].w, 128.0f);
}

TEST(MapModel, SaveLoadRoundTrip) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 30.0f), 128.5f);
    m.push(mkPoint(1.0f, 41.25f), 12.0f);
    m.push(mkPoint(2.0f, 0.0f), 255.0f);
    m.meta[2].flags = 3;

    const std::string path = tmpPath("roundtrip");
    ASSERT_TRUE(m.save(path));

    rosiwit_slam::MapModel back;
    bool legacy = true;
    ASSERT_TRUE(back.load(path, &legacy));
    EXPECT_FALSE(legacy);
    ASSERT_EQ(back.size(), 3u);
    EXPECT_TRUE(back.aligned());
    EXPECT_FLOAT_EQ(back.points->points[1].intensity, 41.25f);   // 反射率
    EXPECT_FLOAT_EQ(back.meta[1].w, 12.0f);                      // w 是 float, 不掉精度
    EXPECT_FLOAT_EQ(back.meta[0].w, 128.5f);
    EXPECT_EQ(back.meta[2].flags, 3);
    std::remove(path.c_str());
}

TEST(MapModel, FilterMinWeight) {
    rosiwit_slam::MapModel m;
    m.push(mkPoint(0.0f, 1.0f), 8.0f);
    m.push(mkPoint(1.0f, 1.0f), 64.0f);
    m.push(mkPoint(2.0f, 1.0f), 128.0f);

    auto kept = m.filterMinWeight(64.0f);
    ASSERT_EQ(kept->size(), 2u);
    EXPECT_FLOAT_EQ(kept->meta[0].w, 64.0f);
    EXPECT_FLOAT_EQ(kept->meta[1].w, 128.0f);
    EXPECT_EQ(m.size(), 3u);   // 原模型不动
}

TEST(MapModel, RefusesUnalignedSave) {
    rosiwit_slam::MapModel m;
    m.points->push_back(mkPoint(0.0f, 1.0f));
    m.points->push_back(mkPoint(1.0f, 1.0f));
    m.meta.resize(1);
    EXPECT_FALSE(m.save(tmpPath("unaligned")));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
