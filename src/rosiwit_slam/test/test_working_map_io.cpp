// test/test_working_map_io.cpp
//
// 工作图读写层契约 (2026-11-30):
//   1. 新格式 round-trip: points(intensity=反射率) + meta[i].w/flags 原样返回
//   2. 旧格式 (intensity 当 w) 自动识别: legacy=true, w=intensity, intensity 归零
//   3. meta 与 points 长度不一致时拒绝写盘

#include <gtest/gtest.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdio>
#include <string>
#include <vector>

#include "algorithms/map_store/working_map_io.h"

namespace {

std::string tmpPath(const char* name) {
    return std::string("/tmp/rosiwit_test_") + name + ".pcd";
}

rosiwit_slam::CloudType makeCloud() {
    rosiwit_slam::CloudType c;
    for (int i = 0; i < 3; ++i) {
        rosiwit_slam::PointType p;
        p.x = static_cast<float>(i);
        p.y = static_cast<float>(i) * 2.0f;
        p.z = 1.0f + static_cast<float>(i);
        p.intensity = 30.0f + static_cast<float>(i);   // 反射率
        p.normal_x = 0.1f;
        p.normal_y = 0.2f;
        p.normal_z = 0.97f;
        p.curvature = 0.05f;
        c.push_back(p);
    }
    return c;
}

}  // namespace

TEST(WorkingMapIo, NewFormatRoundTrip) {
    const auto cloud = makeCloud();
    std::vector<rosiwit_slam::VoxelMeta> meta(cloud.size());
    meta[0].w = 128.0f; meta[0].flags = 1;
    meta[1].w = 64.5f;  meta[1].flags = 0;
    meta[2].w = 0.0f;   meta[2].flags = 2;

    const std::string path = tmpPath("new");
    ASSERT_TRUE(rosiwit_slam::saveWorkingMap(path, cloud, meta));

    rosiwit_slam::CloudType loaded;
    std::vector<rosiwit_slam::VoxelMeta> loaded_meta;
    rosiwit_slam::WorkingMapLoadResult info;
    ASSERT_TRUE(rosiwit_slam::loadWorkingMap(path, loaded, loaded_meta, &info));

    EXPECT_FALSE(info.legacy);
    ASSERT_EQ(loaded.size(), cloud.size());
    ASSERT_EQ(loaded_meta.size(), cloud.size());
    for (size_t i = 0; i < cloud.size(); ++i) {
        EXPECT_FLOAT_EQ(loaded.points[i].x, cloud.points[i].x);
        EXPECT_FLOAT_EQ(loaded.points[i].z, cloud.points[i].z);
        // intensity 是反射率, 必须原样保留
        EXPECT_FLOAT_EQ(loaded.points[i].intensity, cloud.points[i].intensity);
        EXPECT_FLOAT_EQ(loaded_meta[i].w, meta[i].w);
        EXPECT_EQ(loaded_meta[i].flags, meta[i].flags);
    }
    std::remove(path.c_str());
}

TEST(WorkingMapIo, LegacyFormatDetected) {
    // 旧格式: 只有标准字段, intensity 承载 w
    pcl::PointCloud<pcl::PointXYZINormal> old;
    for (int i = 0; i < 2; ++i) {
        pcl::PointXYZINormal p;
        p.x = static_cast<float>(i);
        p.y = 0.0f;
        p.z = 0.0f;
        p.intensity = (i == 0) ? 128.0f : 8.0f;   // = w
        old.push_back(p);
    }
    const std::string path = tmpPath("legacy");
    ASSERT_EQ(pcl::io::savePCDFileBinary(path, old), 0);

    rosiwit_slam::CloudType loaded;
    std::vector<rosiwit_slam::VoxelMeta> meta;
    rosiwit_slam::WorkingMapLoadResult info;
    ASSERT_TRUE(rosiwit_slam::loadWorkingMap(path, loaded, meta, &info));

    EXPECT_TRUE(info.legacy);
    ASSERT_EQ(meta.size(), 2u);
    EXPECT_FLOAT_EQ(meta[0].w, 128.0f);
    EXPECT_FLOAT_EQ(meta[1].w, 8.0f);
    // 反射率不可恢复 -> 归零, 不能把 w 留在 intensity 里
    for (const auto& p : loaded.points) EXPECT_FLOAT_EQ(p.intensity, 0.0f);
    std::remove(path.c_str());
}

TEST(WorkingMapIo, RefusesMismatchedMeta) {
    const auto cloud = makeCloud();
    std::vector<rosiwit_slam::VoxelMeta> meta(cloud.size() - 1);   // 故意少一条
    EXPECT_FALSE(rosiwit_slam::saveWorkingMap(tmpPath("bad"), cloud, meta));
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
