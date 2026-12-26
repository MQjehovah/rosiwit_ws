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
#include "slam_core/map_evidence.h"
#include "legacy_working_map_fixture.h"

namespace {

// W 的公开刻度是 0～1；下面写的是格数（旧刻度），乘一格换算。
constexpr float kT = rosiwit_slam::map_evidence::kTickUnit;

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
    EXPECT_FLOAT_EQ(meta[0].w, 128.0f * kT);   // 旧刻度的 128 -> 128/255
    EXPECT_FLOAT_EQ(meta[1].w, 8.0f * kT);
    // 反射率不可恢复 -> 归零, 不能把 w 留在 intensity 里
    for (const auto& p : loaded.points) EXPECT_FLOAT_EQ(p.intensity, 0.0f);
    std::remove(path.c_str());
}

TEST(WorkingMapIo, RefusesMismatchedMeta) {
    const auto cloud = makeCloud();
    std::vector<rosiwit_slam::VoxelMeta> meta(cloud.size() - 1);   // 故意少一条
    EXPECT_FALSE(rosiwit_slam::saveWorkingMap(tmpPath("bad"), cloud, meta));
}

// ---- 旧格式夹具：独立写入的旧文件读进来是什么样 ----
// 旧文件里的 W 是 0～255 刻度，读入后换算成 0～1：旧图里的 1 是 1/255，不是满分。
// 任务 5 再把 legacy 换成 format 并补齐 U2 的用例，夹具文件不变。

TEST(WorkingMapIoFixtures, L0ReadByOldLoader) {
    // intensity 就是 W = {0, 1, 128}；其余字段各取不同值，确认读取时没有串位
    const std::vector<legacy_wm_fixture::Pt> pts = {
        {-1.0f, 2.0f, 3.0f, 0.0f, 0.1f, 0.2f, 0.97f, 0.05f},
        {4.0f, 5.0f, 6.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.25f},
        {7.0f, 8.0f, 9.0f, 128.0f, 0.3f, 0.4f, 0.87f, 0.5f}};
    const std::string path = tmpPath("fx_l0");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kL0, pts));

    rosiwit_slam::CloudType loaded;
    std::vector<rosiwit_slam::VoxelMeta> meta;
    rosiwit_slam::WorkingMapLoadResult info;
    ASSERT_TRUE(rosiwit_slam::loadWorkingMap(path, loaded, meta, &info));

    EXPECT_TRUE(info.legacy);
    ASSERT_EQ(meta.size(), 3u);
    EXPECT_FLOAT_EQ(meta[0].w, 0.0f);
    EXPECT_FLOAT_EQ(meta[1].w, 1.0f * kT);      // 旧图里的 1 = 一格
    EXPECT_FLOAT_EQ(meta[2].w, 128.0f * kT);
    EXPECT_EQ(meta[2].flags, 0);
    // 反射率不可恢复：旧程序把它归零，不把 W 留在 intensity 里
    for (const auto& p : loaded.points) EXPECT_FLOAT_EQ(p.intensity, 0.0f);
    // 几何与法向原样：证明夹具的字节布局就是 PCL 的读法
    EXPECT_FLOAT_EQ(loaded.points[2].x, 7.0f);
    EXPECT_FLOAT_EQ(loaded.points[2].z, 9.0f);
    EXPECT_FLOAT_EQ(loaded.points[0].normal_z, 0.97f);
    EXPECT_FLOAT_EQ(loaded.points[1].curvature, 0.25f);
    std::remove(path.c_str());
}

TEST(WorkingMapIoFixtures, L1ReadByOldLoader) {
    // w = {1, 255}（旧刻度），反射率、法向、曲率、flags 都与 W 不同，确认各自原样
    std::vector<legacy_wm_fixture::Pt> pts(2);
    pts[0].x = 1.0f;
    pts[0].w = 1.0f;
    pts[0].intensity = 77.0f;
    pts[0].nz = 1.0f;
    pts[0].curvature = 0.25f;
    pts[0].flags = rosiwit_slam::VoxelMeta::kNovel;
    pts[1].x = 2.0f;
    pts[1].w = 255.0f;
    pts[1].intensity = 200.0f;
    const std::string path = tmpPath("fx_l1");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kL1, pts));

    rosiwit_slam::CloudType loaded;
    std::vector<rosiwit_slam::VoxelMeta> meta;
    rosiwit_slam::WorkingMapLoadResult info;
    ASSERT_TRUE(rosiwit_slam::loadWorkingMap(path, loaded, meta, &info));

    EXPECT_FALSE(info.legacy);
    ASSERT_EQ(meta.size(), 2u);
    EXPECT_FLOAT_EQ(meta[0].w, 1.0f * kT);      // 旧图里的 1 = 一格
    EXPECT_FLOAT_EQ(meta[1].w, 255.0f * kT);    // 旧刻度的满分 = 1.0
    EXPECT_EQ(meta[0].flags, rosiwit_slam::VoxelMeta::kNovel);
    EXPECT_EQ(meta[1].flags, 0);
    EXPECT_FLOAT_EQ(loaded.points[0].intensity, 77.0f);
    EXPECT_FLOAT_EQ(loaded.points[0].normal_z, 1.0f);
    EXPECT_FLOAT_EQ(loaded.points[0].curvature, 0.25f);
    EXPECT_FLOAT_EQ(loaded.points[1].intensity, 200.0f);
    std::remove(path.c_str());
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
