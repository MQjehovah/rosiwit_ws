// test/test_working_map_io.cpp
//
// 工作图文件读写层契约（2026-11-30 建立；2026-12-26 升级到 U2，任务书 3.1）：
//   1. 三代格式按文件头的字段识别：L0（intensity 承载 0～255 的 W）、L1（float w）、
//      U2（w + v + flags + wm_version，版本全为 2）
//   2. L0 / L1 读入时 W 除以 255 并标记待重写；纯读写不取整
//   3. U2 原样往返：W、V、标志和新增状态位
//   4. 认不出的文件（缺字段、类型不符、版本混用、只带部分新字段）拒绝加载，原文件一个字节不变
//   5. U2 里 W 非法：整份拒绝；V 非法：只把这个点降级成未知
//   6. 死亡记录（w<=0、kDead、kDrop）读入时剔除；空的、数量不符的、含非法值的模型拒绝写盘
// 旧格式样本由 legacy_working_map_fixture.h 独立写入，不用生产 writer 自产的文件冒充。

#include <gtest/gtest.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <vector>

#include "algorithms/map_store/working_map_io.h"
#include "slam_core/map_evidence.h"
#include "legacy_working_map_fixture.h"

namespace {

using rosiwit_slam::VoxelMeta;
using legacy_wm_fixture::Field;
using legacy_wm_fixture::Pt;

constexpr float kT = rosiwit_slam::map_evidence::kTickUnit;

std::string tmpPath(const char* name) {
    return std::string("/tmp/rosiwit_test_") + name + ".pcd";
}

std::vector<char> readBytes(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return std::vector<char>(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

struct Loaded {
    rosiwit_slam::CloudType cloud;
    std::vector<VoxelMeta> meta;
    rosiwit_slam::WorkingMapLoadResult info;
    bool ok = false;
};

Loaded load(const std::string& path) {
    Loaded l;
    l.ok = rosiwit_slam::loadWorkingMap(path, l.cloud, l.meta, &l.info);
    return l;
}

bool save(const std::string& path, const std::vector<Pt>& pts, std::string* error = nullptr) {
    rosiwit_slam::MapModel m;
    for (const Pt& p : pts) {
        rosiwit_slam::PointType q;
        q.x = p.x; q.y = p.y; q.z = p.z;
        q.intensity = p.intensity;
        q.normal_x = p.nx; q.normal_y = p.ny; q.normal_z = p.nz;
        q.curvature = p.curvature;
        VoxelMeta vm;
        vm.flags = p.flags;
        vm.w = p.w;      // Pt.w 已经是 0～1
        vm.v = p.v;
        m.push(q, vm);
    }
    return m.save(path, error);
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

const float kNaN = std::numeric_limits<float>::quiet_NaN();

}  // namespace

// ---- 用生产 writer 写出的 U2：活着的点原样往返，死亡记录读入时剔除 ----
TEST(WorkingMapIo, U2RoundTripKeepsLiveRecordsAndCullsDeadOnes) {
    const auto cloud = makeCloud();
    std::vector<VoxelMeta> meta(cloud.size());
    meta[0].w = 128.0f * kT;
    meta[0].flags = VoxelMeta::kStatic | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile;
    meta[0].v = 0.25f;
    meta[1].w = 64.5f * kT;                 // 非整数格：原样保留
    meta[1].flags = VoxelMeta::kNovel;
    meta[1].v = 0.75f;
    meta[2].w = 0.0f;                       // 死亡记录：读入时剔除，不复活
    meta[2].flags = VoxelMeta::kDead;

    const std::string path = tmpPath("u2");
    ASSERT_TRUE(rosiwit_slam::saveWorkingMap(path, cloud, meta));

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.info.format, rosiwit_slam::WorkingMapFormat::U2);
    EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Ok);
    EXPECT_FALSE(l.info.legacy);
    EXPECT_FALSE(l.info.needs_rewrite);
    EXPECT_EQ(l.info.points, 3u);
    EXPECT_EQ(l.info.finite, 3u);
    EXPECT_EQ(l.info.bad_v, 0u);
    ASSERT_EQ(l.info.kept, 2u);
    ASSERT_EQ(l.cloud.size(), 2u);
    ASSERT_EQ(l.meta.size(), 2u);
    for (size_t i = 0; i < 2; ++i) {
        EXPECT_FLOAT_EQ(l.cloud.points[i].x, cloud.points[i].x);
        EXPECT_FLOAT_EQ(l.cloud.points[i].intensity, cloud.points[i].intensity);   // 反射率
        EXPECT_FLOAT_EQ(l.cloud.points[i].normal_z, cloud.points[i].normal_z);
        EXPECT_FLOAT_EQ(l.meta[i].w, meta[i].w);
        EXPECT_EQ(l.meta[i].flags, meta[i].flags);
        EXPECT_FLOAT_EQ(l.meta[i].v, meta[i].v);
    }
    std::remove(path.c_str());
}

// ---- 用 PCL 写出的旧格式（只有标准字段，intensity 当 W）----
TEST(WorkingMapIo, LegacyFormatDetected) {
    pcl::PointCloud<pcl::PointXYZINormal> old;
    for (int i = 0; i < 2; ++i) {
        pcl::PointXYZINormal p;
        p.x = static_cast<float>(i);
        p.intensity = (i == 0) ? 128.0f : 8.0f;   // = w（旧刻度）
        old.push_back(p);
    }
    const std::string path = tmpPath("legacy");
    ASSERT_EQ(pcl::io::savePCDFileBinary(path, old), 0);

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_TRUE(l.info.legacy);
    EXPECT_EQ(l.info.format, rosiwit_slam::WorkingMapFormat::IntensityWeight);
    EXPECT_TRUE(l.info.needs_rewrite);           // 下一个允许保存的时间点升级成 U2
    ASSERT_EQ(l.meta.size(), 2u);
    EXPECT_FLOAT_EQ(l.meta[0].w, 128.0f * kT);
    EXPECT_FLOAT_EQ(l.meta[1].w, 8.0f * kT);
    // 反射率不可恢复 -> 归零，不能把 w 留在 intensity 里
    for (const auto& p : l.cloud.points) EXPECT_FLOAT_EQ(p.intensity, 0.0f);
    std::remove(path.c_str());
}

TEST(WorkingMapIo, RefusesMismatchedMeta) {
    const auto cloud = makeCloud();
    std::vector<VoxelMeta> meta(cloud.size() - 1);   // 故意少一条
    EXPECT_FALSE(rosiwit_slam::saveWorkingMap(tmpPath("bad"), cloud, meta));
}

// =================  T04：三代格式的读法  =================

// 旧图里的 1 是一格（1/255），不是满分。反射率不可恢复，不伪造。
TEST(WorkingMapIoU2, L0OneBecomesOneTick) {
    const std::vector<Pt> pts = {
        [] { Pt p; p.x = 1; p.intensity = 1.0f; p.nz = 0.97f; p.curvature = 0.05f; return p; }(),
        [] { Pt p; p.x = 2; p.y = 5; p.z = 6; p.intensity = 128.0f; p.nx = 0.3f; p.ny = 0.4f; return p; }(),
        [] { Pt p; p.x = 7; p.intensity = 255.0f; return p; }()};
    const std::string path = tmpPath("fx_l0");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kL0, pts));

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.info.format, rosiwit_slam::WorkingMapFormat::IntensityWeight);
    EXPECT_TRUE(l.info.legacy);
    EXPECT_TRUE(l.info.needs_rewrite);
    EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Ok);
    ASSERT_EQ(l.meta.size(), 3u);
    EXPECT_FLOAT_EQ(l.meta[0].w, 1.0f * kT);
    EXPECT_FLOAT_EQ(l.meta[1].w, 128.0f * kT);
    EXPECT_FLOAT_EQ(l.meta[2].w, 1.0f);
    for (const auto& vm : l.meta) {
        EXPECT_EQ(vm.flags, 0);
        EXPECT_FLOAT_EQ(vm.v, 0.5f);
    }
    for (const auto& p : l.cloud.points) EXPECT_FLOAT_EQ(p.intensity, 0.0f);   // 不伪造反射率
    // 几何、法向、曲率原样：夹具的字节布局就是 PCL 的读法
    EXPECT_FLOAT_EQ(l.cloud.points[1].x, 2.0f);
    EXPECT_FLOAT_EQ(l.cloud.points[1].y, 5.0f);
    EXPECT_FLOAT_EQ(l.cloud.points[1].z, 6.0f);
    EXPECT_FLOAT_EQ(l.cloud.points[0].normal_z, 0.97f);
    EXPECT_FLOAT_EQ(l.cloud.points[0].curvature, 0.05f);
    EXPECT_FLOAT_EQ(l.cloud.points[1].normal_x, 0.3f);
    EXPECT_FLOAT_EQ(l.cloud.points[1].normal_y, 0.4f);
    std::remove(path.c_str());
}

// L1：W 除一次 255；反射率、法向和来源标志保持；新增的状态位清零。
TEST(WorkingMapIoU2, L1OneBecomesOneTickAndKeepsTheRest) {
    std::vector<Pt> pts(2);
    pts[0].x = 1;
    pts[0].w = 1.0f;
    pts[0].intensity = 77.0f;
    pts[0].nz = 1.0f;
    pts[0].curvature = 0.25f;
    pts[0].flags = static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kVolatile | VoxelMeta::kOccConfirmed);
    pts[1].x = 2;
    pts[1].w = 255.0f;
    pts[1].intensity = 200.0f;
    const std::string path = tmpPath("fx_l1");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kL1, pts));

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.info.format, rosiwit_slam::WorkingMapFormat::FloatW);
    EXPECT_FALSE(l.info.legacy);
    EXPECT_TRUE(l.info.needs_rewrite);
    ASSERT_EQ(l.meta.size(), 2u);
    EXPECT_FLOAT_EQ(l.meta[0].w, 1.0f * kT);
    EXPECT_FLOAT_EQ(l.meta[1].w, 1.0f);
    EXPECT_EQ(l.meta[0].flags, VoxelMeta::kNovel);       // 0x30 与 0x40 清零，来源标志保留
    EXPECT_FLOAT_EQ(l.meta[0].v, 0.5f);
    EXPECT_FLOAT_EQ(l.cloud.points[0].intensity, 77.0f);
    EXPECT_FLOAT_EQ(l.cloud.points[0].normal_z, 1.0f);
    EXPECT_FLOAT_EQ(l.cloud.points[0].curvature, 0.25f);
    EXPECT_FLOAT_EQ(l.cloud.points[1].intensity, 200.0f);
    std::remove(path.c_str());
}

// L1 的非整数 W：读入时除以 255 保留小数，纯读写不取整。
TEST(WorkingMapIoU2, L1NonIntegerWeightIsNotRoundedByRoundTrip) {
    std::vector<Pt> pts(1);
    pts[0].x = 5.2f;
    pts[0].w = 128.5f;
    const std::string path = tmpPath("fx_l1_nonint");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kL1, pts));

    const auto first = load(path);
    ASSERT_TRUE(first.ok);
    ASSERT_EQ(first.meta.size(), 1u);
    EXPECT_FLOAT_EQ(first.meta[0].w, 128.5f * kT);
    ASSERT_TRUE(rosiwit_slam::saveWorkingMap(tmpPath("fx_l1_nonint_out"), first.cloud, first.meta));

    const auto second = load(tmpPath("fx_l1_nonint_out"));
    ASSERT_TRUE(second.ok);
    EXPECT_EQ(second.info.format, rosiwit_slam::WorkingMapFormat::U2);
    ASSERT_EQ(second.meta.size(), 1u);
    EXPECT_FLOAT_EQ(second.meta[0].w, 128.5f * kT);      // 没有再除一次 255
    std::remove(path.c_str());
    std::remove(tmpPath("fx_l1_nonint_out").c_str());
}

// 新图里的 1 才是满分。W、V、标志和新增状态位原样往返。
TEST(WorkingMapIoU2, U2FullWeightStaysFullAndRoundTrips) {
    std::vector<Pt> pts(2);
    pts[0].x = 1;
    pts[0].w = 1.0f;
    pts[0].v = 0.25f;
    pts[0].intensity = 77.0f;
    pts[0].flags = static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile);
    pts[1].x = 2;
    pts[1].w = 1.0f;
    pts[1].v = 0.75f;
    pts[1].flags = VoxelMeta::kStatic | VoxelMeta::kOccEmpty;
    const std::string path = tmpPath("fx_u2");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kU2, pts));

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.info.format, rosiwit_slam::WorkingMapFormat::U2);
    EXPECT_FALSE(l.info.needs_rewrite);
    EXPECT_EQ(l.info.kept, 2u);
    ASSERT_EQ(l.meta.size(), 2u);
    EXPECT_FLOAT_EQ(l.meta[0].w, 1.0f);
    EXPECT_FLOAT_EQ(l.meta[1].w, 1.0f);
    EXPECT_FLOAT_EQ(l.meta[0].v, 0.25f);
    EXPECT_FLOAT_EQ(l.meta[1].v, 0.75f);
    EXPECT_EQ(l.meta[0].flags, pts[0].flags);
    EXPECT_EQ(l.meta[1].flags, pts[1].flags);
    EXPECT_FLOAT_EQ(l.cloud.points[0].intensity, 77.0f);
    std::remove(path.c_str());
}

TEST(WorkingMapIoU2, ResavingDoesNotShrink) {
    std::vector<Pt> pts(4);
    const float ws[4] = {128.0f, 64.0f, 1.0f, 128.5f};
    for (int i = 0; i < 4; ++i) {
        pts[i].x = static_cast<float>(i);
        pts[i].w = ws[i];
    }
    const std::string p0 = tmpPath("shrink0"), p1 = tmpPath("shrink1"), p2 = tmpPath("shrink2");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(p0, legacy_wm_fixture::kL1, pts));

    const auto a = load(p0);
    ASSERT_TRUE(a.ok);
    ASSERT_TRUE(rosiwit_slam::saveWorkingMap(p1, a.cloud, a.meta));
    const auto b = load(p1);
    ASSERT_TRUE(b.ok);
    ASSERT_TRUE(rosiwit_slam::saveWorkingMap(p2, b.cloud, b.meta));
    const auto c = load(p2);
    ASSERT_TRUE(c.ok);
    ASSERT_EQ(a.meta.size(), 4u);
    for (size_t i = 0; i < 4; ++i) {
        EXPECT_FLOAT_EQ(a.meta[i].w, ws[i] * kT);
        EXPECT_FLOAT_EQ(b.meta[i].w, ws[i] * kT);
        EXPECT_FLOAT_EQ(c.meta[i].w, ws[i] * kT);
    }
    std::remove(p0.c_str());
    std::remove(p1.c_str());
    std::remove(p2.c_str());
}

// =================  T05：非法文件  =================

// 字段类型不符（w 写成 UINT8）：拒绝，报告出问题的字段。
TEST(WorkingMapIoU2, WrongFieldTypeIsRejected) {
    std::vector<Field> fields = legacy_wm_fixture::kL0;
    fields.push_back({"w", legacy_wm_fixture::kU8, 1});
    fields.push_back({"flags", legacy_wm_fixture::kU8, 1});
    std::vector<Pt> pts(2);
    pts[0].x = 1; pts[0].w = 128.0f;
    pts[1].x = 2; pts[1].w = 8.0f;
    const std::string path = tmpPath("fx_badtype");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, fields, pts));
    const auto before = readBytes(path);

    const auto l = load(path);
    EXPECT_FALSE(l.ok);
    EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Unsupported);
    EXPECT_NE(l.info.detail.find("w"), std::string::npos);
    EXPECT_TRUE(l.cloud.empty());
    EXPECT_EQ(readBytes(path), before);      // 只读：原文件不变
    std::remove(path.c_str());
}

// 缺必需字段、只带部分新字段：拒绝，不按旧版猜测。
TEST(WorkingMapIoU2, PartialNewFieldsAreRejected) {
    const std::vector<std::vector<Field>> variants = {
        [] { auto f = legacy_wm_fixture::kL0; f.pop_back(); f.push_back({"w", legacy_wm_fixture::kF32, 4});
              f.push_back({"flags", legacy_wm_fixture::kU8, 1}); return f; }(),            // 缺 curvature
        [] { auto f = legacy_wm_fixture::kL1; f.push_back({"v", legacy_wm_fixture::kF32, 4}); return f; }(),   // 有 v 没有版本
        [] { auto f = legacy_wm_fixture::kL1; f.push_back({"wm_version", legacy_wm_fixture::kU8, 1}); return f; }(),  // 有版本没有 v
    };
    int n = 0;
    for (const auto& fields : variants) {
        std::vector<Pt> pts(1);
        pts[0].x = 1; pts[0].w = 128.0f;
        const std::string path = tmpPath("fx_partial");
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, fields, pts));
        const auto l = load(path);
        EXPECT_FALSE(l.ok) << "variant " << n;
        EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Unsupported) << "variant " << n;
        ++n;
    }
    std::remove(tmpPath("fx_partial").c_str());
}

TEST(WorkingMapIoU2, MixedOrUnknownVersionIsRejected) {
    for (const std::vector<std::uint8_t> versions : {std::vector<std::uint8_t>{2, 2, 3},
                                                      std::vector<std::uint8_t>{1, 1, 1},
                                                      std::vector<std::uint8_t>{2, 0, 2}}) {
        std::vector<Pt> pts(versions.size());
        for (size_t i = 0; i < versions.size(); ++i) {
            pts[i].x = static_cast<float>(i);
            pts[i].w = 0.5f;
            pts[i].wm_version = versions[i];
        }
        const std::string path = tmpPath("fx_version");
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kU2, pts));
        const auto l = load(path);
        EXPECT_FALSE(l.ok);
        EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Unsupported);
        EXPECT_NE(l.info.detail.find("wm_version"), std::string::npos);
    }
    std::remove(tmpPath("fx_version").c_str());
}

// U2 里 W 非法：整份拒绝，不按新底图补种。
TEST(WorkingMapIoU2, IllegalWeightRejectsTheWholeFile) {
    for (const float bad : {kNaN, 1.5f, -0.1f}) {
        std::vector<Pt> pts(2);
        pts[0].x = 1; pts[0].w = 0.5f;
        pts[1].x = 2; pts[1].w = bad;
        const std::string path = tmpPath("fx_badw");
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kU2, pts));
        const auto before = readBytes(path);
        const auto l = load(path);
        EXPECT_FALSE(l.ok);
        EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Invalid);
        EXPECT_TRUE(l.cloud.empty());
        EXPECT_EQ(readBytes(path), before);
    }
    std::remove(tmpPath("fx_badw").c_str());
}

// U2 里 V 非法：只把这个点降级成未知（0.5、状态位和易变标记清零），其余点不受影响。
TEST(WorkingMapIoU2, IllegalVIsALocalDowngrade) {
    std::vector<Pt> pts(3);
    pts[0].x = 1; pts[0].w = 0.5f; pts[0].v = kNaN;
    pts[0].flags = static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile);
    pts[1].x = 2; pts[1].w = 0.5f; pts[1].v = 0.25f;
    pts[1].flags = static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kVolatile);
    pts[2].x = 3; pts[2].w = 0.5f; pts[2].v = 2.0f;
    pts[2].flags = static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kOccEmpty);
    const std::string path = tmpPath("fx_badv");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kU2, pts));

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.info.status, rosiwit_slam::WorkingMapStatus::Ok);
    EXPECT_EQ(l.info.bad_v, 2u);
    ASSERT_EQ(l.meta.size(), 3u);
    EXPECT_FLOAT_EQ(l.meta[0].v, 0.5f);
    EXPECT_EQ(l.meta[0].flags, VoxelMeta::kNovel);       // 易变与状态位撤销，来源保留
    EXPECT_FLOAT_EQ(l.meta[1].v, 0.25f);
    EXPECT_EQ(l.meta[1].flags, static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kVolatile));
    EXPECT_FLOAT_EQ(l.meta[2].v, 0.5f);
    EXPECT_EQ(l.meta[2].flags, VoxelMeta::kNovel);
    std::remove(path.c_str());
}

// 死亡记录读入时剔除，防止重启后复活。
TEST(WorkingMapIoU2, DeadRecordsAreCulledOnLoad) {
    std::vector<Pt> pts(5);
    for (int i = 0; i < 5; ++i) {
        pts[i].x = static_cast<float>(i);
        pts[i].w = 0.5f;
    }
    pts[1].w = 0.0f;
    pts[2].flags = VoxelMeta::kDrop;
    pts[3].flags = VoxelMeta::kDead;
    pts[4].flags = static_cast<std::uint8_t>(VoxelMeta::kDrop | VoxelMeta::kNovel);
    const std::string path = tmpPath("fx_dead");
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kU2, pts));

    const auto l = load(path);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.info.points, 5u);
    EXPECT_EQ(l.info.kept, 1u);             // 只有第 0 个活着：w=0、kDrop（两个）、kDead 都剔除
    ASSERT_EQ(l.meta.size(), 1u);
    EXPECT_FLOAT_EQ(l.cloud.points[0].x, 0.0f);
    std::remove(path.c_str());
}

TEST(WorkingMapIoU2, SaveRefusesEmptyMismatchedAndInvalid) {
    const std::string path = tmpPath("refuse");
    std::string err;
    {
        rosiwit_slam::MapModel empty;
        EXPECT_FALSE(empty.save(path, &err));
        EXPECT_FALSE(err.empty());
    }
    {
        std::vector<Pt> pts(1);
        pts[0].x = 1; pts[0].w = kNaN;
        EXPECT_FALSE(save(path, pts, &err));
        EXPECT_FALSE(err.empty());
        pts[0].w = 1.5f;
        EXPECT_FALSE(save(path, pts, &err));
        pts[0].w = -0.1f;
        EXPECT_FALSE(save(path, pts, &err));
        pts[0].w = 0.5f;
        pts[0].x = kNaN;                    // 非有限坐标也不写
        EXPECT_FALSE(save(path, pts, &err));
    }
    EXPECT_TRUE(readBytes(path).empty());   // 被拒绝的写盘不留半截文件
}

TEST(WorkingMapIoU2, MissingAndUnreadableFilesAreToldApart) {
    const auto missing = load("/tmp/rosiwit_test_never_created.pcd");
    EXPECT_FALSE(missing.ok);
    EXPECT_EQ(missing.info.status, rosiwit_slam::WorkingMapStatus::NotFound);

    const std::string path = tmpPath("garbage");
    {
        std::ofstream f(path, std::ios::binary);
        f << "this is not a pcd file\n";
    }
    const auto unreadable = load(path);
    EXPECT_FALSE(unreadable.ok);
    EXPECT_EQ(unreadable.info.status, rosiwit_slam::WorkingMapStatus::Unreadable);
    std::remove(path.c_str());
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
