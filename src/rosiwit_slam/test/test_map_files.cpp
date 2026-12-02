// test/test_map_files.cpp
//
// 工作图 (map.overlay.pcd) 与底图的新旧判断。
// 2026-12-02 现场: 扩展建图保存后栅格扩展了, /global_map 却只有旧范围。
// 根因: map_id 是无后缀的 <base>, 磁盘上只有 <base>.pcd, stat(<base>) 永远失败 ->
// has_map 恒 false -> 只要 map.overlay.pcd 存在就一律加载它, map.pcd 的更新永远被
// 扩展前的旧工作图盖住。
#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <string>
#include <utime.h>

#include "slam_core/map_files.h"

using rosiwit_slam::workingMapIsFresh;
using rosiwit_slam::workingMapPath;

namespace {

const time_t kT0 = 1700000000;   // 任意固定基准 (不依赖当前时间)

struct TmpDir {
    std::string p;
    TmpDir() {
        char tmpl_buf[] = "/tmp/mf_XXXXXX";
        const char* r = ::mkdtemp(tmpl_buf);
        p = r ? std::string(r) : std::string("/tmp");
    }
    ~TmpDir() {
        // 尽力清理: 只删本测试写的那几个固定名字
        const char* names[] = {"map.pcd", "map.xzmap", "map.overlay.pcd"};
        for (const char* n : names) ::remove((p + "/" + n).c_str());
        ::rmdir(p.c_str());
    }
    std::string operator()(const std::string& n) const { return p + "/" + n; }
};

void touch(const std::string& path, time_t t) {
    FILE* f = ::fopen(path.c_str(), "w");
    ASSERT_NE(f, nullptr);
    ::fputs("x", f);
    ::fclose(f);
    struct utimbuf u;
    u.actime = t;
    u.modtime = t;
    ASSERT_EQ(::utime(path.c_str(), &u), 0);
}

}  // namespace

TEST(MapFiles, WorkingPath) {
    EXPECT_EQ(workingMapPath("/a/b/map"), "/a/b/map.overlay.pcd");
    EXPECT_EQ(workingMapPath("/a/b/map.pcd"), "/a/b/map.overlay.pcd");
    EXPECT_EQ(workingMapPath("/a/b/map.overlay.pcd"), "/a/b/map.overlay.pcd");
}

// ★现场: 扩展保存把 map.pcd 写新了, 目录里留着扩展前 1h 落盘的旧工作图 -> 必须判过期
TEST(MapFiles, StaleWorkingMapRejectedWhenPcdNewer) {
    TmpDir d;
    touch(d("map.overlay.pcd"), kT0 + 50);   // 扩展前落的盘 (旧范围)
    touch(d("map.pcd"), kT0 + 100);          // 扩展保存 (含新区)
    EXPECT_FALSE(workingMapIsFresh(d("map"))) << "map.pcd 已更新, 旧工作图必须失效";
    EXPECT_FALSE(workingMapIsFresh(d("map.pcd")));
}

// 工作图比底图新 (定位时 1h 落盘) -> 用工作图, 保留 w; 同秒视为新鲜
TEST(MapFiles, FreshWorkingMapAccepted) {
    TmpDir d;
    touch(d("map.pcd"), kT0 + 50);
    touch(d("map.overlay.pcd"), kT0 + 100);
    EXPECT_TRUE(workingMapIsFresh(d("map")));
    touch(d("map.pcd"), kT0 + 100);
    EXPECT_TRUE(workingMapIsFresh(d("map"))) << "同秒 = 落盘在保存之后, 视为新鲜";
}

// 没有工作图 -> 不用
TEST(MapFiles, NoWorkingMap) {
    TmpDir d;
    touch(d("map.pcd"), kT0 + 100);
    EXPECT_FALSE(workingMapIsFresh(d("map")));
}

// 只有 xzmap 没有 pcd 的目录: 底图的 mtime 用 xzmap
TEST(MapFiles, XzmapAsBaseWhenNoPcd) {
    TmpDir d;
    touch(d("map.overlay.pcd"), kT0 + 50);
    touch(d("map.xzmap"), kT0 + 100);
    EXPECT_FALSE(workingMapIsFresh(d("map"))) << "xzmap 已更新, 旧工作图必须失效";
    touch(d("map.overlay.pcd"), kT0 + 150);
    EXPECT_TRUE(workingMapIsFresh(d("map")));
}

// 只有工作图、没有任何底图文件: 只能用工作图
TEST(MapFiles, OnlyWorkingMap) {
    TmpDir d;
    touch(d("map.overlay.pcd"), kT0);
    EXPECT_TRUE(workingMapIsFresh(d("map")));
}

// 什么都没有
TEST(MapFiles, Nothing) {
    TmpDir d;
    EXPECT_FALSE(workingMapIsFresh(d("map")));
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
