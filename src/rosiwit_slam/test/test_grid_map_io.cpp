// test/test_grid_map_io.cpp
// 2026-12-01: 栅格地图作为"地图的一种格式"的持久化契约。
// 落盘格式 = map_server 兼容的 PGM + YAML; 语义 = 100 占据 / 1~99 软 / 0 空闲 / -1 未知。
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "algorithms/map_store/grid_map_io.h"

using namespace rosiwit_slam;

namespace {

std::string tmpPath(const char* name)
{
    std::string p = "/tmp/rosiwit_grid_io_";
    p += name;
    p += ".pgm";
    return p;
}

GridInfo makeGrid(int w, int h)
{
    GridInfo g;
    g.width = w;
    g.height = h;
    g.resolution = 0.05;
    g.origin_x = -12.5;
    g.origin_y = -3.25;
    g.data.assign(static_cast<size_t>(w) * h, -1);
    return g;
}

}  // namespace

// 100 占据 -> 0 (黑); 0 空闲 -> 254 (白); -1 未知 -> 205 (灰); 1..99 线性落在中间
TEST(GridMapIo, CellToGrayMapping)
{
    EXPECT_EQ(GridMapIo::toPgm(100), 0);
    EXPECT_EQ(GridMapIo::toPgm(0), 254);
    EXPECT_EQ(GridMapIo::toPgm(-1), 205);
    EXPECT_GT(GridMapIo::toPgm(50), 0);
    EXPECT_LT(GridMapIo::toPgm(50), 254);

    EXPECT_EQ(GridMapIo::fromPgm(0), 100);
    EXPECT_EQ(GridMapIo::fromPgm(254), 0);
    EXPECT_EQ(GridMapIo::fromPgm(205), -1);
    // 中间值回来不能翻转成"占据/空闲"两态
    EXPECT_GE(GridMapIo::fromPgm(128), 40);
    EXPECT_LE(GridMapIo::fromPgm(128), 60);
}

// 存盘再读回: 尺寸/分辨率/原点/每格语义都要一致 (行序不能上下颠倒)
TEST(GridMapIo, RoundTripKeepsGeometryAndCells)
{
    const std::string pgm = tmpPath("roundtrip");
    GridInfo g = makeGrid(7, 5);
    // 角点写不同值: 读回时若行序翻转, 这些断言就会失败
    g.data[0] = 100;                        // (0,0)
    g.data[6] = -1;                         // (6,0)
    g.data[4 * 7 + 0] = 0;                  // (0,4)
    g.data[4 * 7 + 6] = 55;                 // (6,4)
    g.data[2 * 7 + 3] = 33;                 // 中间

    ASSERT_TRUE(GridMapIo::save(g, pgm));

    GridInfo r;
    ASSERT_TRUE(GridMapIo::load(pgm, r));
    EXPECT_EQ(r.width, 7);
    EXPECT_EQ(r.height, 5);
    EXPECT_DOUBLE_EQ(r.resolution, 0.05);
    EXPECT_DOUBLE_EQ(r.origin_x, -12.5);
    EXPECT_DOUBLE_EQ(r.origin_y, -3.25);

    EXPECT_EQ(r.data[0], 100);
    EXPECT_EQ(r.data[6], -1);
    EXPECT_EQ(r.data[4 * 7 + 0], 0);
    EXPECT_EQ(r.data[4 * 7 + 6], 55);
    EXPECT_EQ(r.data[2 * 7 + 3], 33);

    std::remove(pgm.c_str());
    std::remove(GridMapIo::yamlPathOf(pgm).c_str());
}

// YAML 旁车必须能被外部工具读: 关键字段齐全, image 用相对文件名
TEST(GridMapIo, YamlSidecarHasMapServerKeys)
{
    const std::string pgm = tmpPath("yaml");
    GridInfo g = makeGrid(3, 3);
    ASSERT_TRUE(GridMapIo::save(g, pgm));

    std::ifstream f(GridMapIo::yamlPathOf(pgm));
    ASSERT_TRUE(f.good());
    std::string all((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    EXPECT_NE(all.find("image: rosiwit_grid_io_yaml.pgm"), std::string::npos);
    EXPECT_NE(all.find("resolution: 0.050000"), std::string::npos);
    EXPECT_NE(all.find("origin: [-12.500000, -3.250000, 0.0]"), std::string::npos);
    EXPECT_NE(all.find("occupied_thresh:"), std::string::npos);
    EXPECT_NE(all.find("free_thresh:"), std::string::npos);

    std::remove(pgm.c_str());
    std::remove(GridMapIo::yamlPathOf(pgm).c_str());
}

// 空栅格/尺寸不合法必须明确失败, 不能写出一个坏文件让导航读到
TEST(GridMapIo, RefusesEmptyOrMismatchedGrid)
{
    const std::string pgm = tmpPath("bad");
    GridInfo g;
    EXPECT_FALSE(GridMapIo::save(g, pgm));

    g.width = 4;
    g.height = 4;
    g.data.assign(5, 0);   // 少一半
    EXPECT_FALSE(GridMapIo::save(g, pgm));

    // 读一个不存在的文件也必须失败而不是返回空图
    GridInfo r;
    EXPECT_FALSE(GridMapIo::load(tmpPath("does_not_exist"), r));
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
