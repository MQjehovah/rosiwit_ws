// test/test_grid_map_generator.cpp
#include <gtest/gtest.h>
#include <cmath>
#include <memory>
#include <limits>
#include <string>
#include "algorithms/grid_map/grid_map_factory.h"
#include "algorithms/grid_map/grid_map_io.h"
#include "algorithms/grid_map/height_projection_grid_map.h"
#include "algorithms/grid_map/ray_casting_grid_map.h"

using namespace rosiwit_slam;

namespace {
// PCL 1.8 的 PointXYZINormal 没有 (x,y,z) 构造 (新版本才有); 用显式赋值,
// 保证核心单测在设备同版本 PCL 上也能编译。
inline PointType mkPt(float x, float y, float z) {
    PointType p;
    p.x = x; p.y = y; p.z = z;
    return p;
}


// 构造一个 5m x 5m 房间: 地面 z=0 + 四面高 0.2~1.5m 的墙
CloudType::Ptr makeRoomCloud(double size = 5.0) {
    CloudType::Ptr cloud(new CloudType());
    // 地面 (z=0, 低于障碍高度带)
    for (double x = -0.5; x <= size + 0.5; x += 0.1) {
        for (double y = -0.5; y <= size + 0.5; y += 0.1) {
            cloud->push_back(mkPt(static_cast<float>(x), static_cast<float>(y), 0.0f));
        }
    }
    // 四面墙 (z 在障碍高度带内, 沿墙 0.05m 密采样使占据格连续)
    for (double t = 0.0; t <= size; t += 0.05) {
        for (double z = 0.2; z <= 1.5; z += 0.1) {
            cloud->push_back(mkPt(static_cast<float>(0.0), static_cast<float>(t), static_cast<float>(z)));
            cloud->push_back(mkPt(static_cast<float>(size), static_cast<float>(t), static_cast<float>(z)));
            cloud->push_back(mkPt(static_cast<float>(t), static_cast<float>(0.0), static_cast<float>(z)));
            cloud->push_back(mkPt(static_cast<float>(t), static_cast<float>(size), static_cast<float>(z)));
        }
    }
    return cloud;
}

bool cellOccupied(const GridInfo& g, int col, int row) {
    if (col < 0 || col >= g.width || row < 0 || row >= g.height) return false;
    return g.data[row * g.width + col] == 100;
}

int occupiedCount(const GridInfo& g) {
    int n = 0;
    for (auto v : g.data) if (v == 100) ++n;
    return n;
}

int cellValue(const GridInfo& g, double x, double y) {
    int col = static_cast<int>((x - g.origin_x) / g.resolution);
    int row = static_cast<int>((y - g.origin_y) / g.resolution);
    if (col < 0 || col >= g.width || row < 0 || row >= g.height) return -2;
    return g.data[row * g.width + col];
}

// 原点(0,0) + 前方地面 + x=3 处一堵墙: 用于验证 free/occupied/unknown 三态
CloudType::Ptr makeWallScene() {
    CloudType::Ptr cloud(new CloudType());
    for (double x = -0.5; x <= 2.5; x += 0.1)
        for (double y = -2.0; y <= 2.0; y += 0.1)
            cloud->push_back(mkPt(static_cast<float>(x), static_cast<float>(y), 0.0f));
    for (double y = -2.0; y <= 2.0; y += 0.05)
        for (double z = 0.2; z <= 1.0; z += 0.1)
            cloud->push_back(mkPt(3.0f, static_cast<float>(y), static_cast<float>(z)));
    return cloud;
}

} // namespace

// ---- 参数化契约测试: 所有策略对同一输入应满足的公共行为 ----
class GridMapContractTest : public ::testing::TestWithParam<std::string> {};

TEST_P(GridMapContractTest, EmptyCloudFails) {
    auto gen = GridMapFactory::create(GetParam());
    ASSERT_NE(gen, nullptr);
    GridMapConfig cfg;
    GridInfo out;
    CloudType::Ptr empty(new CloudType());
    EXPECT_FALSE(gen->build(empty, Eigen::Vector3d::Zero(), cfg, out));
}

TEST_P(GridMapContractTest, NonFiniteOnlyFails) {
    auto gen = GridMapFactory::create(GetParam());
    ASSERT_NE(gen, nullptr);
    GridMapConfig cfg;
    GridInfo out;
    CloudType::Ptr cloud(new CloudType());
    const float nan = std::numeric_limits<float>::quiet_NaN();
    cloud->push_back(mkPt(nan, nan, nan));
    cloud->push_back(mkPt(std::numeric_limits<float>::infinity(), 0.f, 0.f));
    EXPECT_FALSE(gen->build(cloud, Eigen::Vector3d::Zero(), cfg, out));
}

TEST_P(GridMapContractTest, BuildsValidGrid) {
    auto gen = GridMapFactory::create(GetParam());
    ASSERT_NE(gen, nullptr);
    GridMapConfig cfg;
    cfg.resolution = 0.05;
    cfg.point_spacing = 0.2;      // 模拟建图下采样点间距
    cfg.min_component_cells = 1;  // 契约测试关闭去噪, 检查原始占据
    GridInfo out;
    ASSERT_TRUE(gen->build(makeRoomCloud(), Eigen::Vector3d::Zero(), cfg, out));

    EXPECT_GT(out.width, 0);
    EXPECT_GT(out.height, 0);
    EXPECT_EQ(out.data.size(), static_cast<size_t>(out.width) * out.height);
    EXPECT_NEAR(out.resolution, cfg.resolution, 1e-9);
    // 包围盒外扩: 原点应小于最小坐标
    EXPECT_LT(out.origin_x, 0.0);
    EXPECT_LT(out.origin_y, 0.0);
    EXPECT_GT(occupiedCount(out), 0);
}

TEST_P(GridMapContractTest, PgmRoundTrip) {
    auto gen = GridMapFactory::create(GetParam());
    ASSERT_NE(gen, nullptr);
    GridMapConfig cfg;
    cfg.resolution = 0.1;
    cfg.point_spacing = 0.2;
    cfg.min_component_cells = 1;
    GridInfo out;
    ASSERT_TRUE(gen->build(makeRoomCloud(), Eigen::Vector3d::Zero(), cfg, out));

    std::string pgm = std::string(::testing::TempDir()) + "gm_test_" + GetParam() + ".pgm";
    std::string yml = std::string(::testing::TempDir()) + "gm_test_" + GetParam() + ".yaml";
    ASSERT_TRUE(saveGridMapPGM(out, pgm, yml, "map"));

    GridInfo loaded;
    ASSERT_TRUE(loadGridMapPGM(pgm, yml, loaded));
    EXPECT_EQ(loaded.width, out.width);
    EXPECT_EQ(loaded.height, out.height);
    EXPECT_NEAR(loaded.resolution, out.resolution, 1e-9);
    EXPECT_EQ(occupiedCount(loaded), occupiedCount(out));
}

INSTANTIATE_TEST_SUITE_P(AllStrategies, GridMapContractTest,
                         ::testing::ValuesIn(GridMapFactory::listNames()));

// ---- HeightProjection 专项: 墙体应连续, 门洞不被封死 ----
TEST(HeightProjectionGridMapTest, WallsAreContinuous) {
    HeightProjectionGridMap gen;
    GridMapConfig cfg;
    cfg.resolution = 0.05;
    cfg.point_spacing = 0.2;
    cfg.min_component_cells = 1;
    GridInfo out;
    ASSERT_TRUE(gen.build(makeRoomCloud(5.0), Eigen::Vector3d::Zero(), cfg, out));

    // 沿 x=0 的墙, 在 y∈[0.5,4.5] 上应基本每个 y 附近都有占据格
    int hits = 0, samples = 0;
    for (double y = 0.5; y <= 4.5; y += 0.25) {
        int row = static_cast<int>((y - out.origin_y) / out.resolution);
        int col = static_cast<int>((0.0 - out.origin_x) / out.resolution);
        bool found = false;
        for (int dc = -2; dc <= 2 && !found; ++dc)
            for (int dr = -2; dr <= 2 && !found; ++dr)
                found = cellOccupied(out, col + dc, row + dr);
        hits += found ? 1 : 0;
        samples++;
    }
    EXPECT_GT(static_cast<double>(hits) / samples, 0.9);
}

// ---- RayCasting 专项: free / occupied / unknown 三态正确 ----
TEST(RayCastingGridMapTest, TriStateFreeOccupiedUnknown) {
    RayCastingGridMap gen;
    GridMapConfig cfg;
    cfg.resolution = 0.1;
    cfg.dilate_radius = 0;      // 关闭膨胀, 检验原始三态
    cfg.min_component_cells = 1;
    cfg.close_radius = 0;
    GridInfo out;
    ASSERT_TRUE(gen.build(makeWallScene(), Eigen::Vector3d::Zero(), cfg, out));

    EXPECT_EQ(cellValue(out, 1.5, 0.0), 0);    // 原点与墙之间: free
    EXPECT_EQ(cellValue(out, 3.0, 0.0), 100);  // 墙: occupied
    EXPECT_EQ(cellValue(out, 3.1, 0.0), -1);   // 墙体之后: unknown
}

TEST(RayCastingGridMapTest, DynamicObstacleClearedByLaterFreeRays) {
    // 人/货走过 -> x=3 处出现占据; 人走后多帧自由观测穿过该格 -> 清除鬼影.
    // 判据是"按帧计票": 1 帧 hit 需要 > 2*1+2 = 4 帧 miss 才清除.
    RayCastingGridMap gen;
    GridMapConfig cfg;
    cfg.resolution = 0.1;
    cfg.min_height = 0.1;
    cfg.max_height = 2.0;
    cfg.min_misses = 2;
    cfg.min_hits = 1;   // 此用例验证一次命中后的擦除逻辑
    cfg.dilate_radius = 0;
    cfg.close_radius = 0;
    cfg.min_component_cells = 1;

    auto freeScene = []() {
        CloudType::Ptr c(new CloudType());
        for (double y = -2.0; y <= 2.0; y += 0.05)
            c->push_back(mkPt(5.0f, static_cast<float>(y), 0.0f));
        return c;
    };

    std::vector<Observation> obs;
    Observation o1;
    o1.origin = Eigen::Vector3d::Zero();
    o1.cloud = makeWallScene();           // x=3 有墙(人)
    obs.push_back(o1);

    GridInfo out;
    // 先来 3 帧自由观测: 还不够 (miss=3, hit=1, 需要 >4)
    for (int k = 0; k < 3; ++k) {
        Observation o;
        o.origin = Eigen::Vector3d::Zero();
        o.cloud = freeScene();
        obs.push_back(o);
    }
    ASSERT_TRUE(gen.buildFromObservations(obs, Eigen::Vector3d::Zero(), cfg, out));
    EXPECT_EQ(cellValue(out, 3.0, 0.0), 100);   // 3 帧 miss 还不够

    // 第 4、5 帧: miss=5 > 2*1+2 -> 清除
    for (int k = 0; k < 2; ++k) {
        Observation o;
        o.origin = Eigen::Vector3d::Zero();
        o.cloud = freeScene();
        obs.push_back(o);
    }
    ASSERT_TRUE(gen.buildFromObservations(obs, Eigen::Vector3d::Zero(), cfg, out));
    EXPECT_EQ(cellValue(out, 3.0, 0.0), 0);     // 第 5 帧 -> 清除
}

TEST(RayCastingGridMapTest, DynamicClearDisabledKeepsStaticObstacle) {
    // dynamic_clear=false: 只累积障碍投影, 后续自由射线不能擦掉已占据格
    // (倾斜 3D 雷达的高处/地面点 2D 射线穿过矮障碍会误清, 因此最终图默认关闭擦除).
    RayCastingGridMap gen;
    GridMapConfig cfg;
    cfg.resolution = 0.1;
    cfg.min_height = 0.1;
    cfg.max_height = 2.0;
    cfg.min_misses = 2;
    cfg.min_hits = 1;   // 此用例验证一次命中后的擦除逻辑
    cfg.dynamic_clear = false;
    cfg.dilate_radius = 0;
    cfg.close_radius = 0;
    cfg.min_component_cells = 1;

    auto freeScene = []() {
        CloudType::Ptr c(new CloudType());
        for (double y = -2.0; y <= 2.0; y += 0.05)
            c->push_back(mkPt(5.0f, static_cast<float>(y), 0.0f));
        return c;
    };

    std::vector<Observation> obs;
    Observation o1;
    o1.origin = Eigen::Vector3d::Zero();
    o1.cloud = makeWallScene();
    obs.push_back(o1);
    for (int k = 0; k < 10; ++k) {
        Observation o;
        o.origin = Eigen::Vector3d::Zero();
        o.cloud = freeScene();
        obs.push_back(o);
    }
    GridInfo out;
    ASSERT_TRUE(gen.buildFromObservations(obs, Eigen::Vector3d::Zero(), cfg, out));
    EXPECT_EQ(cellValue(out, 3.0, 0.0), 100);
}

TEST(RayCastingGridMapTest, StaticWallSurvivesFewFreeRays) {
    // 静态墙被 10 帧观测确认后, 少量(5 帧)自由射线穿过不能把它删掉.
    // 修复前 "2 条 miss 就清" 会让墙频繁消失.
    RayCastingGridMap gen;
    GridMapConfig cfg;
    cfg.resolution = 0.1;
    cfg.min_height = 0.1;
    cfg.max_height = 2.0;
    cfg.min_misses = 2;
    cfg.dilate_radius = 0;
    cfg.close_radius = 0;
    cfg.min_component_cells = 1;

    auto freeScene = []() {
        CloudType::Ptr c(new CloudType());
        for (double y = -2.0; y <= 2.0; y += 0.05)
            c->push_back(mkPt(5.0f, static_cast<float>(y), 0.0f));
        return c;
    };

    std::vector<Observation> obs;
    for (int k = 0; k < 10; ++k) {
        Observation o;
        o.origin = Eigen::Vector3d::Zero();
        o.cloud = makeWallScene();
        obs.push_back(o);
    }
    for (int k = 0; k < 5; ++k) {
        Observation o;
        o.origin = Eigen::Vector3d::Zero();
        o.cloud = freeScene();
        obs.push_back(o);
    }

    GridInfo out;
    ASSERT_TRUE(gen.buildFromObservations(obs, Eigen::Vector3d::Zero(), cfg, out));
    EXPECT_EQ(cellValue(out, 3.0, 0.0), 100);   // 墙保留
}

TEST(RayCastingGridMapTest, NeedsObservations) {
    RayCastingGridMap gen;
    EXPECT_TRUE(gen.needsObservations());
    HeightProjectionGridMap hp;
    EXPECT_FALSE(hp.needsObservations());
}

// 电梯轿厢: 雷达看不到地板 (最低点离地 0.6m), 只有四壁 + 舱顶。
// 2% 分位数会把"地面"抬到轿厢内 0.5~0.7m 处, 叠加 max_height=2.0 后舱顶
// 落进障碍带, 整个轿厢被投影成实心占用 (实测 remap_20261202 电梯段)。
// 修正: 用全图帧的"传感器离地高度"中位数把异常帧的地面拉回水平面。
TEST(RayCastingGridMapTest, ElevatorCeilingNotObstacleWhenFloorInvisible) {
    // 正常帧: 地板 z=-0.83 (传感器离地 0.83m) + 外圈墙
    // 电梯帧: 看不到地板, 只有舱壁 z=-0.2..1.4 + 舱顶 z=1.5
    const double hx = 0.7, hy = 0.85;
    const double floor_z = -0.83;

    CloudType::Ptr room(new CloudType());
    for (double x = -2.5; x <= 2.5; x += 0.1)
        for (double y = -2.5; y <= 2.5; y += 0.1)
            room->push_back(mkPt(static_cast<float>(x), static_cast<float>(y), static_cast<float>(floor_z)));
    for (double t = -2.5; t <= 2.5; t += 0.05)
        for (double z = 0.2; z <= 1.5; z += 0.1) {
            room->push_back(mkPt(static_cast<float>(-2.5), static_cast<float>(t), static_cast<float>(z)));
            room->push_back(mkPt(static_cast<float>(2.5), static_cast<float>(t), static_cast<float>(z)));
            room->push_back(mkPt(static_cast<float>(t), static_cast<float>(-2.5), static_cast<float>(z)));
            room->push_back(mkPt(static_cast<float>(t), static_cast<float>(2.5), static_cast<float>(z)));
        }

    CloudType::Ptr cabin(new CloudType());
    for (double t = -hy; t <= hy; t += 0.05)
        for (double z = -0.2; z <= 1.4; z += 0.05) {
            cabin->push_back(mkPt(static_cast<float>(-hx), static_cast<float>(t), static_cast<float>(z)));
            cabin->push_back(mkPt(static_cast<float>(hx), static_cast<float>(t), static_cast<float>(z)));
        }
    for (double t = -hx; t <= hx; t += 0.05)
        for (double z = -0.2; z <= 1.4; z += 0.05) {
            cabin->push_back(mkPt(static_cast<float>(t), static_cast<float>(-hy), static_cast<float>(z)));
            cabin->push_back(mkPt(static_cast<float>(t), static_cast<float>(hy), static_cast<float>(z)));
        }
    // 舱顶: 覆盖整个轿厢 footprint, 离地 2.33m (在 band 顶 2.0m 之上)
    for (double x = -hx; x <= hx; x += 0.05)
        for (double y = -hy; y <= hy; y += 0.05)
            cabin->push_back(mkPt(static_cast<float>(x), static_cast<float>(y), 1.5f));

    GridMapConfig cfg;
    cfg.resolution = 0.05;
    cfg.min_height = 0.35;
    cfg.max_height = 2.0;

    std::vector<Observation> obs;
    for (int k = 0; k < 10; ++k) {          // 多数帧能看到地板 -> 中位高度 0.83
        Observation o;
        o.origin = Eigen::Vector3d(0.0, 0.0, 0.0);
        o.cloud = room;
        obs.push_back(o);
    }
    for (int k = 0; k < 6; ++k) {           // 电梯内: 看不到地板
        Observation o;
        o.origin = Eigen::Vector3d(0.0, 0.0, 0.0);
        o.cloud = cabin;
        obs.push_back(o);
    }

    RayCastingGridMap gen;
    GridInfo out;
    ASSERT_TRUE(gen.buildFromObservations(obs, Eigen::Vector3d::Zero(), cfg, out));
    // 舱内中心必须是自由 (0), 不能被舱顶投影填成占用 (100)
    EXPECT_NE(100, cellValue(out, 0.0, 0.0));
    EXPECT_NE(100, cellValue(out, 0.0, 0.4));
    // 四壁仍然要标记成障碍 (射线清空会让单格闪烁, 按覆盖率判; 采样点落在栅格
    // 边界上时用 3x3 邻域, 避免浮点取整差一格)
    auto wall_cover = [&](double x0, double y0, double x1, double y1) {
        int hit = 0, n = 0;
        for (double t = 0.0; t <= 1.0; t += 0.05) {
            const double x = x0 + (x1 - x0) * t;
            const double y = y0 + (y1 - y0) * t;
            ++n;
            bool occ = false;
            for (int dx = -1; dx <= 1 && !occ; ++dx)
                for (int dy = -1; dy <= 1 && !occ; ++dy)
                    occ = (cellValue(out, x + dx * 0.02, y + dy * 0.02) == 100);
            if (occ) ++hit;
        }
        return n > 0 ? static_cast<double>(hit) / n : 0.0;
    };
    EXPECT_GT(wall_cover(-hx, -hy, -hx, hy), 0.4);   // 西墙
    EXPECT_GT(wall_cover(hx, -hy, hx, hy), 0.4);     // 东墙
    EXPECT_GT(wall_cover(-hx, hy, hx, hy), 0.4);     // 北墙
    EXPECT_GT(wall_cover(-hx, -hy, hx, -hy), 0.4);   // 南墙
}

TEST(RayCastingGridMapTest, MultiFrameThresholdCountsFramesAndIgnoresOutOfRangePoints) {
    RayCastingGridMap gen;
    GridMapConfig cfg;
    cfg.resolution = .1;
    cfg.max_range = 6.;
    cfg.min_hits = 2;
    cfg.min_component_cells = 1;
    cfg.dilate_radius = cfg.close_radius = 0;
    cfg.dynamic_clear = false;
    Observation o;
    o.origin.setZero();
    o.cloud = makeWallScene();
    o.cloud->push_back(mkPt(1000.f, 0.f, 1.f));
    Observation invalid = o;
    invalid.origin.x() = std::numeric_limits<double>::quiet_NaN();
    GridInfo out;
    ASSERT_TRUE(gen.buildFromObservations({o, invalid}, o.origin, cfg, out));
    EXPECT_LT(out.width, 100);
    EXPECT_EQ(cellValue(out, 3., 0.), -1);
    ASSERT_TRUE(gen.buildFromObservations({o, o}, o.origin, cfg, out));
    EXPECT_EQ(cellValue(out, 3., 0.), 100);
    cfg.min_hits = 1;
    cfg.occlusion_filter = false;
    ASSERT_TRUE(gen.buildFromObservations({o}, o.origin, cfg, out));
    EXPECT_EQ(cellValue(out, 3., 0.), 100);
}
