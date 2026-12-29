#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <future>
#include <memory>
#include <thread>
#include <vector>
#include <Eigen/Geometry>
#include <sys/stat.h>
#include <pcl/io/pcd_io.h>
#include "algorithms/pcd_map_manager/pcd_map_manager.h"

using namespace rosiwit_slam;

// PCL 1.8 的 PointXYZINormal 没有 (x,y,z) 构造函数 (只有默认构造), 这里给测试补一个。
static PointType mkPt(float x, float y, float z) {
    PointType p;
    p.x = x; p.y = y; p.z = z;
    return p;
}

TEST(PcdMapManagerTest, CreateAndInit) {
    PcdMapManager mgr;
    EXPECT_TRUE(mgr.init("nonexistent.yaml"));
}

TEST(PcdMapManagerTest, EmptyMapReturnsFalse) {
    PcdMapManager mgr;
    mgr.init("nonexistent.yaml");
    PointVec out;
    EXPECT_FALSE(mgr.getGlobalMap(out));
}

TEST(PcdMapManagerTest, SaveEmptyReturnsFalse) {
    PcdMapManager mgr;
    mgr.init("nonexistent.yaml");
    EXPECT_FALSE(mgr.saveMap("empty.pcd"));
}

TEST(PcdMapManagerTest, LoadNonexistentReturnsFalse) {
    PcdMapManager mgr;
    mgr.init("nonexistent.yaml");
    EXPECT_FALSE(mgr.loadMap("nonexistent.pcd"));
}

TEST(PcdMapManagerTest, AddSubMapAndRetrieve) {
    PcdMapManager mgr;
    mgr.init("nonexistent.yaml");

    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    kf.cloud->push_back(mkPt(1.0, 0.0, 0.0));
    kf.cloud->push_back(mkPt(0.0, 1.0, 0.0));
    kf.pose.trans = V3D::Zero();

    EXPECT_TRUE(mgr.addSubMap(kf));

    PointVec out;
    EXPECT_TRUE(mgr.getGlobalMap(out));
    EXPECT_GT(out.size(), 0);
}

// addSubMap 从"每个关键帧对整张图重跑 VoxelGrid"改成增量累积后:
// 同一体素内的多帧点必须合并成一个点 (等价于整图 VoxelGrid), 不能随帧数膨胀。
TEST(PcdMapManagerTest, AddSubMapVoxelAccumulates) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));

    const int kFrames = 30;
    for (int i = 0; i < kFrames; ++i) {
        KeyFrame kf;
        kf.cloud.reset(new CloudType());
        // 全部落在同一个 0.3m 体素内 (x 在 [0.10, 0.13))
        kf.cloud->push_back(mkPt(0.10f + 0.001f * static_cast<float>(i), 0.10f, 0.10f));
        kf.pose.trans = V3D::Zero();
        ASSERT_TRUE(mgr.addSubMap(kf));
    }

    PointVec out;
    ASSERT_TRUE(mgr.getGlobalMap(out));
    ASSERT_EQ(out.size(), 1u);                     // 一个体素只留一个点

    // 该点的坐标 = 体素内所有点的 centroid (与 VoxelGrid 默认行为一致)
    double mean_x = 0.0;
    for (int i = 0; i < kFrames; ++i) mean_x += 0.10 + 0.001 * i;
    mean_x /= kFrames;
    EXPECT_NEAR(out[0].x, mean_x, 2e-3);
}

TEST(PcdMapManagerTest, LoadResetsVoxelIndex) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));

    // 先建一段地图 (建立 voxel 索引)
    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    kf.cloud->push_back(mkPt(0.1f, 0.1f, 0.1f));
    kf.pose.trans = V3D::Zero();
    ASSERT_TRUE(mgr.addSubMap(kf));

    // loadMap 失败时不应破坏已有地图; 成功后索引必须与新的 global_map_ 一致,
    // 再 addSubMap 不能沿用旧索引写到越界下标。
    EXPECT_FALSE(mgr.loadMap("nonexistent.pcd"));

    KeyFrame kf2;
    kf2.cloud.reset(new CloudType());
    kf2.cloud->push_back(mkPt(1.5f, 1.5f, 1.5f));
    kf2.pose.trans = V3D::Zero();
    ASSERT_TRUE(mgr.addSubMap(kf2));

    PointVec out;
    ASSERT_TRUE(mgr.getGlobalMap(out));
    EXPECT_GE(out.size(), 2u);
}

TEST(PcdMapManagerTest, AddSubMapEmptyCloudReturnsFalse) {
    PcdMapManager mgr;
    mgr.init("nonexistent.yaml");

    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    kf.pose.trans = V3D::Zero();
    EXPECT_FALSE(mgr.addSubMap(kf));
}

// ---------------------------------------------------------------------------
// 实时栅格快照与锁 (2026-12-05)
// 现场 (14004361): 扩展建图一动车, 跟踪线程每秒只处理 28 个 IMU -> 里程计发散。
// 取实时栅格的那条线程拿着跟踪线程的锁 (core_mu_) 等栅格线程、再整图按值拷贝
// (扩展模式 = 整张旧图 67 MB, 每秒 2~3 遍)。这里锁住四件事:
//   1) 快照按共享指针交付: 取快照不拷贝;
//   2) 交付出去的快照不可变: 下一轮重建改不了它;
//   3) 旧图栅格 (prior) 是交进来那一刻的快照;
//   4) setGridTransform 不排在地图锁后面 (它以前和关键帧入图共用一把锁)。
// ---------------------------------------------------------------------------
static void fillWall(CloudType& cloud, float x, float y0, float y1, float z) {
    for (float y = y0; y <= y1; y += 0.05f) cloud.push_back(mkPt(x, y, z));
}

static bool addWallKeyFrame(PcdMapManager& mgr, double origin_x,
                            const std::vector<float>& wall_x_local) {
    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    for (float wx : wall_x_local) fillWall(*kf.cloud, wx, -3.0f, 3.0f, 0.6f);
    kf.pose.trans = V3D(origin_x, 0.0, 0.0);
    return mgr.addSubMap(kf);
}

static bool waitRealtimeGrid(PcdMapManager& mgr, std::shared_ptr<const GridInfo>& out,
                             const GridInfo* not_this = nullptr, int timeout_ms = 10000) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < until) {
        std::shared_ptr<const GridInfo> cur;
        if (mgr.pollRealtimeGrid(cur) && cur && cur.get() != not_this) {
            out = cur;
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
}

TEST(PcdMapManagerTest, RealtimeGridPollHandsOutSharedSnapshot) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    ASSERT_TRUE(addWallKeyFrame(mgr, 0.0, {2.0f}));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> a, b;
    ASSERT_TRUE(waitRealtimeGrid(mgr, a));
    ASSERT_TRUE(mgr.pollRealtimeGrid(b));
    EXPECT_EQ(a.get(), b.get());            // 同一份快照, 不是各拷一份整图
    ASSERT_NE(a->data.empty(), true);
    EXPECT_GT(a->width, 0);
    EXPECT_DOUBLE_EQ(a->resolution, 0.05);
}

TEST(PcdMapManagerTest, RealtimeGridSnapshotIsImmutableAcrossBuilds) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    // 第一轮: 原点在 0, 两面墙把画布撑到 x=20 附近
    ASSERT_TRUE(addWallKeyFrame(mgr, 0.0, {2.0f, 20.0f}));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> a;
    ASSERT_TRUE(waitRealtimeGrid(mgr, a));
    const GridInfo a_copy = *a;             // 交付那一刻的内容

    // 第二轮: 原点挪到 20, 多一个障碍 -> 画布内已有格子的值要变
    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    fillWall(*kf.cloud, 0.0f, 5.0f, 6.0f, 0.6f);
    kf.pose.trans = V3D(20.0, 0.0, 0.0);
    ASSERT_TRUE(mgr.addSubMap(kf));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> b;
    ASSERT_TRUE(waitRealtimeGrid(mgr, b, a.get()));   // 等到"不是 a"的新快照

    // 已经交出去的 a 一个字节都不能变
    EXPECT_EQ(a->width, a_copy.width);
    EXPECT_EQ(a->height, a_copy.height);
    EXPECT_DOUBLE_EQ(a->origin_x, a_copy.origin_x);
    EXPECT_DOUBLE_EQ(a->origin_y, a_copy.origin_y);
    EXPECT_EQ(a->data, a_copy.data);
    // b 确实是新一轮的结果
    EXPECT_TRUE(b->width != a->width || b->height != a->height || b->data != a->data);
}

TEST(PcdMapManagerTest, RealtimeWindowDoesNotEraseOlderKnownCells) {
    // 现场 (14003AO7, 2026-12-07): 建图走过之后, 身后的区域在 /map 上变成灰色。
    // 机制: 局部重建只用最新观测 R+2m 内的关键帧, 这些帧看不到的格子是 unknown;
    //       旧实现把局部结果整块 (含 unknown) 盖到常驻整图上 -> 已经知道的格子被抹掉。
    // 要求: 局部刷新只带来新信息 (occupied/free), 不能把已知格改成 unknown。
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    ASSERT_TRUE(mgr.setGridMapGenerator("ray_casting"));

    auto cellAt = [](const GridInfo& g, double wx, double wy) -> int {
        const int cx = static_cast<int>(std::floor((wx - g.origin_x) / g.resolution));
        const int cy = static_cast<int>(std::floor((wy - g.origin_y) / g.resolution));
        if (cx < 0 || cy < 0 || cx >= g.width || cy >= g.height) return -2;   // 不在画布
        return g.data[static_cast<size_t>(cy) * g.width + cx];
    };

    // 第一帧: 原点 (0,0), 南墙 x∈[0,2] y=-2.5 —— 射线扫过的中间区域会标成 free
    KeyFrame kf1;
    kf1.cloud.reset(new CloudType());
    for (float x = 0.0f; x <= 2.0f; x += 0.05f) kf1.cloud->push_back(mkPt(x, -2.5f, 0.6f));
    kf1.pose.trans = V3D::Zero();
    ASSERT_TRUE(mgr.addSubMap(kf1));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> a;
    ASSERT_TRUE(waitRealtimeGrid(mgr, a));

    // 在"第一帧射线覆盖、第二帧射线不经过"的区域里找一个已知 free 格
    double known_x = 0.0, known_y = 0.0;
    bool found = false;
    for (double wx = 0.2; wx <= 1.8 && !found; wx += 0.05) {
        for (double wy = -1.6; wy <= -0.4 && !found; wy += 0.05) {
            if (cellAt(*a, wx, wy) == 0) { known_x = wx; known_y = wy; found = true; }
        }
    }
    ASSERT_TRUE(found) << "first frame: expected free cells along the rays (canvas "
                       << a->width << "x" << a->height << " origin " << a->origin_x << ","
                       << a->origin_y << ")";

    // 第二帧: 原点挪到 (30,0), 距第一帧 30m > R+2=17m -> 第一帧不参与局部重建;
    // 点云在车体系里落在 (-30,±2.5)/(+10,±2.5) (世界系 (0,±2.5)/(40,±2.5)):
    // 包围盒罩住第一帧的区域, 但射线不经过那一格
    KeyFrame kf2;
    kf2.cloud.reset(new CloudType());
    for (float y : {-2.5f, 2.5f}) {
        for (float x : {-30.0f, 10.0f}) kf2.cloud->push_back(mkPt(x, y, 0.6f));
    }
    kf2.pose.trans = V3D(30.0, 0.0, 0.0);
    ASSERT_TRUE(mgr.addSubMap(kf2));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> b;
    ASSERT_TRUE(waitRealtimeGrid(mgr, b, a.get()));

    EXPECT_EQ(cellAt(*b, known_x, known_y), 0)
        << "a known free cell was erased by the local rebuild (world " << known_x << ","
        << known_y << "; b canvas " << b->width << "x" << b->height << " origin "
        << b->origin_x << "," << b->origin_y << ")";
}

TEST(PcdMapManagerTest, SavedGridKeepsRegionsDroppedByObservationCap) {
    // 现场 (14003AO7, 2026-12-07): 长时建图后观测点超过 max_observation_points (200 万),
    // 最旧的帧被丢掉; 保存时的最终重建只看得见最近一批帧 -> 存出来的 pgm 缺最早走过的区域。
    // 要求: 落盘图以常驻整图 (实时 /map 的底图) 为底, 只并入最终质量重建的已知格,
    //       与实时栅格同一语义 —— 被上限丢掉的帧观测过的区域仍在。
    const std::string dir = "/tmp/";   // gtest 1.8 没有 testing::TempDir()
    const std::string cfg = dir + "pcd_save_trunc.yaml";
    {
        std::ofstream f(cfg.c_str());
        f << "mapping:\n"
             "  grid:\n"
             "    generator: ray_casting\n"
             "  map_manager:\n"
             "    max_observation_points: 100\n";
    }
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init(cfg));

    auto cellAt = [](const GridInfo& g, double wx, double wy) -> int {
        const int cx = static_cast<int>(std::floor((wx - g.origin_x) / g.resolution));
        const int cy = static_cast<int>(std::floor((wy - g.origin_y) / g.resolution));
        if (cx < 0 || cy < 0 || cx >= g.width || cy >= g.height) return -2;   // 不在画布
        return g.data[static_cast<size_t>(cy) * g.width + cx];
    };

    // 第一帧: 原点 (0,0), 南墙 x∈[0,8] y=-2.5 (161 点, 单独一帧就超过 100 的上限)
    KeyFrame kf1;
    kf1.cloud.reset(new CloudType());
    for (float x = 0.0f; x <= 8.0f; x += 0.05f) kf1.cloud->push_back(mkPt(x, -2.5f, 0.6f));
    kf1.pose.trans = V3D::Zero();
    ASSERT_TRUE(mgr.addSubMap(kf1));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> a;
    ASSERT_TRUE(waitRealtimeGrid(mgr, a));

    // 第一帧射线覆盖区域里的一个已知 free 格
    double known_x = 0.0, known_y = 0.0;
    bool found = false;
    for (double wx = 0.2; wx <= 7.8 && !found; wx += 0.05) {
        for (double wy = -1.6; wy <= -0.4 && !found; wy += 0.05) {
            if (cellAt(*a, wx, wy) == 0) { known_x = wx; known_y = wy; found = true; }
        }
    }
    ASSERT_TRUE(found) << "first frame: expected free cells along the rays";

    // 第二帧: 原点 (30,0), 4 个稀疏点 (世界系 (0,±2.5)/(40,±2.5))。
    // 总数 161+4 > 100 -> trimObservations 丢掉第一帧, 只剩第二帧参与最终重建;
    // 它的画布罩住第一帧区域, 但射线不经过上面那一格 (那里会重建为 unknown)。
    KeyFrame kf2;
    kf2.cloud.reset(new CloudType());
    for (float y : {-2.5f, 2.5f}) {
        for (float x : {-30.0f, 10.0f}) kf2.cloud->push_back(mkPt(x, y, 0.6f));
    }
    kf2.pose.trans = V3D(30.0, 0.0, 0.0);
    ASSERT_TRUE(mgr.addSubMap(kf2));

    // 落盘: 最终质量重建 (只剩第二帧) + 常驻整图 (含第一帧已观测区域) 的已知格
    const std::string pgm = dir + "pcd_save_trunc.pgm";
    const std::string yaml = dir + "pcd_save_trunc.yaml";
    ASSERT_TRUE(mgr.saveGridMap(pgm, yaml, 0.05));
    const GridInfo saved = mgr.getGridInfo();
    EXPECT_GT(saved.width, 0);
    EXPECT_EQ(cellAt(saved, known_x, known_y), 0)
        << "saved grid lost a region whose observation frames were trimmed (world "
        << known_x << "," << known_y << "; canvas " << saved.width << "x" << saved.height
        << " origin " << saved.origin_x << "," << saved.origin_y << ")";

    std::remove(pgm.c_str());
    std::remove(yaml.c_str());
    std::remove(cfg.c_str());
}

TEST(PcdMapManagerTest, PriorGridIsTakenAsASnapshot) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    GridInfo prior;
    prior.width = 40;
    prior.height = 40;
    prior.resolution = 0.05;
    prior.origin_x = -1.0;
    prior.origin_y = -1.0;
    prior.data.assign(1600, 0);             // 旧图: 一片 free
    ASSERT_TRUE(mgr.setPriorGrid(prior));
    prior.data[7] = 37;                     // 调用方之后改自己那一份

    CloudType::Ptr cloud(new CloudType());
    cloud->push_back(mkPt(0.5f, 0.5f, 0.6f));
    cloud->width = 1;
    cloud->height = 1;
    GridInfo out;
    ASSERT_TRUE(mgr.generateGridFromCloud(cloud, 0.05, out, /*final_quality=*/true,
                                          /*use_prior_grid=*/true));
    int n37 = 0;
    for (const auto v : out.data) { if (v == 37) ++n37; }
    EXPECT_EQ(n37, 0);                      // 地图里的旧图是交进来那一刻的内容
    EXPECT_GT(out.data.size(), 1600u);      // 且确实并进来了 (画布不小于旧图)
}

TEST(PcdMapManagerTest, SetGridTransformDoesNotWaitForTheMapLock) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    // 另一条线程把一大帧关键帧并入地图: addSubMap 整段时间持有地图锁
    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    const int kPts = 2500000;
    kf.cloud->reserve(kPts);
    unsigned seed = 12345u;
    for (int i = 0; i < kPts; ++i) {
        seed = seed * 1664525u + 1013904223u;
        const float fx = static_cast<float>(seed % 4000) * 0.01f;      // [0, 40) m
        seed = seed * 1664525u + 1013904223u;
        const float fy = static_cast<float>(seed % 4000) * 0.01f;
        kf.cloud->push_back(mkPt(fx, fy, 0.5f));
    }
    kf.pose.trans = V3D::Zero();
    double hold_ms = 0.0;
    std::atomic<bool> entered{false};
    auto holder = std::async(std::launch::async, [&] {
        entered = true;                          // 马上进锁
        const auto t0 = std::chrono::steady_clock::now();
        mgr.addSubMap(kf);
        hold_ms = std::chrono::duration<double, std::milli>(
                      std::chrono::steady_clock::now() - t0).count();
    });
    while (!entered.load()) { std::this_thread::yield(); }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));   // 已在锁里
    const auto t1 = std::chrono::steady_clock::now();
    mgr.setGridTransform(Eigen::Affine3d::Identity());            // 以前: 排在地图锁后面
    const double wait_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t1).count();
    holder.wait();
    // 自检: 这一帧必须真的把地图锁占住足够久, 否则本用例说明不了任何问题
    ASSERT_GT(hold_ms, 100.0) << "addSubMap too fast (" << hold_ms << " ms): 用例失效, 加大点数";
    EXPECT_LT(wait_ms, 30.0) << "setGridTransform 等了地图锁 " << wait_ms << " ms";
}

// ---- 地图目录: 只从 mapping.map_manager.directory 读 (2026-12-09) ----
// 原根节点 map_directory 不再读 (不做新旧位置回退)。相对路径的地图名按它拼接;
// ROS1 的地图读写传绝对路径, 出厂配置把它置成 "/"。
TEST(PcdMapManagerTest, MapDirectoryComesFromMapManagerDirectory) {
    const std::string dir = "/tmp/rosiwit_test_pcd_mapdir";
    ASSERT_EQ(system(("rm -rf '" + dir + "' && mkdir -p '" + dir + "'").c_str()), 0);
    const std::string cfg = dir + "/cfg.yaml";
    {
        std::ofstream f(cfg);
        f << "mapping:\n  map_manager:\n    directory: " << dir << "\n";
    }
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init(cfg));
    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    kf.cloud->push_back(mkPt(1.0f, 0.0f, 0.0f));
    kf.pose.trans = V3D::Zero();
    ASSERT_TRUE(mgr.addSubMap(kf));
    ASSERT_TRUE(mgr.saveMap("rel_map.pcd"));
    struct stat st;
    EXPECT_EQ(stat((dir + "/rel_map.pcd").c_str(), &st), 0);
    std::remove((dir + "/rel_map.pcd").c_str());
    std::remove(cfg.c_str());
}

TEST(PcdMapManagerTest, RootMapDirectoryIsNotRead) {
    const std::string dir = "/tmp/rosiwit_test_pcd_mapdir_legacy";
    ASSERT_EQ(system(("rm -rf '" + dir + "' && mkdir -p '" + dir + "'").c_str()), 0);
    const std::string cfg = dir + "/cfg.yaml";
    {
        std::ofstream f(cfg);
        f << "map_directory: " << dir << "\n";
    }
    // 探针: 一张确实存在于 dir 下的图。旧位置若还被读, 相对名就会按 dir 拼接而加载成功。
    CloudType probe;
    probe.push_back(mkPt(1.0f, 0.0f, 0.0f));
    probe.width = 1;
    probe.height = 1;
    ASSERT_EQ(pcl::io::savePCDFileBinary(dir + "/legacy_probe.pcd", probe), 0);

    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init(cfg));
    EXPECT_FALSE(mgr.loadMap("legacy_probe.pcd"));
    std::remove((dir + "/legacy_probe.pcd").c_str());
    std::remove(cfg.c_str());
}

// 长时间建图超过 max_submap_points 时不能再丢弃旧关键帧: 一旦丢弃会永久拒绝后端重建,
// 后续回环修正全部被回滚, 地图只能继续漂移/叠图.
TEST(PcdMapManagerTest, KeepsAllSubmapsForBackendRebuildBeyondPointCap) {
    const std::string dir = "/tmp/rosiwit_test_pcd_submap_cap";
    ASSERT_EQ(system(("rm -rf '" + dir + "' && mkdir -p '" + dir + "'").c_str()), 0);
    const std::string cfg = dir + "/cfg.yaml";
    {
        std::ofstream f(cfg);
        f << "mapping:\n  map_manager:\n    max_submap_points: 1\n";
    }
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init(cfg));

    KeyFrame kf1;
    kf1.pose.time = 1.0;
    kf1.pose.trans = V3D(0.0, 0.0, 0.0);
    kf1.pose.rot = M3D::Identity();
    kf1.cloud.reset(new CloudType());
    kf1.cloud->push_back(mkPt(0.0f, 0.0f, 0.0f));
    kf1.cloud->push_back(mkPt(0.0f, 1.0f, 0.0f));
    ASSERT_TRUE(mgr.addSubMap(kf1));

    KeyFrame kf2;
    kf2.pose.time = 2.0;
    kf2.pose.trans = V3D(1.0, 0.0, 0.0);
    kf2.pose.rot = M3D::Identity();
    kf2.cloud.reset(new CloudType());
    kf2.cloud->push_back(mkPt(1.0f, 0.0f, 0.0f));
    kf2.cloud->push_back(mkPt(1.0f, 1.0f, 0.0f));
    ASSERT_TRUE(mgr.addSubMap(kf2));

    std::vector<PoseStamped> corrected(2);
    corrected[0].time = 1.0;
    corrected[0].trans = V3D(0.2, 0.0, 0.0);
    corrected[0].rot = M3D::Identity();
    corrected[1].time = 2.0;
    corrected[1].trans = V3D(1.2, 0.0, 0.0);
    corrected[1].rot = M3D::Identity();
    EXPECT_TRUE(mgr.onBackendOptimized(corrected))
        << "submap cap must not disable loop-closure rebuild";
    std::remove(cfg.c_str());
}

// 动态点过滤只剔除"确实被观测到但帧数不足"的点; 观测表里没有的点 (载入/合并/append 的
// 旧底图) 不是单帧动态点, 不能按"未观测"删除.
TEST(PcdMapManagerTest, SaveMapDynamicFilterKeepsUnobservedPoints) {
    const std::string dir = "/tmp/rosiwit_test_pcd_dynamic";
    ASSERT_EQ(system(("rm -rf '" + dir + "' && mkdir -p '" + dir + "'").c_str()), 0);
    const std::string cfg = dir + "/cfg.yaml";
    {
        std::ofstream f(cfg);
        f << "mapping:\n  map_manager:\n    dynamic_min_views: 2\n    directory: " << dir << "\n";
    }
    const std::string in_pcd = dir + "/old.pcd";
    const std::string out_pcd = dir + "/out.pcd";
    {
        CloudType old_cloud;
        old_cloud.push_back(mkPt(10.0f, 0.0f, 0.0f));
        old_cloud.width = 1;
        old_cloud.height = 1;
        old_cloud.is_dense = false;
        ASSERT_EQ(pcl::io::savePCDFileBinary(in_pcd, old_cloud), 0);
    }
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init(cfg));
    ASSERT_TRUE(mgr.loadMap(in_pcd));          // observations 为空, global_map 有旧底图点

    KeyFrame kf1;
    kf1.pose.time = 1.0;
    kf1.pose.trans = V3D::Zero();
    kf1.pose.rot = M3D::Identity();
    kf1.cloud.reset(new CloudType());
    kf1.cloud->push_back(mkPt(2.0f, 0.0f, 0.0f));   // 两帧都观测到 -> 保留
    kf1.cloud->push_back(mkPt(5.0f, 0.0f, 0.0f));   // 只一帧观测到 -> 剔除
    ASSERT_TRUE(mgr.addSubMap(kf1));

    KeyFrame kf2 = kf1;
    kf2.pose.time = 2.0;
    kf2.cloud.reset(new CloudType());
    kf2.cloud->push_back(mkPt(2.0f, 0.0f, 0.0f));
    ASSERT_TRUE(mgr.addSubMap(kf2));

    ASSERT_TRUE(mgr.saveMap(out_pcd));
    CloudType saved;
    ASSERT_EQ(pcl::io::loadPCDFile(out_pcd, saved), 0);
    bool has_old = false, has_observed = false, has_single_view = false;
    for (const auto& p : saved.points) {
        if (std::fabs(p.x - 10.0f) < 0.05f) has_old = true;
        if (std::fabs(p.x - 2.0f) < 0.05f) has_observed = true;
        if (std::fabs(p.x - 5.0f) < 0.05f) has_single_view = true;
    }
    EXPECT_TRUE(has_old) << "pre-existing map point must not be dropped as unobserved";
    EXPECT_TRUE(has_observed) << "multi-view point must be kept";
    EXPECT_FALSE(has_single_view) << "single-view dynamic point must be removed";

    std::remove(cfg.c_str());
    std::remove(in_pcd.c_str());
    std::remove(out_pcd.c_str());
}

// 有整图但观测表为空 (刚 loadMap / replaceMap 带空观测) 时实时栅格线程不能解引用空 vector.
TEST(PcdMapManagerTest, RealtimeGridWithEmptyObservationsDoesNotCrash) {
    const std::string dir = "/tmp/rosiwit_test_pcd_rt_empty_obs";
    ASSERT_EQ(system(("rm -rf '" + dir + "' && mkdir -p '" + dir + "'").c_str()), 0);
    const std::string in_pcd = dir + "/old.pcd";
    {
        CloudType old_cloud;
        old_cloud.push_back(mkPt(10.0f, 0.0f, 0.0f));
        old_cloud.width = 1;
        old_cloud.height = 1;
        old_cloud.is_dense = false;
        ASSERT_EQ(pcl::io::savePCDFileBinary(in_pcd, old_cloud), 0);
    }
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));   // 默认 realtime_window_m_ > 0 (走窗口分支)
    ASSERT_TRUE(mgr.loadMap(in_pcd));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    std::shared_ptr<const GridInfo> snap;
    EXPECT_FALSE(mgr.pollRealtimeGrid(snap));
    std::remove(in_pcd.c_str());
}

// catkin_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main)
int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

TEST(PcdMapManagerTest, CorrectionsUseUniqueFrameTimesAndTheLatestMatchedAnchor) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    for (int i = 0; i < 3; ++i) {
        KeyFrame kf;
        kf.id = std::to_string(i);
        kf.pose.time = 1. + i;
        kf.pose.trans.x() = i;
        kf.cloud.reset(new CloudType);
        kf.cloud->push_back(mkPt(1.f, 0.f, 0.f));
        ASSERT_TRUE(mgr.addSubMap(kf));
    }
    PoseStamped a, b;
    a.time = 1.;
    b.time = 1.1;
    b.trans.x() = .1;
    EXPECT_FALSE(mgr.onBackendOptimized({a, b}));
    b.time = 2.;
    b.trans.x() = 1.3;
    ASSERT_TRUE(mgr.onBackendOptimized({b, a}));
    PoseStamped anchor;
    ASSERT_TRUE(mgr.getCorrectionAnchor(anchor));
    EXPECT_NEAR(.3, anchor.trans.x(), 1e-8);
    std::vector<Observation> obs;
    ASSERT_TRUE(mgr.getObservations(obs));
    ASSERT_EQ(3u, obs.size());
    EXPECT_NEAR(2.3, obs.back().origin.x(), 1e-8);
}
