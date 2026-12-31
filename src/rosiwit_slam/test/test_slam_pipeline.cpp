#include <gtest/gtest.h>
#include "slam_core/slam_pipeline.h"
#include "algorithms/localization/localization_pipeline.h"
#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/motion_prior/constant_velocity_prior.h"
#include "algorithms/localization/local_map/beam_visibility.h"
#include "slam_core/slam_factory.h"
#include "slam_core/map_files.h"
#include "slam_core/map_evidence.h"
#include "algorithms/map_store/working_map_io.h"
#include "legacy_working_map_fixture.h"

#include <sys/stat.h>
#include <unistd.h>

#include <sstream>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <cstdlib>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "algorithms/localization/maintainer/overlay_map_maintainer.h"

using namespace rosiwit_slam;

namespace {
// W 的公开刻度是 0～1；下面写的是格数（旧刻度），乘一格换算。期望值里的格数与归一化之前完全相同。
constexpr float kT = map_evidence::kTickUnit;
}

TEST(BeamVisibility, PhysicalOriginGuardUnknownAndDirectSupport) {
    BeamRays rays;
    BeamRay r;
    r.origin = Eigen::Vector3f(1.f,0.f,0.f);
    r.flags = kBeamValid | kBeamCarve;
    r.range = 3.f;
    rays.rays.push_back(r);
    const Eigen::Vector3f behind(4.4f,0.f,0.f);
    EXPECT_TRUE(BeamVisibility(rays).hidden(behind));
    EXPECT_FALSE(BeamVisibility(rays).hidden({4.2f,0.f,0.f}));
    EXPECT_FALSE(BeamVisibility(rays).hidden({4.5f,.2f,0.f}));
    EXPECT_FALSE(BeamVisibility(rays).hidden({3.f,0.f,0.f}));
    rays.rays.front().flags = kBeamValid;
    EXPECT_FALSE(BeamVisibility(rays).hidden(behind));
    rays.rays.front() = r;
    r.range = 3.4f;
    rays.rays.push_back(r);
    EXPECT_FALSE(BeamVisibility(rays).hidden(behind));
}

TEST(SlamPipeline, CreatePipeline) {
    auto pipe = std::make_unique<SlamPipeline>();
    EXPECT_FALSE(pipe->init("nonexistent.yaml"));
}

TEST(SlamPipeline, CreateFromFactory) {
    auto algo = SlamFactory::create("fast_lio2_pipeline");
    EXPECT_NE(algo, nullptr);
}

// ---- 雷达 -> IMU 外参: 只从 global.extrinsics 读 (2026-12-09) ----
// SlamPipeline 用它把定位模式输出的 body_cloud / world_cloud 转到 IMU 系 (handleLocalization);
// 与建图前端、定位管线读同一处配置 (见 test_extrinsic_config_location.cpp)。旧位置 (根节点
// r_il / t_il, ROS2 层以前写在这里) 不再读, 也没有"先读新位置、没有再读旧位置"的回退。
// ROS2 层从 TF 解析到外参时, 写进 override YAML 的就是 global.extrinsics 这一段。
// 配置里没有 modules 段时, init 读完模式和配置就返回 true, 不建任何模块。
namespace {

std::string writeCfg(const std::string& name, const std::string& text) {
    const std::string path = std::string("/tmp/") + name;
    std::ofstream f(path);
    f << text;
    return path;
}

// 绕 z 转 90 度 (行优先)
Eigen::Matrix3f rotZ90() {
    Eigen::Matrix3f R;
    R << 0, 0, 1, 0, 1, 0, -1, 0, 0;
    return R;
}

Eigen::Matrix4f transform(const Eigen::Matrix3f& R, const Eigen::Vector3f& t) {
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = t;
    return T;
}

}  // namespace

TEST(SlamPipeline, InitReadsLidarImuExtrinsicFromGlobalExtrinsics) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_new.yaml",
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "    imu_lidar_translation: [0.1, 0.2, 0.3]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    ASSERT_TRUE(pipe->getLidarToImu(T));
    const Eigen::Matrix4f want = transform(rotZ90(), Eigen::Vector3f(0.1f, 0.2f, 0.3f));
    EXPECT_TRUE(T.isApprox(want, 1e-6f)) << "got:\n" << T << "\nwant:\n" << want;
}

// 旧位置 (根节点 r_il / t_il) 不读
TEST(SlamPipeline, InitDoesNotReadLegacyRootLidarImuExtrinsic) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_legacy.yaml",
        "r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "t_il: [9.0, 8.0, 7.0]\n"
        "global:\n"
        "  startup_mode: idle\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    EXPECT_FALSE(pipe->getLidarToImu(T));
}

// 两处都有: 只认 global.extrinsics
TEST(SlamPipeline, InitIgnoresLegacyRootKeysWhenGlobalExtrinsicsPresent) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_both.yaml",
        "r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "t_il: [9.0, 8.0, 7.0]\n"
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n"
        "    imu_lidar_translation: [0.0, 0.0, 0.0905]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    ASSERT_TRUE(pipe->getLidarToImu(T));
    const Eigen::Matrix4f want =
        transform(Eigen::Matrix3f::Identity(), Eigen::Vector3f(0.0f, 0.0f, 0.0905f));
    EXPECT_TRUE(T.isApprox(want, 1e-6f)) << "got:\n" << T << "\nwant:\n" << want;
}

// 配置里没有外参: 没有这个变换 (定位模式输出的点云保持雷达系, 与改动前一致)
TEST(SlamPipeline, InitWithoutExtrinsicHasNoLidarImuTransform) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_none.yaml",
        "global:\n"
        "  startup_mode: idle\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    EXPECT_FALSE(pipe->getLidarToImu(T));
}

// 只有旋转 (平移缺失或格式不对): 旋转照用, 平移按 0 (与定位管线的读法一致)
TEST(SlamPipeline, InitExtrinsicRotationOnlyUsesZeroTranslation) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_rotonly.yaml",
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "    imu_lidar_translation: [0.1, 0.2]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    ASSERT_TRUE(pipe->getLidarToImu(T));
    const Eigen::Matrix4f want = transform(rotZ90(), Eigen::Vector3f::Zero());
    EXPECT_TRUE(T.isApprox(want, 1e-6f)) << "got:\n" << T << "\nwant:\n" << want;
}

// 旋转元素个数不对: 当作没有外参 (不越界读)
TEST(SlamPipeline, InitRejectsMalformedExtrinsicRotation) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_bad.yaml",
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0]\n"
        "    imu_lidar_translation: [0.1, 0.2, 0.3]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    EXPECT_FALSE(pipe->getLidarToImu(T));
}

// 用同步入口确定性地模拟后台计算过程中到达的新命令，无需依赖线程调度。
namespace rosiwit_slam {
struct LocalizationTestAccess {
    struct Candidate : IGlobalLocalizer {
        std::string name() const override { return "test"; }
        bool setMap(const std::string&, const CloudType::Ptr&) override { return true; }
        bool localize(const CloudType::Ptr&, GlobalCandidate& out) override {
            out.pose.trans.x() = 123.0;
            out.score = 1.0;
            return true;
        }
    };
    struct Refine : IScanMatcher {
        std::function<void()> during_match;
        std::string name() const override { return "test"; }
        void setTarget(const CloudType::Ptr&) override {}
        bool match(const CloudType::Ptr&, const PoseStamped& pose, MatchResult& out) override {
            during_match();
            out.pose = pose;
            out.fitness = 1.0;
            out.converged = true;
            return true;
        }
    };
    struct EnvProbe : IGlobalLocalizer {
        int updates = 0;
        int last_size = -1;
        std::string name() const override { return "env_probe"; }
        bool setMap(const std::string&, const CloudType::Ptr&) override { return true; }
        bool localize(const CloudType::Ptr&, GlobalCandidate&) override { return false; }
        void updateEnvironment(const CloudType::Ptr& ov) override {
            ++updates;
            last_size = ov ? static_cast<int>(ov->size()) : -1;
        }
    };
    static void runSearch(LocalizationPipeline& loc, std::function<void()> during_match) {
        loc.m_map.reset(new CloudType);
        loc.m_map->push_back(PointType{});
        loc.m_reloc_map_snap = loc.m_map;
        loc.m_reloc_ready = true;
        loc.m_relocalizer_name = "test";
        loc.m_relocalizer.reset(new Candidate);
        auto matcher = std::make_unique<Refine>();
        matcher->during_match = std::move(during_match);
        loc.m_global_matcher = std::move(matcher);
        loc.m_global_request = true;
        loc.m_global_scan = loc.m_map;
        loc.m_global_scan_valid = true;
        loc.m_global_scan_epoch = loc.m_reloc_epoch;
        loc.m_global_scan_generation = loc.m_global_generation.load();
        ASSERT_TRUE(loc.runGlobalRelocOnce());
    }

    // ---- 资格的升降在流水线里的落点 (任务书第 6 节; 2026-12-27, P3) ----
    // 帧边界: 升格的点进 provider, 降格的点从 provider 里删 (store 的删除交给帧尾)。
    static void verifyEligibilityPropagation() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        std::ofstream(config) << "localization:\n  pipeline:\n    relocalizer: none\n"
                                 "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                 "    matcher: pp_icp\n    local_map: keyframe_submap\n"
                                 "  local_map:\n    use_map_keyframes: true\n    voxel_resolution: 0.3\n"
                                 "  maintainer:\n    shadow: false\n";
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        auto& cfg = loc->m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        cfg.base_voxel_w = 128 * kT;
        cfg.match_w_min = 128 * kT;
        loc->m_maintainer->configure(cfg);
        MapData data;                              // 底图点不在观测射线上 (射线沿 y = 0)
        data.meta.map_id = folder + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType base{};
        base.x = 1.1f;
        base.y = 2.0f;
        k.cloud->push_back(base);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc->setMapData(data));
        const auto merge = [&](float x, float y, int n) {
            for (int i = 0; i < n; ++i) {
                PoseStamped pose;
                pose.time = 3.0;
                CloudType::Ptr c(new CloudType);
                PointType q{};
                q.x = x;
                q.y = y;
                c->push_back(q);
                auto job = wmMerge(*loc, pose, c);
                loc->onMapUpdateJob(job);
            }
        };
        const PoseStamped center;
        const auto countNovel = [](const CloudType::Ptr& t) {
            int n = 0;
            if (t)
                for (const auto& p : t->points)
                    if (std::fabs(p.x - 4.1f) < 1e-3f && std::fabs(p.y) < 1e-3f) ++n;
            return n;
        };
        const auto inTarget = [&] {
            std::vector<float> w;
            const CloudType::Ptr t = loc->buildAnchoredTarget(center, &w);
            EXPECT_EQ(w.size(), t->size());
            return countNovel(t);
        };
        const auto inProvider = [&] {
            std::vector<float> w;
            return countNovel(loc->m_local_map->getLocalMap(center, w));
        };

        merge(4.1f, 0.0f, 20);                   // 新结构 (4.1, 0, 0): 每帧一票, 160/255 >= 128: 升格
        EXPECT_EQ(inProvider(), 0) << "升格的通知还没到帧边界";
        EXPECT_EQ(inTarget(), 0);
        loc->applyEligibilityChanges();
        EXPECT_EQ(inProvider(), 1);
        EXPECT_EQ(inTarget(), 1);

        cfg.novel_min_cluster = 1000;            // 远处的端点不要当新结构
        loc->m_maintainer->configure(cfg);
        const uint64_t tgt0 = loc->m_maintainer->targetRevision();
        merge(8.1f, 0.0f, 5);                    // 5 张穿透 (光束正中穿过): 160 -> 120 < 128: 退出匹配
        EXPECT_GT(loc->m_maintainer->targetRevision(), tgt0);
        EXPECT_EQ(inTarget(), 0) << "建目标时做有效性过滤: 不等帧边界";
        EXPECT_EQ(inProvider(), 1) << "provider 里的点要等帧边界才删";
        loc->applyEligibilityChanges();
        EXPECT_EQ(inProvider(), 0);

        merge(4.1f, 0.0f, 2);                    // 回升到 136: 恢复 (帧边界把点重新加进 provider)
        loc->applyEligibilityChanges();
        EXPECT_EQ(inTarget(), 1);
        EXPECT_EQ(inProvider(), 1) << "重新升格只插一次, 没有重复点";
        loc->applyEligibilityChanges();
        merge(4.1f, 0.0f, 1);
        loc->applyEligibilityChanges();
        EXPECT_EQ(inProvider(), 1) << "已在目标里的点不重复通知";
    }

    // store 路径 (radius_submap): 降格的点由地图更新线程交给 store 删除增量, 帧尾删掉。
    static void verifyStoreErasesDemotedPoints() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        std::ofstream(config) << "localization:\n  map_store: pcd\n  pipeline:\n    relocalizer: none\n"
                                 "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                 "    matcher: pp_icp\n    local_map: radius_submap\n"
                                 "  maintainer:\n    shadow: false\n";
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        auto& cfg = loc->m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        cfg.base_voxel_w = 128 * kT;
        cfg.match_w_min = 128 * kT;
        loc->m_maintainer->configure(cfg);
        MapData data;
        data.meta.map_id = folder + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType base{};
        base.x = 1.1f;
        base.y = 2.0f;
        k.cloud->push_back(base);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc->setMapData(data));
        const auto merge = [&](float x, int n) {
            for (int i = 0; i < n; ++i) {
                PoseStamped pose;
                pose.time = 3.0;
                CloudType::Ptr c(new CloudType);
                PointType q{};
                q.x = x;
                c->push_back(q);
                auto job = wmMerge(*loc, pose, c);
                loc->onMapUpdateJob(job);
            }
        };
        const auto lifelong = [&] {
            MapUpdateWorker::Job job{MapUpdateWorker::Kind::Lifelong, {}, {}, {}};
            job.gen = loc->m_map_gen.load();
            loc->onMapUpdateJob(job);
        };
        const auto inStore = [&] {
            const CloudType::Ptr q = loc->m_store->queryRadius(Eigen::Vector3d(4.1, 0.0, 0.0), 0.05);
            int n = 0;
            if (q)
                for (const auto& p : q->points)
                    if (std::fabs(p.x - 4.1f) < 1e-3f) ++n;
            return n;
        };
        const auto frameEnd = [&] { loc->applyStoreBatches(); };
        ASSERT_TRUE(loc->m_store);
        merge(4.1f, 20);
        ASSERT_TRUE(loc->m_matcher->usesStore());
        EXPECT_NE(loc->m_cached_target_rev, loc->m_maintainer->targetRevision());
        frameEnd();
        EXPECT_EQ(loc->m_cached_target_rev, loc->m_maintainer->targetRevision());
        EXPECT_EQ(inStore(), 1) << "升格的点进了 store";
        cfg.novel_min_cluster = 1000;
        loc->m_maintainer->configure(cfg);
        merge(8.1f, 5);                          // 160 -> 120: 退出匹配
        lifelong();
        {
            std::lock_guard<std::mutex> lk(loc->m_store_delta_mu);
            ASSERT_FALSE(loc->m_store_batches.empty());
            auto e = loc->m_store_batches.back().erase;
            EXPECT_TRUE(e && e->size() == 1u);
        }
        EXPECT_NE(loc->m_cached_target_rev, loc->m_maintainer->targetRevision());
        frameEnd();
        EXPECT_EQ(loc->m_cached_target_rev, loc->m_maintainer->targetRevision());
        EXPECT_EQ(inStore(), 0) << "降格的点从 store 里删掉";
        merge(4.1f,5);
        lifelong();
        merge(8.1f,5);
        lifelong();
        frameEnd();
        EXPECT_EQ(inStore(),0) << "同一帧尾按批次先升后降，不复活";
    }

    // 配置: volatility_* 逐键校验, 一个键不合法只拒绝它自己。
    static void verifyVolatilityConfig() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config,
                      "    volatility_mode: apply\n    volatility_half_life: 12.5\n    volatility_enter: 0.7\n"
                      "    volatility_exit: 0.25\n    volatility_range: 20.0\n");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const auto& cfg = loc->m_maintainer_cfg;
        EXPECT_EQ(cfg.volatility_mode, 2);
        EXPECT_DOUBLE_EQ(cfg.volatility_half_life, 12.5);
        EXPECT_FLOAT_EQ(cfg.volatility_enter, 0.7f);
        EXPECT_FLOAT_EQ(cfg.volatility_exit, 0.25f);
        EXPECT_DOUBLE_EQ(cfg.volatility_range, 20.0);
        EXPECT_EQ(loc->m_maintainer->volatilityStats().mode, rosiwit_slam::change_learning::Mode::Apply);

        const std::string bad = root + "/bad.yaml";
        wmWriteConfig(bad,
                      "    volatility_mode: sometimes\n    volatility_half_life: 0\n    volatility_enter: 0.1\n"
                      "    volatility_exit: 0.2\n    volatility_range: -1\n");
        auto loc2 = wmPipe(bad);
        ASSERT_TRUE(loc2);
        const auto& c2 = loc2->m_maintainer_cfg;
        EXPECT_EQ(c2.volatility_mode, 0) << "拼错的模式回落到 off";
        EXPECT_DOUBLE_EQ(c2.volatility_half_life, rosiwit_slam::map_evidence::kVolatilityHalfLife);
        EXPECT_FLOAT_EQ(c2.volatility_enter, rosiwit_slam::map_evidence::kVolatilityEnter) << "exit < enter 不成立: 拒绝 enter";
        EXPECT_FLOAT_EQ(c2.volatility_exit, rosiwit_slam::map_evidence::kVolatilityExit);
        EXPECT_DOUBLE_EQ(c2.volatility_range, rosiwit_slam::map_evidence::kVolatilityRangeM);
        EXPECT_EQ(loc2->m_maintainer->volatilityStats().mode, rosiwit_slam::change_learning::Mode::Off);
        EXPECT_NE(loc2->debugStatsJson().find("\"q_support\":"), std::string::npos) << "调试 JSON 带旁算诊断";

        // 只写大 exit (enter 用默认): 两键读完再核对一次, 拒绝 exit 并报错, 不让学习器静默整组回落
        const std::string bad2 = root + "/bad2.yaml";
        wmWriteConfig(bad2, "    volatility_exit: 0.9\n    volatility_half_life: [8]\n    volatility_range: {a: 1}\n");
        auto loc3 = wmPipe(bad2);
        ASSERT_TRUE(loc3) << "取值不是标量也只拒绝那个键, 不让异常冒出 init";
        EXPECT_FLOAT_EQ(loc3->m_maintainer_cfg.volatility_exit, rosiwit_slam::map_evidence::kVolatilityExit);
        EXPECT_FLOAT_EQ(loc3->m_maintainer_cfg.volatility_enter, rosiwit_slam::map_evidence::kVolatilityEnter);
        EXPECT_DOUBLE_EQ(loc3->m_maintainer_cfg.volatility_half_life, rosiwit_slam::map_evidence::kVolatilityHalfLife);
        EXPECT_DOUBLE_EQ(loc3->m_maintainer_cfg.volatility_range, rosiwit_slam::map_evidence::kVolatilityRangeM);

        // 两个都显式写且 exit >= enter: 拒绝 enter, exit 保留
        const std::string bad3 = root + "/bad3.yaml";
        wmWriteConfig(bad3, "    volatility_exit: 0.7\n    volatility_enter: 0.6\n");
        auto loc4 = wmPipe(bad3);
        ASSERT_TRUE(loc4);
        EXPECT_FLOAT_EQ(loc4->m_maintainer_cfg.volatility_exit, 0.7f);
        EXPECT_FLOAT_EQ(loc4->m_maintainer_cfg.volatility_enter, rosiwit_slam::map_evidence::kVolatilityEnter);
    }

    // 存盘带完整 meta: apply 下学到的 V 与状态位写进文件, 读回与内存逐点相同; 只变 V 的一轮也能请求保存。
    static void verifySaveCarriesVolatility() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "    volatility_mode: apply\n");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        auto& cfg = loc->m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 1;
        cfg.view_min_trans = 2.0;
        cfg.view_min_rot_deg = 180.0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.volatility_range = 0.5;
        loc->m_maintainer->configure(cfg);
        MapData data;
        data.meta.map_id = folder + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType base{};
        base.x = 5.0f;
        k.cloud->push_back(base);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc->setMapData(data));
        // 一次访问 (块 (1, 0) 旁边两个相距 2 m 的视角, 走远 2.5 m 之外再走 2.5 m), 1 m/s
        double t = 10.0;
        double last_x = 4.6, last_y = 0.0;
        const auto look = [&](double x, double y) {
            t += std::hypot(x - last_x, y - last_y);   // 1 m/s: 不触发访问跟踪的中断检测
            last_x = x;
            last_y = y;
            PoseStamped pose;
            pose.rot = Eigen::Matrix3d::Identity();
            pose.trans = Eigen::Vector3d(x, y, 0.0);
            pose.time = t;
            CloudType::Ptr c(new CloudType);
            PointType q{};
            q.x = 5.0f;                        // Merge 任务的点云是世界系: 端点正中底图点 (5, 0, 0)
            q.y = 0.0f;
            c->push_back(q);
            auto job = wmMerge(*loc, pose, c);
            loc->onMapUpdateJob(job);
        };
        const auto visit = [&] {
            look(4.6, 0.0);
            look(6.6, 0.0);
            look(6.6, -3.0);
            look(6.6, -5.5);
        };
        visit();
        visit();
        const float learned = loc->m_model->meta[0].v;
        ASSERT_NE(learned, 0.5f);
        ASSERT_TRUE(wmDriveSave(*loc));
        MapModel saved;
        WorkingMapLoadResult info;
        ASSERT_TRUE(saved.load(workingMapPath(folder + "/map"), &info));
        ASSERT_EQ(saved.size(), loc->m_model->size());
        for (size_t i = 0; i < saved.size(); ++i) {
            EXPECT_FLOAT_EQ(saved.meta[i].v, loc->m_model->meta[i].v);
            EXPECT_EQ(saved.meta[i].flags, loc->m_model->meta[i].flags);
        }
        EXPECT_EQ(rosiwit_slam::map_evidence::decodeState(saved.meta[0].flags), rosiwit_slam::map_evidence::OccState::Confirmed);
    }

    // T12: 重启后匹配点集合及状态与已提交版本相同 —— 同一份工作图 (一个易变点) 在 apply 下在线与重启后目标一致;
    // 在线切到 off 恢复, 切回 apply 再隔离。
    static void verifyRestartMatchesOnlineEligibility() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "    volatility_mode: apply\n");
        const std::string working = workingMapPath(folder + "/map");
        {
            MapModel wm;
            PointType a{};
            a.x = 5.0f;
            PointType b = a;
            b.x = 6.0f;
            wm.push(a, VoxelMeta{VoxelMeta::kStatic, 128.0f * kT, 0.25f});
            wm.push(b, VoxelMeta{static_cast<uint8_t>(VoxelMeta::kStatic | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile),
                                 128.0f * kT, 0.9f});
            ASSERT_TRUE(wm.save(working));     // 上次会话 (apply) 写出的工作图
        }
        const PoseStamped center;
        const auto countX = [&](LocalizationPipeline& loc, float x) {
            const CloudType::Ptr t = loc.buildAnchoredTarget(center);
            int n = 0;
            if (t)
                for (const auto& p : t->points)
                    if (std::fabs(p.x - x) < 1e-3f && std::fabs(p.y) < 1e-3f) ++n;
            return n;
        };
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {5.0f, 6.0f})));   // 工作图文件已存在: 读它
        ASSERT_EQ(loc->m_model->size(), 2u);
        EXPECT_EQ(countX(*loc, 5.0f), 1);
        EXPECT_EQ(countX(*loc, 6.0f), 0) << "apply: 易变点退出匹配";
        loc->m_maintainer->setVolatilityMode(rosiwit_slam::change_learning::Mode::Off);
        loc->applyEligibilityChanges();
        EXPECT_EQ(countX(*loc, 6.0f), 1) << "off: 恢复";
        loc->m_maintainer->setVolatilityMode(rosiwit_slam::change_learning::Mode::Apply);
        loc->applyEligibilityChanges();
        EXPECT_EQ(countX(*loc, 6.0f), 0) << "apply: 再隔离";

        auto loc2 = wmPipe(config);                 // 重启: 同一文件, 同一配置
        ASSERT_TRUE(loc2);
        ASSERT_TRUE(loc2->setMapData(wmMapData(folder + "/map", {5.0f, 6.0f})));
        EXPECT_EQ(countX(*loc2, 5.0f), countX(*loc, 5.0f));
        EXPECT_EQ(countX(*loc2, 6.0f), countX(*loc, 6.0f)) << "重启后的目标与在线 apply 相同";
    }

    // 重定位器收到的环境点云不含退出匹配资格的点 (任务书第 6 节); 降格不改变点集版本, 匹配目标版本变了也要刷新。
    static void verifyRelocalizerExcludesUnmatchable() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        auto& cfg = loc->m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        cfg.base_voxel_w = 128 * kT;
        cfg.match_w_min = 128 * kT;
        loc->m_maintainer->configure(cfg);
        MapData data;
        data.meta.map_id = folder + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType base{};
        base.x = 1.1f;
        base.y = 2.0f;
        k.cloud->push_back(base);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc->setMapData(data));
        auto probe = std::make_unique<EnvProbe>();
        auto* raw = probe.get();
        loc->m_relocalizer = std::move(probe);
        loc->m_relocalizer_name = "env_probe";
        const auto merge = [&](float x, int n) {
            for (int i = 0; i < n; ++i) {
                PoseStamped pose;
                pose.time = 3.0;
                CloudType::Ptr c(new CloudType);
                PointType q{};
                q.x = x;
                c->push_back(q);
                auto job = wmMerge(*loc, pose, c);
                loc->onMapUpdateJob(job);
            }
        };
        const auto lifelong = [&] {
            MapUpdateWorker::Job job{MapUpdateWorker::Kind::Lifelong, {}, {}, {}};
            job.gen = loc->m_map_gen.load();
            loc->onMapUpdateJob(job);
        };
        merge(4.1f, 20);                      // 新结构 160/255: 升格
        lifelong();
        EXPECT_GT(raw->last_size, 0) << "升格的点交给重定位器";
        cfg.novel_min_cluster = 1000;
        loc->m_maintainer->configure(cfg);
        merge(8.1f, 5);                       // 160 -> 120: 退出匹配
        lifelong();
        EXPECT_EQ(raw->last_size, 0) << "退出匹配的点不再交给重定位器 (降格不改变点集版本, 靠匹配目标版本触发刷新)";
    }

    // 后台建好的目标的交接规则: 手里没有目标就交接; 有的话备用的不比它旧就交接, 更旧的不交接。
    static void verifySpareSwapRule() {
        EXPECT_TRUE(LocalizationPipeline::spareShouldReplace(false, 0, 0));
        EXPECT_TRUE(LocalizationPipeline::spareShouldReplace(true, 7, 5));
        EXPECT_TRUE(LocalizationPipeline::spareShouldReplace(true, 5, 5));
        EXPECT_FALSE(LocalizationPipeline::spareShouldReplace(true, 4, 5));
    }

    // ---- 大变化区 (2026-12-27, P4; 任务书 5.2; 桥接设计第 3、5 节) ----
    // 带非对称柱子的 8 m 房间 (墙角 + 柱子: 法向至少两个扇区, 跨度够, 能被独立验证约束)。
    static PointType p4Pt(float x, float y, float z, float nx = 0.f, float ny = 0.f, float nz = 0.f) {
        PointType p{};
        p.x = x;
        p.y = y;
        p.z = z;
        p.normal_x = nx;
        p.normal_y = ny;
        p.normal_z = nz;
        p.curvature = 0.f;
        return p;
    }
    // 8 m 房间: 两侧长墙上是不规则分布的门洞 (沿墙平移对不齐门洞边, 也不构成周期), 加不对称的柱子。
    // 远墙 x = 8 与门洞边是横向特征; 墙面法向朝内。
    static CloudType::Ptr p4Room(bool with_normals = true) {
        CloudType::Ptr c(new CloudType());
        const double S = 8.0;
        const float n = with_normals ? 1.f : 0.f;      // 没有法向的底图: 独立验证的扇区数为 0, 不会通过
        const double gaps0[2][2] = {{2.6, 3.6}, {5.5, 6.7}};                  // y = 0 墙上的门洞
        const double gaps8[3][2] = {{1.8, 3.0}, {4.6, 5.2}, {6.4, 7.6}};      // y = 8 墙上的门洞
        auto in_gap = [](const double (*gaps)[2], int k, double t) {
            for (int i = 0; i < k; ++i)
                if (t > gaps[i][0] && t < gaps[i][1]) return true;
            return false;
        };
        for (double t = 0.0; t <= S + 1e-9; t += 0.1)
            for (double z = 0.2; z <= 2.0 + 1e-9; z += 0.2) {
                if (!in_gap(gaps0, 2, t)) c->push_back(p4Pt(static_cast<float>(t), 0.f, static_cast<float>(z), 0.f, n));
                if (!in_gap(gaps8, 3, t)) c->push_back(p4Pt(static_cast<float>(t), static_cast<float>(S), static_cast<float>(z), 0.f, -n));
                c->push_back(p4Pt(0.f, static_cast<float>(t), static_cast<float>(z), n, 0.f));
                c->push_back(p4Pt(static_cast<float>(S), static_cast<float>(t), static_cast<float>(z), -n, 0.f));
            }
        const double base[5][2] = {{2.3, 2.2}, {3.1, 5.4}, {6.2, 4.1}, {5.2, 0.35}, {6.0, 7.5}};
        for (const auto& a : base)
            for (double z = 0.0; z <= 2.0 + 1e-9; z += 0.1)
                for (double ang = 0.0; ang < 6.28; ang += 0.3)
                    c->push_back(p4Pt(static_cast<float>(a[0] + 0.2 * std::cos(ang)),
                                      static_cast<float>(a[1] + 0.2 * std::sin(ang)), static_cast<float>(z),
                                      static_cast<float>(std::cos(ang)) * n, static_cast<float>(std::sin(ang)) * n));
        c->width = static_cast<uint32_t>(c->size());
        c->height = 1;
        return c;
    }
    // 机器人在 (4,4) 的车体系扫描: 整个房间
    static CloudType::Ptr p4RoomScan(bool with_normals = true) {
        const CloudType::Ptr room = p4Room(with_normals);
        CloudType::Ptr s(new CloudType());
        for (const auto& p : room->points)
            s->push_back(p4Pt(p.x - 4.f, p.y - 4.f, p.z, p.normal_x, p.normal_y, p.normal_z));
        s->width = static_cast<uint32_t>(s->size());
        s->height = 1;
        return s;
    }
    // 突发遮挡 (前向 180° 视场, 机器人在 (4,4) 面朝 +x; 激光器装在高处, 看得到货堆顶面和它上方的远墙上沿):
    // 正前方 0.3 m 处出现一堆货物 —— 3 m 厚、6 m 宽、1.5 m 高, 挡住了前面大半个房间的下半部分;
    // 还能看到的底图: 两侧墙带门洞的一段、远墙的上沿与两侧、两根柱子。
    // 体素化后按面积算, 底图 (房间) 只能解释约一半扫描点: 分数 0.5 左右, 低于接受线 0.60, 高于桥接写入下限 0.35。
    static CloudType::Ptr p4OcclusionScan(bool with_normals = true, float kTop = 1.5f) {
        const CloudType::Ptr room = p4Room(with_normals);
        CloudType::Ptr s(new CloudType());
        const float kFront = 0.3f, kBack = 3.3f, kHalf = 3.0f;
        for (const auto& p : room->points) {
            const float bx = p.x - 4.f, by = p.y - 4.f;
            if (bx < -0.2f) continue;                                      // 视场外 (身后)
            if (bx > kFront && std::fabs(by) < kHalf && p.z < kTop) continue;   // 被货物挡住 (顶面以下)
            s->push_back(p4Pt(bx, by, p.z, p.normal_x, p.normal_y, p.normal_z));
        }
        for (double y = -kHalf; y <= kHalf + 1e-6; y += 0.1)
            for (double z = 0.2; z <= kTop + 1e-6; z += 0.1)
                s->push_back(p4Pt(kFront, static_cast<float>(y), static_cast<float>(z), -1.f, 0.f, 0.f));   // 前面
        for (double x = kFront; x <= kBack + 1e-6; x += 0.1)
            for (double y = -kHalf; y <= kHalf + 1e-6; y += 0.1)
                s->push_back(p4Pt(static_cast<float>(x), static_cast<float>(y), kTop, 0.f, 0.f, 1.f));      // 顶面
        s->width = static_cast<uint32_t>(s->size());
        s->height = 1;
        return s;
    }
    static MatchResult p4Res(double fitness, bool converged = true) {
        MatchResult r;
        r.fitness = fitness;
        r.fitness_all = fitness;
        r.converged = converged;
        r.inliers = 500;
        return r;
    }
    // 直接喂桥接状态机 (不经 onLidar): 开关关着时只旁算。
    static void verifyMovingCorridorRelock() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto cfg = root + "/test.yaml";
        wmWriteConfig(cfg, "");
        auto loc = wmPipe(cfg);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.f, 6.f})));
        loc->m_status = ILocalization::LOCALIZED;
        loc->m_prior = std::make_unique<ConstantVelocityPrior>();
        PoseStamped p;
        p.trans.x() = 5.;
        p.time = 1.;
        loc->m_prior->onMatch(p);
        p.trans.x() += .05;
        p.time = 1.1;
        loc->m_prior->onMatch(p);
        loc->m_pose = p;
        loc->m_on_submap = loc->m_have_submap_anchor = true;
        loc->m_session_map.reset(p, p.time);
        loc->m_anchor_weak_streak = 5;
        const auto epoch = loc->m_submap_epoch.load();
        const auto predicted = loc->m_prior->predict(1.2);
        ASSERT_GT(predicted.trans.x(), p.trans.x());
        CorridorRelockResult r;
        r.offset_along = .8;
        r.weak_dir = V3D(1., 0., .01);
        r.target_rev = loc->m_maintainer->targetRevision();
        loc->m_elevator_lock.store(true);
        EXPECT_FALSE(loc->applyCorridorOffset(1.2, r));
        loc->m_elevator_lock.store(false);
        loc->m_reanchor_rollback.valid = true;
        EXPECT_FALSE(loc->applyCorridorOffset(1.2, r));
        loc->clearReanchorRollback();
        ASSERT_TRUE(loc->applyCorridorOffset(1.2, r));
        EXPECT_NEAR(loc->m_pose.trans.x(), predicted.trans.x() + .8, 1e-8);
        EXPECT_NEAR(loc->m_pose.trans.z(), p.trans.z(), 1e-8);
        EXPECT_DOUBLE_EQ(loc->m_pose.time, 1.2);
        EXPECT_FALSE(loc->m_session_map.active());
        EXPECT_FALSE(loc->m_on_submap);
        EXPECT_FALSE(loc->m_have_submap_anchor);
        EXPECT_GT(loc->m_submap_epoch.load(), epoch);
        EXPECT_EQ(loc->m_anchor_weak_streak, 0);
        EXPECT_FALSE(loc->m_out_lim_bypass);
    }

    static void verifyRejectedRollback() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto cfg = root + "/test.yaml";
        wmWriteConfig(cfg, "");
        auto loc = wmPipe(cfg);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.f, 6.f})));
        struct Reject : IScanMatcher {
            std::string name() const override { return "reject"; }
            void setTarget(const CloudType::Ptr&) override {}
            bool match(const CloudType::Ptr&, const PoseStamped& guess, MatchResult& res) override {
                res.pose = guess;
                return false;
            }
        };
        loc->m_matcher = std::make_unique<Reject>();
        loc->m_prior = std::make_unique<ConstantVelocityPrior>();
        loc->m_fusion = std::make_unique<EkfPoseFusion>();
        PoseStamped p;
        p.trans.x() = 5.;
        p.time = 1.;
        loc->m_initialized.store(true);
        loc->m_status = ILocalization::LOCALIZED;
        loc->m_pose = p;
        loc->m_prior->reset(p);
        loc->m_fusion->reset(p);
        loc->m_out_lim_prev = p;
        loc->m_out_lim_valid = true;
        loc->m_out_lim_bypass = false;
        loc->m_out_v_max = 2.;
        loc->m_accept_cfg.consistent_frames = 1;
        loc->m_guard_mode = SlipMode::Off;
        loc->m_reanchor_rollback.valid = true;
        loc->m_reanchor_rollback.time = p.time;
        loc->m_reanchor_rollback.applied_correction(0, 3) = .8;
        loc->m_reanchor_rollback.base_before = .5;
        loc->m_reanchor_rollback.base_after = .9;
        loc->m_reanchor_rollback_active.store(true);
        loc->m_reanchor_valid = true;
        loc->m_reanchor_result.converged = true;
        loc->m_reanchor_input = loc->m_reanchor_result.pose = p;
        loc->m_reanchor_base_before = .1;
        loc->m_reanchor_base_after = .1;
        loc->m_reanchor_captured = std::chrono::steady_clock::now().time_since_epoch().count();
        loc->m_reanchor_gen = loc->m_global_generation.load();
        loc->m_reanchor_segment = loc->m_probe_segment.load();
        loc->m_reanchor_target_rev = loc->m_maintainer->targetRevision();
        const auto version = loc->m_corridor_pose_version;
        LidarFrame frame;
        frame.cloud = p4RoomScan();
        frame.start_time = 1.;
        frame.end_time = 1.1;
        loc->onLidar(frame);
        ASSERT_FALSE(loc->m_reanchor_rollback.valid);
        EXPECT_GT(loc->m_corridor_pose_version, version);
        EXPECT_NEAR(loc->m_pose.trans.x(), 4.8, 1e-6) << "发布限速";
        EXPECT_NEAR(loc->m_prior->predict(1.1).trans.x(), 4.2, 1e-6);
        EXPECT_NEAR(loc->m_fusion->predict(1.1).trans.x(), 4.2, 1e-6);
        EXPECT_NEAR(loc->m_deskew_prev_pose.trans.x(), 4.2, 1e-6);
        for (int i = 2; i <= 5; ++i) {
            frame.start_time = frame.end_time;
            frame.end_time = 1. + .1*i;
            loc->onLidar(frame);
        }
        EXPECT_NEAR(loc->m_pose.trans.x(), 4.2, 1e-6) << "拒配帧不得把回滚冲掉";
    }

    static void verifyProbeBoundaries() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto cfg = root + "/test.yaml";
        wmWriteConfig(cfg, "");
        auto loc = wmPipe(cfg);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.f, 6.f})));
        using Clock = std::chrono::steady_clock;
        const auto now = Clock::now();
        const auto rev = loc->m_maintainer->targetRevision();
        loc->m_monitor_cfg.degraded_fitness = 0.7;
        const auto can_drop = [&] { return loc->baseCanCarry(loc->freshBaseSupport()); };
        loc->m_base_support = {0.2, 0.99, now.time_since_epoch().count(), rev};
        EXPECT_FALSE(can_drop()) << "未采纳的高分候选不能取代当前位姿";
        loc->m_base_support.before = 0.9;
        EXPECT_TRUE(can_drop());
        // 后台刚发布时无需等下一次激光，超时也不能冻结在旧高分。
        EXPECT_NE(loc->debugStatsJson().find("\"fitness_base\": 0.9"), std::string::npos);
        loc->m_base_support.target_rev = rev + 1;
        EXPECT_FALSE(can_drop());
        loc->m_base_support.target_rev = rev;
        loc->m_base_support.captured = (now - std::chrono::seconds(10)).time_since_epoch().count();
        EXPECT_FALSE(can_drop());
        EXPECT_NE(loc->debugStatsJson().find("\"fitness_base\": null"), std::string::npos);
        loc->m_base_support.captured = (now + std::chrono::seconds(10)).time_since_epoch().count();
        EXPECT_FALSE(can_drop());
        loc->m_base_support.captured = now.time_since_epoch().count();
        loc->m_base_credible_streak = 2;
        loc->m_reanchor_valid = true;
        const auto old = loc->m_probe_segment.load();
        loc->advanceProbeSegment();
        EXPECT_NE(old, loc->m_probe_segment.load());
        EXPECT_EQ(0, loc->m_base_credible_streak);
        EXPECT_FALSE(loc->m_reanchor_valid);
        EXPECT_FALSE(can_drop());
        EXPECT_LT(loc->freshBaseSupport().after, 0.);
    }

    static void verifyCorridorTarget() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto cfg = root + "/test.yaml";
        wmWriteConfig(cfg, "");
        auto loc = wmPipe(cfg);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.f, 6.f})));
        loc->m_status = ILocalization::LOCALIZED;
        loc->m_on_submap = true;
        loc->m_corridor_base_only = true;
        loc->m_cached_target_joint = true;
        loc->m_cached_epoch = loc->m_submap_epoch.load();
        EXPECT_TRUE(loc->wantsJointTarget());
        EXPECT_TRUE(loc->sessionTargetCurrent());
        loc->bumpSubmapEpoch();
        EXPECT_FALSE(loc->sessionTargetCurrent());
        loc->m_cached_epoch = loc->m_submap_epoch.load();
        CorridorConfig c;
        c.enabled = true;
        c.suspect_frames = 3;
        c.enter_travel_m = 0.5;
        c.ratio_enter = 0.06;
        loc->m_corridor.configure(c);
        loc->m_corridor.reset();
        CorridorInput in;
        in.converged = in.trans_valid = true;
        in.trans_ratio = 0.02;
        in.weak_dir = Eigen::Vector3d::UnitX();
        for (int i = 0; i <= 6; ++i) {
            in.time = i * 0.1;
            in.pos = Eigen::Vector3d(i * 0.2, 0., 0.);
            loc->m_corridor.update(in);
        }
        ASSERT_EQ(CorridorState::Corridor, loc->m_corridor.state());
        EXPECT_FALSE(loc->wantsJointTarget());
        EXPECT_FALSE(loc->sessionTargetCurrent());
        loc->m_cached_target_joint = false;
        loc->updateSnapshotLocked(-1., 0., false);
        auto js = loc->debugStatsJson();
        EXPECT_NE(js.find("\"target_source\": \"working_map\""), std::string::npos);
        EXPECT_NE(js.find("\"submap_bridge_active\": true"), std::string::npos);
        loc->m_corridor_base_only = false;
        EXPECT_TRUE(loc->wantsJointTarget());
        loc->m_on_submap = false;
        loc->m_cached_target_joint = true;
        EXPECT_FALSE(loc->sessionTargetCurrent());
        loc->updateSnapshotLocked(-1., 0., false);
        js = loc->debugStatsJson();
        EXPECT_NE(js.find("\"target_source\": \"joint\""), std::string::npos);
        EXPECT_NE(js.find("\"submap_bridge_active\": false"), std::string::npos);
    }

    static void verifyAnchorBootstrap() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto cfg = root + "/test.yaml";
        wmWriteConfig(cfg, "");
        auto loc = wmPipe(cfg);
        ASSERT_TRUE(loc);
        loc->m_local_map_cfg.anchor_hold = true;
        loc->m_local_map_cfg.anchor_max_lag = 1.;
        PoseStamped guess;
        guess.trans.x() = 32.;
        MatchResult r;
        loc->updateTargetAnchor(guess, r, false, 32., -1.);
        EXPECT_FALSE(loc->m_have_submap_anchor);
        r.pose = guess;
        r.fitness = 1.;
        r.converged = true;
        loc->updateTargetAnchor(guess, r, true, 0., -1.);
        ASSERT_TRUE(loc->m_have_submap_anchor);
        guess.trans.x() += 2.;
        loc->updateTargetAnchor(guess, r, false, 2., 2.);
        EXPECT_DOUBLE_EQ(34., loc->m_submap_anchor.trans.x());
    }

    static void verifyBridgeShadow() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.0f, 6.0f, 7.0f})));
        loc->m_status = ILocalization::LOCALIZED;
        const CloudType::Ptr scan = p4RoomScan();
        const PoseStamped pose;                                   // 单位位姿
        // 流水线状态的快照: 旁算前后除了诊断成员, 什么都不能变
        const auto w0 = loc->m_maintainer->version();
        const size_t kf0 = loc->m_session_map.keyframes();
        const int status0 = loc->m_status.load();
        loc->m_base_support.before = 0.90;                         // 旁算不能作废探测值 (开关打开时进准备才会作废)
        double t = 0.0;
        for (int i = 0; i < 10; ++i) loc->runBridge(p4Res(0.90), true, scan, pose, t += 0.1, false);
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Trusted);
        for (int i = 0; i < 6; ++i) loc->runBridge(p4Res(0.65), false, scan, pose, t += 0.1, false);
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Prepare) << "旁算: 0.5 s 的弱帧后进入准备";
        EXPECT_TRUE(loc->m_frozen_stable.empty()) << "直接驱动 runBridge 时流水线还没有目标: 冻结为空, 不做验证";
        loc->m_cached_target_joint = true;                       // 开关打开时这时已切到联合目标: 它的分数是自证的
        // 给一个非空的冻结点集 (正常来自手里的目标), 看旁算的节流: 10 帧里只做 5 帧一次的验证, 不是每帧
        {
            const CloudType::Ptr room = p4Room();
            const std::vector<float> w(room->size(), 1.0f);
            loc->m_frozen_stable = stable_verify::freezeStablePoints(room, &w, nullptr, 0.5f,
                                                                     Eigen::Vector3d(0.0, 0.0, 0.0), 30.0);
        }
        const int runs0 = loc->m_bridge_verify_runs;
        for (int i = 0; i < 10; ++i) loc->runBridge(p4Res(0.95), true, scan, pose, t += 0.1, false);
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::LocalBridging) << "旁算也走完候选验证";
        EXPECT_GE(loc->m_bridge_verify_runs - runs0, 1) << "阶段变化的那一帧或每 5 帧做一次";
        EXPECT_LE(loc->m_bridge_verify_runs - runs0, 3) << "不是每帧都做";
        EXPECT_FALSE(loc->m_bridge_enabled);
        EXPECT_FALSE(loc->m_on_submap) << "开关关着: 不切联合目标";
        EXPECT_EQ(loc->m_status.load(), status0) << "不改状态";
        EXPECT_EQ(loc->m_session_map.keyframes(), kf0) << "不碰子图";
        EXPECT_EQ(loc->m_maintainer->version().weight, w0.weight) << "不写账本";
        EXPECT_DOUBLE_EQ(loc->m_base_support.before, 0.90) << "不作废探测值 (旁算用时间下限)";
        EXPECT_NE(loc->debugStatsJson().find("\"bridge\""), std::string::npos);
        EXPECT_NE(loc->debugStatsJson().find("\"stage\": \"local_bridging\""), std::string::npos);
        EXPECT_NE(loc->debugStatsJson().find("\"enabled\": false"), std::string::npos);
    }
    // 新写门: 两个开关都开、冻结点集邻域内、状态机给出候选授权才为真。只开新写门不开桥接开关永远为假。
    static void verifyNewWriteGateNeedsBothSwitches() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/gate.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.0f, 6.0f})));
        loc->m_bridge_enabled = false;
        loc->m_new_write_gate_enabled = true;
        loc->m_bridge_last.candidate_write = true;               // 状态机 (旁算) 说可以
        const CloudType::Ptr room = p4Room();
        const std::vector<float> w(room->size(), 1.0f);           // 没有学习锚: 取 w >= 锚门的点 (都给 1.0)
        loc->m_frozen_stable = stable_verify::freezeStablePoints(room, &w, nullptr, 0.5f,
                                                                 Eigen::Vector3d(4.0, 4.0, 0.0), 30.0);
        ASSERT_FALSE(loc->m_frozen_stable.empty());
        PoseStamped near;
        near.trans = Eigen::Vector3d(5.0, 5.0, 0.0);
        EXPECT_FALSE(loc->newWriteGateOk(near)) << "桥接开关没开: 旁算的决策不能授权";
        loc->m_bridge_enabled = true;
        EXPECT_TRUE(loc->newWriteGateOk(near));
        PoseStamped edge = near;
        edge.trans = Eigen::Vector3d(14.0, 4.0, 0.0);           // 离中心 (4,4,0) 正好 10 m: <= 放行
        EXPECT_TRUE(loc->newWriteGateOk(edge)) << "边界 10 m 含在内";
        PoseStamped far = edge;
        far.trans = Eigen::Vector3d(14.6, 4.0, 0.0);
        EXPECT_FALSE(loc->newWriteGateOk(far)) << "离冻结点集太远: 位姿不是由它验证的";
        loc->m_bridge_last.candidate_write = false;
        EXPECT_FALSE(loc->newWriteGateOk(near));
        loc->m_bridge_last.candidate_write = true;
        loc->m_frozen_stable = stable_verify::FrozenStable{};
        EXPECT_FALSE(loc->newWriteGateOk(near)) << "没有冻结点集";
    }
    // 开关打开: 进入准备就切到联合目标 (不写长期图), 3 个有效帧后进入局部桥接, 失锁的那一帧隔离。
    static void verifyBridgeSwitchFollowsDecisions() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        {
            std::ofstream(config) << "localization:\n  bridge:\n    enabled: true\n  pipeline:\n    relocalizer: none\n"
                                     "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                     "    matcher: pp_icp\n    local_map: radius_submap\n"
                                     "  maintainer:\n    shadow: false\n";
        }
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->m_bridge_enabled);
        ASSERT_FALSE(loc->m_new_write_gate_enabled) << "新写门独立开关, 默认关";
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.0f, 6.0f, 7.0f})));
        loc->m_status = ILocalization::LOCALIZED;
        const CloudType::Ptr scan = p4RoomScan();
        const PoseStamped pose;
        double t = 0.0;
        for (int i = 0; i < 10; ++i) loc->runBridge(p4Res(0.90), true, scan, pose, t += 0.1, false);
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Trusted);
        EXPECT_FALSE(loc->m_on_submap);
        loc->runBridge(p4Res(0.45), false, scan, pose, t += 0.1, false);   // 突发遮挡: 单帧急降
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Prepare);
        EXPECT_TRUE(loc->m_on_submap) << "进入准备就切到联合目标";
        EXPECT_DOUBLE_EQ(loc->m_last_joint_target_req, -1.0e9);
        EXPECT_FALSE(loc->m_bridge_last.allow_local_tracking);
        for (int i = 0; i < 3; ++i) {
            loc->runBridge(p4Res(0.95), true, scan, pose, t += 0.1, false);   // 联合目标解释了扫描
        }
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::LocalBridging);
        EXPECT_TRUE(loc->m_bridge_last.allow_local_tracking);
        EXPECT_TRUE(loc->m_bridge_last.degraded);
        EXPECT_FALSE(loc->m_bridge_last.candidate_write) << "冻结点集为空 (直接驱动 runBridge 时没有目标): 不授权";
        MatchResult r = p4Res(0.95);
        loc->m_status = ILocalization::LOST;                          // 失锁
        loc->runBridge(r, true, scan, pose, t += 0.1, false);
        EXPECT_TRUE(loc->m_bridge_last.isolate);
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Isolated);
        loc->m_status = ILocalization::LOCALIZED;
        loc->m_bridge.onReanchored();                                        // 重新独立定位
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Trusted);
    }
    static void verifyReflectorSwitches() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto config = root + "/strip.yaml";
        std::ofstream(config) <<
            "localization:\n"
            "  corridor:\n"
            "    fingerprint: {mode: off}\n"
            "    reflector_landmark: {enabled: true, shadow: false, use_scan2d: false,\n"
            "      relative_enabled: true, slip_guard: false, joint_geometry: false,\n"
            "      min_landmark_points: 2, view_baseline_m: 0.28, relative_window_s: 0.5}\n"
            "  pipeline: {matcher: pp_icp, local_map: radius_submap, relocalizer: none,\n"
            "             map_maintainer: none, motion_prior: imu_ekf, pose_fusion: eskf}\n";
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->m_landmark_tracker);
        ASSERT_TRUE(loc->m_intensity_landmarks);
        EXPECT_EQ(loc->m_fp_mode, SlipMode::Off);
        const auto& c = loc->m_landmark_cfg;
        EXPECT_TRUE(c.relative_enabled);
        EXPECT_FALSE(c.slip_guard);
        EXPECT_FALSE(c.shadow);
        EXPECT_FALSE(c.joint_geometry);
        EXPECT_DOUBLE_EQ(c.view_baseline_m,.28);
        EXPECT_DOUBLE_EQ(c.relative_window_s,.5);
        loc->onIntensityLandmarks({{1,1,0,500,1}},1.);
        EXPECT_TRUE(loc->m_ext_landmark_scans.empty());
        loc->m_reflector_slip_stamp.store(10.);
        loc->resetCorridorState();
        EXPECT_LT(loc->m_reflector_slip_stamp.load(),0.);
    }

    static void verifySlipSwitches() {
        const auto root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto config = root + "/motion.yaml";
        std::ofstream(config) <<
            "localization:\n"
            "  motion_quality: {mode: apply, ground_vo: observe, max_axis_error_m: 0.4}\n"
            "  corridor: {slip_write_guard: apply, block_map_write: false, slip_belief: observe,\n"
            "             relock_stall_probe: apply, relock_axis_evidence: observe,\n"
            "             fingerprint: {mode: apply, min_baseline_m: 0.42},\n"
            "             reflector_landmark: {enabled: false, max_step_m: 0.07}}\n"
            "  pipeline: {matcher: pp_icp, local_map: radius_submap, relocalizer: none,\n"
            "             map_maintainer: overlay, motion_prior: imu_ekf, pose_fusion: eskf}\n"
            "  maintainer: {shadow: false}\n";
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        EXPECT_EQ(loc->m_quality_mode,SlipMode::Apply);
        EXPECT_EQ(loc->m_ground_mode,SlipMode::Observe);
        EXPECT_EQ(loc->m_slip_belief,SlipMode::Observe);
        EXPECT_EQ(loc->m_corridor_relock_cfg.stall,SlipMode::Apply);
        EXPECT_EQ(loc->m_corridor_relock_cfg.axis,SlipMode::Observe);
        EXPECT_EQ(loc->m_fp_mode,SlipMode::Apply);
        EXPECT_DOUBLE_EQ(loc->m_fp.cfg.min_baseline_m,.42);
        EXPECT_DOUBLE_EQ(loc->m_landmark_cfg.max_step_m,.07);
        EXPECT_DOUBLE_EQ(loc->m_slip_limit,.4);
        loc->resetCorridorState();
        EXPECT_FALSE(loc->m_corridor_block_write);
        EXPECT_TRUE(loc->bridgeForbidden(false).corridor_degenerate);
        SlipStatus report,active;
        active.time=1;
        active.blocked=false;
        report.blocked=true;
        loc->m_quality.publish(report,active);
        EXPECT_NE(loc->motionQualityJson().find("\"blocked\": false"),std::string::npos);
        loc->m_quality_mode=SlipMode::Observe;
        loc->m_guard_mode=SlipMode::Observe;
        loc->resetCorridorState();
        EXPECT_FALSE(loc->bridgeForbidden(false).corridor_degenerate);
        EXPECT_TRUE(loc->motionQualityJson().empty());
    }

    static void verifyBridgeConfig() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        {
            std::ofstream(config) << "localization:\n  bridge:\n    enabled: true\n    new_write_gate: true\n"
                                     "    independent_motion: true\n    beam_visibility: true\n"
                                     "    budget_tolerance_m: 0.5\n    max_unverified_m: 40\n    max_unverified_s: 90\n"
                                     "  monitor:\n    degraded_fitness: 0.72\n    lost_fitness: 0.55\n"
                                     "  accept:\n    min_coverage: 0.62\n  pipeline:\n    relocalizer: none\n"
                                     "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                     "    matcher: pp_icp\n    local_map: radius_submap\n"
                                     "  maintainer:\n    shadow: false\n";
        }
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        EXPECT_TRUE(loc->m_bridge_enabled);
        EXPECT_TRUE(loc->m_new_write_gate_enabled);
        EXPECT_TRUE(loc->m_independent_motion);
        EXPECT_TRUE(loc->m_beam_visibility);
        EXPECT_DOUBLE_EQ(loc->m_bridge.params().budget_tolerance_m, 0.5);
        EXPECT_DOUBLE_EQ(loc->m_bridge.params().max_unverified_m, 40.0);
        EXPECT_DOUBLE_EQ(loc->m_bridge.params().max_unverified_s, 90.0);
        EXPECT_DOUBLE_EQ(loc->m_bridge.params().weak_fitness, 0.72) << "从 monitor 装配";
        EXPECT_DOUBLE_EQ(loc->m_bridge.params().sharp_drop_fitness, 0.62) << "从 accept 装配";
        EXPECT_DOUBLE_EQ(loc->m_bridge.params().lost_fitness, 0.55);

        const std::string bad = root + "/bad.yaml";
        {
            std::ofstream(bad) << "localization:\n  bridge:\n    enabled: [1]\n    new_write_gate: true\n"
                                  "    budget_tolerance_m: 0\n    max_unverified_m: -1\n    max_unverified_s: {a: 1}\n"
                                  "  pipeline:\n    relocalizer: none\n    map_maintainer: overlay\n"
                                  "    motion_prior: constant_velocity\n    matcher: pp_icp\n    local_map: radius_submap\n"
                                  "  maintainer:\n    shadow: false\n";
        }
        std::ostringstream errs;
        auto* old_rdbuf = std::cerr.rdbuf(errs.rdbuf());       // 捕获启动时的报错
        auto loc2 = wmPipe(bad);
        std::cerr.rdbuf(old_rdbuf);
        ASSERT_TRUE(loc2) << "取值不是标量也只拒绝那个键";
        EXPECT_NE(errs.str().find("localization.bridge.enabled="), std::string::npos)
            << "布尔键解析失败也要报错 (P4 评审 B I-1)";
        EXPECT_NE(errs.str().find("localization.bridge.budget_tolerance_m="), std::string::npos);
        EXPECT_NE(errs.str().find("localization.bridge.max_unverified_s="), std::string::npos);
        EXPECT_FALSE(loc2->m_bridge_enabled) << "enabled 不是布尔: 回落关";
        EXPECT_FALSE(loc2->m_new_write_gate_enabled) << "预算参数有被拒绝的键: 参数未标定, 新写门保持关闭 (设计决议 5.2)";
        EXPECT_DOUBLE_EQ(loc2->m_bridge.params().budget_tolerance_m, bridge::Params{}.budget_tolerance_m);
        EXPECT_DOUBLE_EQ(loc2->m_bridge.params().max_unverified_m, bridge::Params{}.max_unverified_m);
        EXPECT_DOUBLE_EQ(loc2->m_bridge.params().max_unverified_s, bridge::Params{}.max_unverified_s);
        // 子图关着: 没有联合目标可切, 桥接开关与新写门都保持关闭 (行为回到与开关关着时完全相同)
        const std::string nosm = root + "/nosm.yaml";
        {
            std::ofstream(nosm) << "localization:\n  bridge:\n    enabled: true\n    new_write_gate: true\n"
                                   "  session_map:\n    enabled: false\n"
                                   "  pipeline:\n    relocalizer: none\n    map_maintainer: overlay\n"
                                   "    motion_prior: constant_velocity\n    matcher: pp_icp\n"
                                   "    local_map: radius_submap\n  maintainer:\n    shadow: false\n";
        }
        auto loc3 = wmPipe(nosm);
        ASSERT_TRUE(loc3);
        EXPECT_FALSE(loc3->m_session_map_enabled);
        EXPECT_FALSE(loc3->m_bridge_enabled) << "子图关着: 桥接开关保持关闭";
        EXPECT_FALSE(loc3->m_new_write_gate_enabled);
        // 逐键独立 (P4 评审 A I7): 一个坏、两个好 —— 好的保留, 坏的回落默认, 新写门因为有过被拒绝的键而保持关闭
        const std::string one_bad = root + "/onebad.yaml";
        {
            std::ofstream(one_bad) << "localization:\n  bridge:\n    enabled: true\n    new_write_gate: true\n"
                                      "    budget_tolerance_m: 0\n    max_unverified_m: 40\n    max_unverified_s: 90\n"
                                      "  pipeline:\n    relocalizer: none\n    map_maintainer: overlay\n"
                                      "    motion_prior: constant_velocity\n    matcher: pp_icp\n"
                                      "    local_map: radius_submap\n  maintainer:\n    shadow: false\n";
        }
        auto loc4 = wmPipe(one_bad);
        ASSERT_TRUE(loc4);
        EXPECT_TRUE(loc4->m_bridge_enabled) << "桥接开关不受预算键影响";
        EXPECT_FALSE(loc4->m_new_write_gate_enabled) << "有过被拒绝的预算键: 新写门保持关闭";
        EXPECT_DOUBLE_EQ(loc4->m_bridge.params().budget_tolerance_m, bridge::Params{}.budget_tolerance_m) << "坏的回落";
        EXPECT_DOUBLE_EQ(loc4->m_bridge.params().max_unverified_m, 40.0) << "好的保留";
        EXPECT_DOUBLE_EQ(loc4->m_bridge.params().max_unverified_s, 90.0) << "好的保留";
        // 没有维护器 (map_maintainer: none): 状态机取不到稳定点集, 两个开关都保持关闭并报错
        const std::string nomt = root + "/nomt.yaml";
        {
            std::ofstream(nomt) << "localization:\n  bridge:\n    enabled: true\n    new_write_gate: true\n"
                                   "  pipeline:\n    relocalizer: none\n    map_maintainer: none\n"
                                   "    motion_prior: constant_velocity\n    matcher: pp_icp\n"
                                   "    local_map: radius_submap\n  maintainer:\n    shadow: false\n";
        }
        errs.str("");
        old_rdbuf = std::cerr.rdbuf(errs.rdbuf());
        auto loc5 = wmPipe(nomt);
        std::cerr.rdbuf(old_rdbuf);
        if (loc5) {
            EXPECT_FALSE(loc5->m_bridge_enabled) << "没有维护器: 桥接开关保持关闭";
            EXPECT_FALSE(loc5->m_new_write_gate_enabled);
            EXPECT_NE(errs.str().find("map_maintainer=none"), std::string::npos) << "启动时报错";
        } else {
            EXPECT_NE(errs.str().find("map_maintainer"), std::string::npos)
                << "没有维护器时 init 失败也是一种拒绝 (不能带着打开的开关往下走)";
        }
        // bridge 段写成标量: 整段忽略并报错, 不让异常冒出启动
        const std::string scalar = root + "/scalar.yaml";
        {
            std::ofstream(scalar) << "localization:\n  bridge: true\n  pipeline:\n    relocalizer: none\n"
                                     "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                     "    matcher: pp_icp\n    local_map: radius_submap\n  maintainer:\n    shadow: false\n";
        }
        errs.str("");
        old_rdbuf = std::cerr.rdbuf(errs.rdbuf());
        auto loc6 = wmPipe(scalar);
        std::cerr.rdbuf(old_rdbuf);
        ASSERT_TRUE(loc6);
        EXPECT_FALSE(loc6->m_bridge_enabled);
        EXPECT_NE(errs.str().find("localization.bridge "), std::string::npos) << "报错说明 bridge 必须是键值对";
    }
    // base_credible_streak 退出的底图下限: 桥接开关打开时不低于进入准备的弱线 (P4 评审 B I-7 / 裁定 5)。
    static void verifyBridgeCredibleBar() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        loc->m_monitor_cfg.credible_fitness = 0.60;
        loc->m_bridge.configure(bridge::Params{});             // weak_fitness 0.70
        loc->m_bridge_enabled = false;
        EXPECT_DOUBLE_EQ(loc->bridgeCredibleBar(), 0.60) << "开关关着: 与以前相同";
        loc->m_bridge_enabled = true;
        EXPECT_DOUBLE_EQ(loc->bridgeCredibleBar(), 0.70) << "开关打开: 不低于弱线";
        loc->m_monitor_cfg.credible_fitness = 0.85;
        EXPECT_DOUBLE_EQ(loc->bridgeCredibleBar(), 0.85) << "本来就不低于弱线: 不动";
    }
    // 原有禁写条件的接线 (状态机的事实与新写门用同一份出处): 逐条置位, 逐条认出来。
    static void verifyBridgeForbiddenWiring() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.0f, 6.0f})));
        loc->m_status = ILocalization::LOCALIZED;
        loc->m_maintainer_cfg.shadow = false;
        EXPECT_FALSE(loc->bridgeForbidden(false).any()) << "全部清着";
        loc->m_maintainer_cfg.shadow = true;
        EXPECT_TRUE(loc->bridgeForbidden(false).shadow);
        EXPECT_TRUE(loc->bridgeForbidden(false).any());
        loc->m_maintainer_cfg.shadow = false;
        loc->m_elevator_lock = true;
        EXPECT_TRUE(loc->bridgeForbidden(false).elevator);
        loc->m_elevator_lock = false;
        loc->m_elevator_2d_primary = true;
        EXPECT_TRUE(loc->bridgeForbidden(false).elevator);
        loc->m_elevator_2d_primary = false;
        EXPECT_TRUE(loc->bridgeForbidden(true).corridor_degenerate) << "走廊退化: 参数";
        loc->m_reanchor_rollback.valid = true;
        EXPECT_TRUE(loc->bridgeForbidden(false).rollback_window);
        loc->clearReanchorRollback();
        loc->m_status = ILocalization::LOST;
        EXPECT_TRUE(loc->bridgeForbidden(false).lost);
        loc->m_status = ILocalization::LOCALIZED;
        PoseStamped p1;
        p1.trans = Eigen::Vector3d(1.0, 0.0, 0.0);
        PoseStamped p2 = p1;
        p2.trans = Eigen::Vector3d(2.0, 0.0, 0.0);
        loc->m_hyp.seed({p1, p2}, {1.0, 0.9});
        EXPECT_TRUE(loc->m_hyp.ambiguous());
        EXPECT_TRUE(loc->bridgeForbidden(false).false_lock) << "假锁 (两个假设并存)";
        loc->m_hyp.reset(p1);
        EXPECT_FALSE(loc->bridgeForbidden(false).any());
    }
    // 底图探测的年龄按稳态钟的纳秒算 (裁定 12): 停更 10 s 不计也不清; 刚发布的低分照常累计。
    // 进入准备之前发布的探测值对状态机不算数 (旁算与开关打开判定一致, P4 评审 B I-2)。
    static void verifyBridgeProbeAge() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.0f, 6.0f})));
        loc->m_status = ILocalization::LOCALIZED;
        const CloudType::Ptr scan = p4RoomScan();
        const PoseStamped pose;
        double t = 0.0;
        for (int i = 0; i < 10; ++i) loc->runBridge(p4Res(0.90), true, scan, pose, t += 0.1, false);
        loc->runBridge(p4Res(0.45), false, scan, pose, t += 0.1, false);
        for (int i = 0; i < 3; ++i) loc->runBridge(p4Res(0.95), true, scan, pose, t += 0.1, false);
        ASSERT_EQ(loc->m_bridge.stage(), bridge::Stage::LocalBridging);
        using Clock = std::chrono::steady_clock;
        const auto now = Clock::now();
        loc->m_bridge_probe_floor_ns.store(0);
        loc->m_base_support = {0.40, -1., (now - std::chrono::seconds(10)).time_since_epoch().count(),
                               loc->m_maintainer->targetRevision()};
        for (int i = 0; i < 10; ++i) loc->runBridge(p4Res(0.97), true, scan, pose, t += 0.1, false);
        EXPECT_DOUBLE_EQ(loc->m_bridge_last.global_bad_s, 0.0) << "停更 10 s: 不计";
        loc->m_base_support.captured = now.time_since_epoch().count();                    // 刚发布
        for (int i = 0; i < 10; ++i) loc->runBridge(p4Res(0.97), true, scan, pose, t += 0.1, false);
        EXPECT_NEAR(loc->m_bridge_last.global_bad_s, .1, 1e-6) << "同一探测值只计一次";
        // 时间下限: 进入准备之前发布的高分不算 “回升”
        loc->m_bridge.onReanchored();
        loc->m_base_support.before = 0.95;
        loc->runBridge(p4Res(0.45), false, scan, pose, t += 0.1, false);   // 进入准备 (记下时间下限)
        ASSERT_EQ(loc->m_bridge.stage(), bridge::Stage::Prepare);
        loc->m_base_support.captured = loc->m_bridge_probe_floor_ns.load() - 1;
        for (int i = 0; i < 8; ++i) loc->runBridge(p4Res(0.40), true, scan, pose, t += 0.1, false);   // 不是有效帧、也不算回升
        EXPECT_EQ(loc->m_bridge.stage(), bridge::Stage::Prepare) << "变化前的旧高分不拉回可信跟踪";
    }
    // 新写门授权的接线: 点集有来源证明 + 连续 3 帧验证通过 → candidate_write → newWriteGateOk; 同样的验证、没有
    // 来源证明 → 不授权 (任务书 5.2: 缺乏来源证明时禁止据此开新写门)。
    static void verifyNewWriteGateProvenanceWiring() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        ASSERT_TRUE(loc->setMapData(wmMapData(root + "/map", {5.0f, 6.0f})));
        loc->m_status = ILocalization::LOCALIZED;
        loc->m_maintainer_cfg.shadow = false;
        loc->m_bridge_enabled = true;
        loc->m_new_write_gate_enabled = true;
        double t = 0.0;
        const auto frame = [&](double fit) {
            bridge::Facts f;
            f.stamp = t += 0.1;
            f.localized = true;
            f.accepted = true;
            f.motion_consistent = true;
            f.fitness_joint = fit;
            return f;
        };
        for (int i = 0; i < 10; ++i) loc->m_bridge.onFrame(frame(0.90));
        for (int i = 0; i < 6; ++i) loc->m_bridge.onFrame(frame(0.65));
        for (int i = 0; i < 3; ++i) loc->m_bridge.onFrame(frame(0.95));
        ASSERT_EQ(loc->m_bridge.stage(), bridge::Stage::LocalBridging);
        const CloudType::Ptr room = p4Room();
        const std::vector<float> w(room->size(), 1.0f);
        loc->m_frozen_stable = stable_verify::freezeStablePoints(room, &w, nullptr, 0.5f,
                                                                 Eigen::Vector3d(4.0, 4.0, 0.0), 30.0);
        loc->m_frozen_stable.from_learning_anchors = true;     // 有来源证明
        PoseStamped pose;
        pose.trans = Eigen::Vector3d(4.0, 4.0, 0.0);
        const CloudType::Ptr scan = p4RoomScan();
        for (int i = 0; i < 2; ++i) {
            loc->runBridge(p4Res(0.97), true, scan, pose, t += 0.1, false);
            EXPECT_FALSE(loc->m_bridge_last.candidate_write) << "连续帧数还不够 (i=" << i << ")";
        }
        loc->runBridge(p4Res(0.97), true, scan, pose, t += 0.1, false);
        EXPECT_TRUE(loc->m_bridge_stable.constrained) << "房间 (墙角 + 柱子) 验证通过";
        EXPECT_TRUE(loc->m_bridge_last.candidate_write);
        EXPECT_TRUE(loc->newWriteGateOk(pose)) << "两个开关都开、有来源证明、在 10 m 内: 授权";
        loc->m_frozen_stable.from_learning_anchors = false;    // 同样的验证、没有来源证明
        for (int i = 0; i < 5; ++i) loc->runBridge(p4Res(0.97), true, scan, pose, t += 0.1, false);
        EXPECT_TRUE(loc->m_bridge_stable.constrained) << "验证本身照常通过 (预算照常刷新)";
        EXPECT_FALSE(loc->m_bridge_last.candidate_write);
        EXPECT_FALSE(loc->newWriteGateOk(pose));
    }
    // 任务书 7.3 的回放工具: localization.maintainer.trace_voxel = [[x, y, z], ...] 逐项读; 坏项忽略并报错; 也接受单个 [x, y, z];
    // 不是序列时整段忽略并报错。默认空 = 关。
    static void verifyTraceVoxelConfig() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const auto write = [&](const std::string& path, const std::string& tv) {
            std::ofstream(path) << "localization:\n  pipeline:\n    relocalizer: none\n    map_maintainer: overlay\n"
                                   "    motion_prior: constant_velocity\n    matcher: pp_icp\n"
                                   "    local_map: radius_submap\n  maintainer:\n    shadow: false\n    trace_voxel: "
                                << tv << "\n";
        };
        const std::string c1 = root + "/tv1.yaml";
        write(c1, "[[1.5, 2.5, 0.0], [4, 5, 6]]");
        auto a = wmPipe(c1);
        ASSERT_TRUE(a);
        ASSERT_EQ(a->m_trace_voxels.size(), 2u);
        EXPECT_DOUBLE_EQ(a->m_trace_voxels[0].x(), 1.5);
        EXPECT_DOUBLE_EQ(a->m_trace_voxels[1].z(), 6.0);
        const std::string c2 = root + "/tv2.yaml";
        write(c2, "[[1, 2], [3, 4, 5]]");
        std::ostringstream errs;
        auto* old_rdbuf = std::cerr.rdbuf(errs.rdbuf());
        auto b = wmPipe(c2);
        std::cerr.rdbuf(old_rdbuf);
        ASSERT_TRUE(b);
        ASSERT_EQ(b->m_trace_voxels.size(), 1u) << "坏项忽略, 好项保留";
        EXPECT_DOUBLE_EQ(b->m_trace_voxels[0].y(), 4.0);
        EXPECT_NE(errs.str().find("trace_voxel"), std::string::npos) << "坏项报错";
        const std::string c3 = root + "/tv3.yaml";
        write(c3, "[7, 8, 9]");                       // 单个体素也接受
        auto c = wmPipe(c3);
        ASSERT_TRUE(c);
        ASSERT_EQ(c->m_trace_voxels.size(), 1u);
        const std::string c4 = root + "/tv4.yaml";
        write(c4, "{a: 1}");                          // 不是序列: 整段忽略并报错
        errs.str("");
        old_rdbuf = std::cerr.rdbuf(errs.rdbuf());
        auto d = wmPipe(c4);
        std::cerr.rdbuf(old_rdbuf);
        ASSERT_TRUE(d);
        EXPECT_TRUE(d->m_trace_voxels.empty());
        EXPECT_NE(errs.str().find("trace_voxel"), std::string::npos);
    }
    // 端到端 (经 onLidar, 真匹配器): 可信起步后正前方出现一堆货物 (1.5 m 高), 底图分数掉到 0.49 ——
    //   开关关: 与以前一样, 判丢耐心耗尽后 LOST; 旁算不会进入局部桥接。
    //   开关开: 不在原判丢前判丢, 进入局部桥接, 状态保持 LOCALIZED; 新写门关着时桥接期间长期工作图不变 (没有写入)。
    //   开关开 + 新写门开 + 独立验证通过、但冻结点集是退回的底图点 (合成图上没有学习锚): 验证照常刷新预算、桥接持续,
    //     新写门不放行 (任务书 5.2: 缺乏来源证明时禁止据此开新写门)、不写; 授权本身的接线见 verifyNewWriteGateProvenanceWiring。
    //   开关开 + 新写门开 + 独立验证不通过 (底图没有法向, 扇区数为 0): 不放行、不写; 没有独立支撑 → 3 s 后隔离 (判丢)。
    static void verifyBridgeEndToEnd(bool enabled, bool expect_bridging, bool new_write_gate = false,
                                     bool with_normals = true, bool learned_map = false,
                                     float cargo_height = 1.5f, bool ambiguous = false) {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string pcd = root + "/room.pcd";
        const std::string cfg = root + "/test.yaml";
        ASSERT_EQ(pcl::io::savePCDFileBinary(pcd, *p4Room(with_normals)), 0);
        if (learned_map) {
            auto model = std::make_shared<MapModel>(p4Room(with_normals))->downsampleVoxel(0.3f);
            for (auto& m : model->meta) {
                m.w = 1.f;
                m.flags = VoxelMeta::kStatic | VoxelMeta::kOccConfirmed;
                m.v = 0.05f;
            }
            ASSERT_TRUE(model->save(workingMapPath(pcd)));
        }
        {
            std::ofstream f(cfg);
            f << "localization:\n";
            if (enabled) {
                f << "  bridge:\n    enabled: true\n";
                if (new_write_gate) f << "    new_write_gate: true\n";
            }
            f << "  pipeline:\n    relocalizer: none\n    motion_prior: constant_velocity\n"
                 "    local_map: " << (learned_map ? "keyframe_submap" : "radius_submap") <<
                 "\n    matcher: pp_icp\n    monitor: threshold\n"
                 "    map_maintainer: overlay\n"
                 "  matcher:\n    voxel_resolution: 0.2\n    max_iterations: 50\n    corr_dist_init: 1.5\n"
                 "    corr_dist_min: 0.5\n    degeneracy_gate: false\n"
                 "  accept:\n    mode: 0\n    min_coverage: 0.6\n"
                 "  monitor:\n    credible_fitness: 0.6\n    lost_fitness: 0.6\n    lost_patience: 30\n"
                 "  session_map:\n    target_refresh_s: 0.3\n    write_fitness_bridging: 0.35\n"
                 "  maintainer:\n    weight_scale: unit\n    shadow: false\n    base_voxel_w: 0.5019607843137255\n"
                 "    match_w_min: 0.5019607843137255\n";
            if (learned_map) f << "    volatility_mode: apply\n";
        }
        LocalizationPipeline loc;
        ASSERT_TRUE(loc.init(cfg));
        ASSERT_TRUE(loc.setMap(pcd));
        PoseStamped init;
        init.trans = Eigen::Vector3d(4.0, 4.0, 0.0);
        loc.setInitPose(init);
        ASSERT_EQ(loc.m_bridge_enabled, enabled);
        ASSERT_EQ(loc.m_new_write_gate_enabled, new_write_gate);
        const CloudType::Ptr good_scan = p4RoomScan(with_normals);
        const CloudType::Ptr occ_scan = p4OcclusionScan(with_normals, cargo_height);
        const auto feed = [&](const CloudType::Ptr& scan, int i) {
            LidarFrame f;
            f.cloud = scan;
            f.start_time = i * 0.1;
            f.end_time = i * 0.1 + 0.1;
            loc.onLidar(f);
        };
        int i = 0;
        for (; i < 25; ++i) feed(good_scan, i);                   // 2.5 s 可信跟踪, 子图开出
        ASSERT_EQ(loc.m_status.load(), ILocalization::LOCALIZED);
        const auto w_before = loc.m_maintainer->version();
        const size_t kf0 = loc.m_session_map.keyframes();             // 静止时子图只有一个关键帧
        const size_t done_before = loc.m_map_update->stats().done;    // 写图线程完成的任务数 (全部类型)
        bool ever_lost = false;
        bool reached_bridging = false;
        bool verified_write = false;                              // 有没有哪一帧是只经新写门放行的
        int max_streak_in_prepare = 0;                            // 准备阶段 “底图证据不足” 不计硬不健康 (裁定 6)
        const int n_occ = expect_bridging ? 60 : 120;              // 开: 6 s; 关: 12 s (走廊态判丢耐心会延长)
        double first_fit = -1., joint_peak = -1.;
        for (; i < 25 + n_occ; ++i) {
            feed(occ_scan, i);
            if (i == 25) first_fit = loc.m_last_match.fitness;
            if (loc.m_cached_target_joint) joint_peak = std::max<double>(joint_peak, loc.m_last_match.fitness);
            ever_lost = ever_lost || loc.m_status.load() == ILocalization::LOST;
            reached_bridging = reached_bridging || loc.m_bridge.stage() == bridge::Stage::LocalBridging;
            verified_write = verified_write || loc.m_bridge_last_write;
            if (loc.m_bridge.stage() == bridge::Stage::Prepare)
                max_streak_in_prepare = std::max(max_streak_in_prepare, loc.m_unhealthy_streak);
        }
        // 等写图任务排空: 队列空且 “完成任务数” 连续两次采样不变 (已出队正在跑的那个也算)
        size_t done_last = loc.m_map_update->stats().done;
        for (int k = 0; k < 300; ++k) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            const auto st = loc.m_map_update->stats();
            if (st.queued == 0 && st.done == done_last) break;
            done_last = st.done;
        }
        const auto w_after = loc.m_maintainer->version();
        const size_t done_after = loc.m_map_update->stats().done;
        if (!expect_bridging) {
            EXPECT_FALSE(reached_bridging) << "开关关着 (旁算): 不会进入局部桥接 —— 新货物进不了子图";
            EXPECT_TRUE(ever_lost) << "开关关着: 与以前一样, 判丢耐心耗尽后 LOST";
            EXPECT_FALSE(verified_write);
        } else {
            EXPECT_TRUE(reached_bridging) << "进入局部桥接";
            if (cargo_height > 2.f) {
                EXPECT_NEAR(first_fit, 0.40, 0.035);
                EXPECT_GE(joint_peak, 0.98);
            }
            if (learned_map && !ambiguous) {
                // 两个开关都开、独立验证连续通过、点集有来源证明: 桥接期间经新写门放行 (原写门在桥接态本来就关着),
                // 写图任务投递并被写图线程处理。
                EXPECT_FALSE(ever_lost) << "有独立支撑: 不判丢";
                EXPECT_TRUE(loc.m_on_submap);
                EXPECT_EQ(loc.m_status.load(), ILocalization::LOCALIZED);
                EXPECT_TRUE(verified_write) << "有哪一帧是只经新写门放行的";
                EXPECT_GE(done_after - done_before, 5u) << "桥接期间每帧都投递了写图任务";
                EXPECT_EQ(loc.m_session_map.keyframes(), kf0 + 1);
                EXPECT_EQ(max_streak_in_prepare, 0);
                // 模拟纠偏已发出但 15 s 内未收到独立确认。即使局部仍匹配良好也必须隔离。
                loc.m_reanchor_rollback.valid = true;
                loc.m_reanchor_rollback.time = i * 0.1 - 16.0;
                loc.m_reanchor_rollback_active.store(true);
                feed(occ_scan, i);
                EXPECT_EQ(loc.m_status.load(), ILocalization::LOST);
                EXPECT_FALSE(loc.m_on_submap);
                EXPECT_FALSE(loc.m_reanchor_rollback_active.load());
                EXPECT_FALSE(loc.m_bridge_last_write);
            } else if (new_write_gate && with_normals && !ambiguous) {
                // 两个开关都开、独立验证通过, 但冻结点集没有来源证明 (合成图上没有学习锚): 桥接持续, 新写门不放行。
                EXPECT_FALSE(ever_lost) << "有独立支撑: 不判丢";
                EXPECT_TRUE(loc.m_on_submap);
                EXPECT_EQ(loc.m_status.load(), ILocalization::LOCALIZED);
                EXPECT_FALSE(verified_write) << "没有来源证明: 不放行 (任务书 5.2)";
                EXPECT_EQ(w_after.weight, w_before.weight);
                EXPECT_EQ(w_after.geo, w_before.geo);
                EXPECT_EQ(loc.m_session_map.keyframes(), kf0 + 1) << "每次进入准备最多强制一帧临时层进入帧 (裁定 4)";
                EXPECT_EQ(max_streak_in_prepare, 0) << "准备阶段 “底图证据不足” 不计硬不健康 (裁定 6)";
            } else if (!new_write_gate) {
                EXPECT_FALSE(ever_lost) << "开关打开: 不在原判丢前判丢";
                EXPECT_TRUE(loc.m_on_submap);
                EXPECT_EQ(loc.m_status.load(), ILocalization::LOCALIZED);
                EXPECT_FALSE(verified_write) << "新写门关着: 不放行";
                // 关键帧采集时 trusted = false, 日后结算也不入长期工作图
                EXPECT_EQ(w_after.weight, w_before.weight);
                EXPECT_EQ(w_after.geo, w_before.geo);
                EXPECT_EQ(loc.m_session_map.keyframes(), kf0 + 1) << "每次进入准备最多强制一帧临时层进入帧 (裁定 4)";
                EXPECT_EQ(max_streak_in_prepare, 0) << "准备阶段 “底图证据不足” 不计硬不健康 (裁定 6)";
            } else {
                // 独立验证不通过 (缺少法向或次峰差不足): 新写门不放行; 没有独立支撑时只允许有界桥接, 全局不确定度 3 s 后隔离。
                EXPECT_FALSE(verified_write) << "独立验证不通过: 新写门不放行";
                EXPECT_EQ(w_after.weight, w_before.weight);
                EXPECT_EQ(w_after.geo, w_before.geo);
                EXPECT_TRUE(ever_lost) << "没有独立支撑: 有界桥接 (全局不确定度 3 s) 后隔离";
                EXPECT_EQ(loc.m_status.load(), ILocalization::LOST)
                    << "隔离后作废旧联合目标: 不会对着自证的子图原地重锁";
                EXPECT_EQ(loc.m_bridge.stage(), bridge::Stage::Isolated) << "隔离后留在隔离态, 直到重新独立定位";
            }
        }
    }

    static void verifyCommands() {
        LocalizationPipeline loc;
        runSearch(loc, [] {});
        ASSERT_TRUE(loc.m_pending_init_valid);
        EXPECT_FALSE(loc.m_pending_init_manual);
        EXPECT_DOUBLE_EQ(loc.m_pending_init.trans.x(), 123.0);
        loc.requestRelocalization();
        runSearch(loc, [&] {
            PoseStamped manual;
            manual.trans.x() = 42.0;
            loc.setInitPose(manual);
        });
        ASSERT_TRUE(loc.m_pending_init_valid);
        EXPECT_TRUE(loc.m_pending_init_manual);
        EXPECT_DOUBLE_EQ(loc.m_pending_init.trans.x(), 42.0);
        loc.requestRelocalization();
        runSearch(loc, [&] { loc.requestRelocalization(); });
        EXPECT_FALSE(loc.m_pending_init_valid);
        EXPECT_TRUE(loc.m_global_request);
        EXPECT_TRUE(loc.m_pending_reloc);
    }

    static void verifyMapAndOutput() {
        int emitted = 0;
        SlamPipeline pipe;
        pipe.m_localization.reset(new LocalizationPipeline);
        pipe.setOutputCallback([&](const SlamOutput&) { ++emitted; });
        SlamPipeline::LocFrame f{};
        f.t_enqueue = std::chrono::steady_clock::now();
        f.frame.end_time = 11.0;
        MapData data;
        data.meta.map_id = "/tmp/rosiwit_regression_missing/map";
        KeyFrame kf;
        kf.cloud.reset(new CloudType);
        kf.cloud->push_back(PointType{});
        data.keyframes.push_back(kf);
        ASSERT_TRUE(pipe.loadLocalizationMapData(data));
        pipe.handleLocalization(f);
        EXPECT_EQ(emitted, 0);

        // 已成功装过地图时，文件探测失败也必须撤销就绪标记。
        EXPECT_FALSE(pipe.loadMapForLocalization("", PoseStamped{}));
        EXPECT_FALSE(pipe.setPipelineMode("localization"));
        EXPECT_EQ(pipe.localizationStatus(), ILocalization::LOST);
        ASSERT_TRUE(pipe.loadLocalizationMapData(data));
        data.keyframes.clear();
        ASSERT_FALSE(pipe.loadLocalizationMapData(data));
        EXPECT_FALSE(pipe.setPipelineMode("localization"));
    }

    static void verifyPoseValidation() {
        struct Snapshot : LocalizationPipeline {
            PoseStamped pose;
            Status status = INIT;
            bool processed = true;
            CloudType::Ptr deskewed;
            bool processLidar(const LidarFrame&, CloudType::Ptr* body) override {
                if (body) *body = deskewed;
                return processed;
            }
            Status getStatus() override { return status; }
            bool getPose(PoseStamped& out) override { out = pose; return true; }
        };
        SlamPipeline pipe;
        auto* snapshot = new Snapshot;
        pipe.m_localization.reset(snapshot);
        pipe.m_localization_map_loaded = true;
        int emitted = 0;
        pipe.setOutputCallback([&](const SlamOutput&) { ++emitted; });
        SlamPipeline::LocFrame frame{};
        frame.t_enqueue = std::chrono::steady_clock::now();
        for (auto state : {ILocalization::INIT, ILocalization::LOCALIZED, ILocalization::LOST}) {
            snapshot->status = state;
            snapshot->pose = PoseStamped{};
            const int before = emitted;
            pipe.handleLocalization(frame);
            snapshot->pose.time = std::numeric_limits<double>::infinity();
            pipe.handleLocalization(frame);
            snapshot->pose.time = 1.0;
            snapshot->pose.trans.x() = std::numeric_limits<double>::quiet_NaN();
            pipe.handleLocalization(frame);
            EXPECT_EQ(emitted, before);
            snapshot->pose.trans.x() = 2.0;
            snapshot->processed = false;
            pipe.handleLocalization(frame);
            EXPECT_EQ(emitted, before) << "入口已丢帧时不能再发布上一帧快照";
            snapshot->processed = true;
            pipe.handleLocalization(frame);
            EXPECT_EQ(emitted, before + 1);
        }
        SlamOutput result;
        pipe.setOutputCallback([&](const SlamOutput& out) { result = out; });
        frame.frame.end_time = snapshot->pose.time;
        frame.frame.cloud.reset(new CloudType);
        frame.frame.cloud->push_back(PointType{});
        snapshot->deskewed.reset(new CloudType);
        PointType corrected{};
        corrected.x = 1.25f;
        snapshot->deskewed->push_back(corrected);
        snapshot->pose.rot.setIdentity();
        snapshot->status = ILocalization::LOCALIZED;
        pipe.setMountExtrinsic(M3D::Identity(), M3D::Identity(), V3D(.3, 0., 0.), V3D::Zero());
        pipe.handleLocalization(frame);
        EXPECT_EQ(result.body_cloud, snapshot->deskewed);
        ASSERT_TRUE(result.world_cloud);
        EXPECT_FLOAT_EQ(result.world_cloud->points.front().x, 3.25f);
        snapshot->deskewed.reset();
        pipe.handleLocalization(frame);
        ASSERT_TRUE(result.world_cloud);
        EXPECT_FLOAT_EQ(result.world_cloud->points.front().x, 2.3f);
        frame.frame.end_time += .1;
        snapshot->status = ILocalization::LOST;
        pipe.handleLocalization(frame);
        EXPECT_FALSE(result.world_cloud);
        EXPECT_FALSE(result.body_cloud);
    }

    static void verifyWorkingMap() {
        char root[] = "/tmp/rosiwit_autoupdate_XXXXXX";
        ASSERT_NE(::mkdtemp(root), nullptr);
        const std::string folder = std::string(root) + "/floor1";
        const std::string config = std::string(root) + "/test.yaml";
        std::ofstream(config) << "localization:\n  pipeline:\n    relocalizer: none\n"
                                "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                "    matcher: pp_icp\n    local_map: radius_submap\n"
                                "  maintainer:\n    shadow: false\n";
        LocalizationPipeline loc;
        ASSERT_TRUE(loc.init(config));
        auto& cfg = loc.m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        cfg.base_voxel_w = 128 * kT;
        cfg.match_w_min = 128 * kT;
        loc.m_maintainer->configure(cfg);
        MapData data;
        data.meta.map_id = folder + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType p{};
        p.x = 1.1f;
        k.cloud->push_back(p);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc.setMapData(data));
        CloudType::Ptr observation(new CloudType);
        p.x = 4.1f;
        observation->push_back(p);
        PoseStamped pose;
        pose.time = 3;
        auto job = wmMerge(loc, pose, observation);
        const auto initial = loc.m_maintainer->version();
        cfg.shadow = true;
        loc.onMapUpdateJob(job);
        EXPECT_TRUE(loc.m_maintainer->version() == initial);
        EXPECT_FALSE(loc.requestWorkingMapSave(loc.m_next_save));
        cfg.shadow = false;
        for (int i = 0; i < 10; ++i) {
            job = wmMerge(loc, pose, observation);
            loc.onMapUpdateJob(job);
        }
        auto version = loc.m_maintainer->version();
        ASSERT_GT(version.geo, initial.geo);

        // 不创建目录，先触发一次真实的写入失败。目录恢复后即使版本不变也要重试。
        auto waitIdle = [&] {
            std::unique_lock<std::mutex> lk(loc.m_save_mu);
            return loc.m_save_cv.wait_for(lk, std::chrono::seconds(8), [&] {
                return !loc.m_save_req && !loc.m_save_busy;
            });
        };
        ASSERT_TRUE(loc.requestWorkingMapSave(loc.m_next_save));
        ASSERT_TRUE(waitIdle());
        ASSERT_EQ(loc.m_save_fail_n.load(), 1u);
        EXPECT_TRUE(version.anyChanged(loc.m_saved_version));
        EXPECT_FALSE(loc.requestWorkingMapSave(std::chrono::steady_clock::now()));
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        ASSERT_TRUE(loc.requestWorkingMapSave(loc.m_next_save));
        ASSERT_TRUE(waitIdle());
        ASSERT_EQ(loc.m_save_ok_n.load(), 1u);
        EXPECT_FALSE(loc.requestWorkingMapSave(loc.m_next_save));
        MapModel saved;
        ASSERT_TRUE(saved.load(workingMapPath(data.meta.map_id)));
        ASSERT_EQ(saved.size(), 2u);
        size_t novel = 0;
        for (size_t i = 0; i < saved.size(); ++i) {
            if (saved.points->points[i].x < 4) continue;
            ++novel;
            const auto& m = saved.meta[i];
            EXPECT_GE(map_evidence::wToTicks(m.w), 64);
            EXPECT_LT(map_evidence::wToTicks(m.w), 128);
            EXPECT_TRUE(m.flags & VoxelMeta::kNovel);
            EXPECT_FALSE(mapPointMatchable(m, 128 * kT));
        }
        EXPECT_EQ(novel, 1u);

        // 新楼层相同坐标是原始几何，不能继承旧图未确认点的权重或待插入的增量。
        loc.m_store_batches.push_back({nullptr, observation});
        loc.m_target_ready = true;
        data.meta.map_id = std::string(root) + "/floor2";
        data.keyframes[0].cloud = observation;
        ASSERT_TRUE(loc.setMapData(data));
        EXPECT_TRUE(loc.m_store_batches.empty());
        EXPECT_FALSE(loc.m_target_ready.load());
        ASSERT_EQ(loc.m_model->size(), 1u);
        EXPECT_FLOAT_EQ(loc.m_model->meta.front().w, 128 * kT);
        const auto second = loc.m_maintainer->version();
        loc.onMapUpdateJob(job);
        EXPECT_TRUE(loc.m_maintainer->version() == second);

        // 裁剪中心远离所有地图点。后台不得向跟踪线程交接空匹配器。
        pose.trans.x() = 10000.0;
        loc.requestTargetBuild(pose, false);
        for (int i = 0; i < 500 && loc.m_target_building.load(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        EXPECT_FALSE(loc.m_target_building.load());
        EXPECT_FALSE(loc.m_target_ready.load());
    }

    static void verifyElevator() {
        LocalizationPipeline loc;
        loc.m_abs_cfg.enabled = true;
        loc.m_abs_cfg.window = 0.5;
        loc.m_base_r_valid = true;
        loc.m_elevator_2d_primary.store(true);
        loc.m_elevator_lock.store(true);
        loc.m_handover_good = 14;
        PoseStamped p, out;
        p.time = 10;
        p.trans.x() = 2.0;
        loc.onAbsolute(p, Eigen::Matrix<double, 6, 6>::Identity());
        ASSERT_TRUE(loc.elevator2dLidarPose(10.1, out));
        EXPECT_FALSE(loc.elevator2dLidarPose(10.6, out));
        EXPECT_FALSE(loc.elevator2dLidarPose(9.4, out));
        MapData data;
        data.meta.map_id = "/tmp/rosiwit_regression_missing/floor2";
        EXPECT_FALSE(loc.setMapData(data));
        // 新地图加载失败必须保留旧地图与旧跟踪状态（原子提交，不再先清空再失败）。
        EXPECT_TRUE(loc.elevator2dLidarPose(10.2, out));
        EXPECT_TRUE(loc.m_has_abs);
        EXPECT_TRUE(loc.m_elevator_lock.load());
        EXPECT_TRUE(loc.m_elevator_2d_primary.load());
        EXPECT_EQ(loc.m_handover_good.load(), 14);
    }
    static void verifyEnvironmentRefresh() {
        char root[] = "/tmp/rosiwit_envrefresh_XXXXXX";
        ASSERT_NE(::mkdtemp(root), nullptr);
        const std::string config = std::string(root) + "/test.yaml";
        std::ofstream(config) << "localization:\n  pipeline:\n    relocalizer: none\n"
                                  "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                  "    matcher: pp_icp\n    local_map: radius_submap\n"
                                  "  maintainer:\n    shadow: false\n";
        LocalizationPipeline loc;
        ASSERT_TRUE(loc.init(config));
        auto& cfg = loc.m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        cfg.base_voxel_w = 100 * kT;
        cfg.match_w_min = 128 * kT;
        cfg.shadow = false;
        loc.m_maintainer->configure(cfg);
        MapData data;
        data.meta.map_id = std::string(root) + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType base{};
        base.x = base.y = base.z = 0.0f;
        base.normal_x = base.normal_y = base.normal_z = 0.0f;
        base.curvature = 0.0f;
        base.intensity = 0.0f;
        k.cloud->push_back(base);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc.setMapData(data));
        auto probe = std::make_unique<EnvProbe>();
        auto* raw = probe.get();
        loc.m_relocalizer = std::move(probe);
        loc.m_relocalizer_name = "env_probe";

        const auto lifelong = [&] {
            MapUpdateWorker::Job job{MapUpdateWorker::Kind::Lifelong, {}, {}, {}};
            job.gen = loc.m_map_gen.load();
            loc.onMapUpdateJob(job);
        };
        const auto merge = [&](const V3D& p) {
            PoseStamped pose;
            pose.time = 1.0;
            CloudType::Ptr c(new CloudType);
            PointType q{};
            q.x = static_cast<float>(p.x());
            q.y = static_cast<float>(p.y());
            q.z = static_cast<float>(p.z());
            c->push_back(q);
            auto job = wmMerge(loc, pose, c);
            loc.onMapUpdateJob(job);
        };

        lifelong();
        EXPECT_EQ(raw->updates, 1);
        EXPECT_EQ(raw->last_size, 0);

        // 从未升格的新结构仍要交给重定位器（只有"曾经升格后又降格"的才跳过）。
        merge(V3D(2.0, 0.0, 0.0));
        lifelong();
        EXPECT_GT(raw->last_size, 0);
        for (int i = 1; i < 16; ++i) merge(V3D(2.0, 0.0, 0.0));
        lifelong();
        EXPECT_GT(raw->updates, 1);
        EXPECT_GT(raw->last_size, 0);
        const int size_before_replace = raw->last_size;

        // 同点数替换: 判死 A 后在别处提交 B, 刷新不能只看 点数.
        cfg.novel_min_cluster = 1000;
        loc.m_maintainer->configure(cfg);
        for (int i = 0; i < 40; ++i) merge(V3D(3.0, 0.0, 0.0));
        EXPECT_EQ(loc.m_maintainer->snapshotOverlay()->size(), 0u)
            << "旧 overlay 点应已被 free 证据删除";
        cfg.novel_min_cluster = 1;
        loc.m_maintainer->configure(cfg);
        for (int i = 0; i < 16; ++i) merge(V3D(2.1, 0.0, 0.0));
        loc.m_maintainer->reclaim();   // 回收旧死点, 只保留同体素的新点
        const int before = raw->updates;
        lifelong();
        EXPECT_GT(raw->updates, before) << "等量替换也必须刷新环境";
        EXPECT_EQ(raw->last_size, size_before_replace);
        {
            const CloudType::Ptr ov = loc.m_maintainer->snapshotOverlay();
            int old_pts = 0, new_pts = 0;
            for (const auto& p : ov->points) {
                if (std::fabs(p.x - 2.0f) < 1e-3f && std::fabs(p.y) < 1e-3f) ++old_pts;
                if (std::fabs(p.x - 2.1f) < 1e-2f && std::fabs(p.y) < 1e-2f) ++new_pts;
            }
            EXPECT_EQ(old_pts, 0);
            EXPECT_GE(new_pts, 1);
        }

        // 清空: 传空云, 让支持环境更新的实现丢弃旧几何.
        loc.m_maintainer->setBaseMap(data.meta.map_id, loc.m_model);
        const int before_clear = raw->updates;
        lifelong();
        EXPECT_GT(raw->updates, before_clear) << "清空也必须刷新环境";
        EXPECT_EQ(raw->last_size, 0);
    }

    // ================= 工作图文件保护 (任务书 3.1): 两条加载路径共用一套规则 =================
    //   认不出的工作图 (版本混用或未知、字段不齐、W 非法、读不了): 拒绝, 不覆盖, 不重生成, 不保存;
    //   定位用原始地图在内存里播种, 照常进行。读入旧格式 (L0/L1): 标记待重写, 下一个允许保存的
    //   时间点升级成 U2。首次生成走临时文件 + 改名, 不留半截文件。
    static std::string wmMkRoot() {
        char root[] = "/tmp/rosiwit_wmprot_XXXXXX";
        return ::mkdtemp(root) ? std::string(root) : std::string();
    }
    static void wmWriteConfig(const std::string& config, const std::string& maintainer_extra) {
        std::ofstream(config) << "localization:\n  pipeline:\n    relocalizer: none\n"
                                 "    map_maintainer: overlay\n    motion_prior: constant_velocity\n"
                                 "    matcher: pp_icp\n    local_map: radius_submap\n"
                                 "  maintainer:\n    shadow: false\n"
                              << maintainer_extra;
    }
    // 一帧关键帧 (就是"原始地图"): 点的反射率故意写成 200, 不等于任何 W
    static MapData wmMapData(const std::string& map_id, std::initializer_list<float> xs) {
        MapData data;
        data.meta.map_id = map_id;
        KeyFrame k;
        k.cloud.reset(new CloudType);
        for (float x : xs) {
            PointType p{};
            p.x = x;
            p.y = 0.0f;
            p.z = 0.0f;
            p.intensity = 200.0f;
            k.cloud->push_back(p);
        }
        data.keyframes.push_back(k);
        return data;
    }
    static void wmWriteBasePcd(const std::string& map_stem, std::initializer_list<float> xs) {
        pcl::PointCloud<pcl::PointXYZINormal> cloud;
        for (float x : xs) {
            pcl::PointXYZINormal p;
            p.x = x;
            p.y = 0.0f;
            p.z = 0.0f;
            p.intensity = 200.0f;
            cloud.push_back(p);
        }
        ASSERT_EQ(pcl::io::savePCDFileBinary(map_stem + ".pcd", cloud), 0);
    }
    static std::unique_ptr<LocalizationPipeline> wmPipe(const std::string& config) {
        auto loc = std::make_unique<LocalizationPipeline>();
        if (!loc->init(config)) loc.reset();
        return loc;
    }
    static bool wmExists(const std::string& path) {
        std::ifstream f(path);
        return f.good();
    }
    static std::string wmBytes(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    static bool wmWaitIdle(LocalizationPipeline& loc) {
        std::unique_lock<std::mutex> lk(loc.m_save_mu);
        return loc.m_save_cv.wait_for(lk, std::chrono::seconds(8),
                                      [&] { return !loc.m_save_req && !loc.m_save_busy; });
    }
    /// 驱动一次保存 (把"下次保存时刻"当成现在): 请求被接受且落盘线程已经空闲
    static bool wmDriveSave(LocalizationPipeline& loc) {
        return loc.requestWorkingMapSave(loc.m_next_save) && wmWaitIdle(loc);
    }
    static void wmExpectNoTempLeft(const std::string& working) {
        EXPECT_FALSE(wmExists(working + ".tmp")) << "临时文件必须已改名或已删除";
    }

    // 版本混用的 U2: 认不出 -> 两条路径都不覆盖、不重生成、不保存, 文件一个字节不变
    static void verifyWorkingMapFileProtectionRejected() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const std::string working = workingMapPath(folder + "/map");
        std::vector<legacy_wm_fixture::Pt> pts(3);
        const std::uint8_t versions[3] = {2, 2, 3};
        for (int i = 0; i < 3; ++i) {
            pts[i].x = 1.0f + static_cast<float>(i);
            pts[i].w = 0.5f;
            pts[i].wm_version = versions[i];
        }
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(working, legacy_wm_fixture::kU2, pts));
        const std::string before = wmBytes(working);

        // xzmap 路径: 定位用传入的原始点云在内存里播种, 照常进行
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
        EXPECT_TRUE(loc->m_working_map_rejected.load());
        EXPECT_FALSE(loc->m_working_map_needs_rewrite.load());
        ASSERT_EQ(loc->m_model->size(), 3u);
        for (const auto& m : loc->m_model->meta) EXPECT_FLOAT_EQ(m.w, 128.0f * kT);
        EXPECT_FALSE(loc->requestWorkingMapSave(loc->m_next_save));
        EXPECT_EQ(wmBytes(working), before);
        wmExpectNoTempLeft(working);

        // pcd 路径: 从 map.pcd 播种, 但不重生成工作图 (原来会直接覆盖)
        const std::string folder2 = root + "/floor2";
        ASSERT_EQ(::mkdir(folder2.c_str(), 0700), 0);
        wmWriteBasePcd(folder2 + "/map", {1.0f, 2.0f, 3.0f});
        const std::string working2 = workingMapPath(folder2 + "/map");
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(working2, legacy_wm_fixture::kU2, pts));
        ASSERT_TRUE(loc->setMap(folder2 + "/map.pcd"));      // pcd 路径: 传带扩展名的底图文件
        EXPECT_TRUE(loc->m_working_map_rejected.load());
        ASSERT_EQ(loc->m_model->size(), 3u);
        for (const auto& m : loc->m_model->meta) EXPECT_FLOAT_EQ(m.w, 128.0f * kT);
        EXPECT_EQ(wmBytes(working2), before);      // 内容与另一份相同: 仍然是被拒绝的那份
        EXPECT_FALSE(loc->requestWorkingMapSave(loc->m_next_save));
        wmExpectNoTempLeft(working2);
    }

    // 工作图不存在: 内存里播种 (反射率不被当成 W), 第一次保存原子地创建文件, 不留临时文件
    static void verifyWorkingMapFileProtectionFirstSave() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const std::string working = workingMapPath(folder + "/map");
        EXPECT_FALSE(wmExists(working));

        // xzmap 路径: 装图时不写盘, 由周期保存创建
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.1f, 2.2f, 3.3f})));
        EXPECT_FALSE(loc->m_working_map_rejected.load());
        EXPECT_FALSE(loc->m_working_map_needs_rewrite.load());
        ASSERT_TRUE(wmDriveSave(*loc));
        EXPECT_EQ(loc->m_save_ok_n.load(), 1u);
        MapModel saved;
        WorkingMapLoadResult info;
        ASSERT_TRUE(saved.load(working, &info));
        EXPECT_EQ(info.format, WorkingMapFormat::U2);
        ASSERT_EQ(saved.size(), 3u);
        for (const auto& m : saved.meta) EXPECT_FLOAT_EQ(m.w, 128.0f * kT);   // 不是反射率的 200
        wmExpectNoTempLeft(working);

        // pcd 路径: 装图时当场生成并写盘 (临时文件 + 改名)
        const std::string folder2 = root + "/floor2";
        ASSERT_EQ(::mkdir(folder2.c_str(), 0700), 0);
        wmWriteBasePcd(folder2 + "/map", {1.1f, 2.2f, 3.3f});
        const std::string working2 = workingMapPath(folder2 + "/map.pcd");
        ASSERT_TRUE(loc->setMap(folder2 + "/map.pcd"));
        EXPECT_FALSE(loc->m_working_map_rejected.load());
        EXPECT_FALSE(loc->m_working_map_needs_rewrite.load());   // 刚生成的就是 U2
        ASSERT_TRUE(wmExists(working2));
        wmExpectNoTempLeft(working2);
        ASSERT_TRUE(saved.load(working2, &info));
        EXPECT_EQ(info.format, WorkingMapFormat::U2);
        ASSERT_EQ(saved.size(), 3u);
        for (const auto& m : saved.meta) EXPECT_FLOAT_EQ(m.w, 128.0f * kT);
    }

    // 读入旧格式 (L1): 内存里已经是 0~1; 没有投任何票, 下一次允许保存时就升级成 U2, 之后没变化不再写
    static void verifyWorkingMapFileProtectionLegacyRewrite() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const std::string working = workingMapPath(folder + "/map");
        const float ws[3] = {128.0f, 64.0f, 8.0f};             // 旧刻度
        std::vector<legacy_wm_fixture::Pt> pts(3);
        for (int i = 0; i < 3; ++i) {
            pts[i].x = 1.0f + static_cast<float>(i);
            pts[i].w = ws[i];
        }
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(working, legacy_wm_fixture::kL1, pts));

        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
        EXPECT_FALSE(loc->m_working_map_rejected.load());
        EXPECT_TRUE(loc->m_working_map_needs_rewrite.load());
        ASSERT_EQ(loc->m_model->size(), 3u);
        for (int i = 0; i < 3; ++i) EXPECT_FLOAT_EQ(loc->m_model->meta[i].w, ws[i] * kT);

        ASSERT_TRUE(wmDriveSave(*loc));                        // 没有任何新票也要重写
        EXPECT_EQ(loc->m_save_ok_n.load(), 1u);
        EXPECT_FALSE(loc->m_working_map_needs_rewrite.load());
        MapModel saved;
        WorkingMapLoadResult info;
        ASSERT_TRUE(saved.load(working, &info));
        EXPECT_EQ(info.format, WorkingMapFormat::U2);
        EXPECT_FALSE(info.needs_rewrite);
        ASSERT_EQ(saved.size(), 3u);
        for (int i = 0; i < 3; ++i) EXPECT_FLOAT_EQ(saved.meta[i].w, ws[i] * kT);   // 只除过一次 255
        wmExpectNoTempLeft(working);

        EXPECT_FALSE(loc->requestWorkingMapSave(loc->m_next_save));   // 没有变化: 不再写
    }

    // T03 的组合: 旧图配新单位的配置, 与新图配旧刻度的配置, 读进来是一样的
    static void verifyWorkingMapFileProtectionUnitsRoundTrip() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const float w128 = 128.0f * kT;        std::vector<legacy_wm_fixture::Pt> pts(3);
        for (int i = 0; i < 3; ++i) {
            pts[i].x = 1.0f + static_cast<float>(i);
            pts[i].w = 128.0f;               // (a) L1: 旧刻度的 128
        }
        double w_min_a = 0.0;
        std::vector<float> w_a;
        {
            const std::string folder = root + "/a";
            ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
            wmWriteConfig(root + "/a.yaml", "    weight_scale: unit\n    match_w_min: 0.5019607843137255\n");
            auto loc = wmPipe(root + "/a.yaml");
            ASSERT_TRUE(loc);
            ASSERT_TRUE(legacy_wm_fixture::writeRaw(workingMapPath(folder + "/map"), legacy_wm_fixture::kL1, pts));
            ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
            w_min_a = loc->m_local_map_cfg.w_min;
            for (const auto& m : loc->m_model->meta) w_a.push_back(m.w);
        }
        {
            const std::string folder = root + "/b";
            ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
            wmWriteConfig(root + "/b.yaml", "    weight_scale: legacy255\n    match_w_min: 128\n");
            auto loc = wmPipe(root + "/b.yaml");
            ASSERT_TRUE(loc);
            for (auto& p : pts) p.w = w128;   // (b) U2: 128/255
            ASSERT_TRUE(legacy_wm_fixture::writeRaw(workingMapPath(folder + "/map"), legacy_wm_fixture::kU2, pts));
            ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
            EXPECT_DOUBLE_EQ(loc->m_local_map_cfg.w_min, w_min_a);
            EXPECT_DOUBLE_EQ(loc->m_maintainer_cfg.match_w_min, 128.0 / 255.0);
            ASSERT_EQ(loc->m_model->size(), w_a.size());
            for (size_t i = 0; i < w_a.size(); ++i) EXPECT_FLOAT_EQ(loc->m_model->meta[i].w, w_a[i]);
        }
    }

    // 保存交接带完整元数据 (任务书 3.2): 提交并升格的新结构, 保存后读回标志完整 (kNovel 与 kStatic 都在)。
    // 守护用例: 保存合并处此前只拿 w 再重建标志, 结果相同; 改为交接完整 meta 之后必须仍然相同。
    static void verifyWorkingMapSaveKeepsOverlayFlags() {
        char root[] = "/tmp/rosiwit_wmflags_XXXXXX";
        ASSERT_NE(::mkdtemp(root), nullptr);
        const std::string folder = std::string(root) + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = std::string(root) + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        auto& cfg = loc->m_maintainer_cfg;
        cfg.voxel = 0.3;
        cfg.persistency_unit = 0;
        cfg.persistency_hit_gain = 8 * kT;
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        cfg.base_voxel_w = 128 * kT;
        cfg.match_w_min = 128 * kT;
        loc->m_maintainer->configure(cfg);

        MapData data;                              // 底图点不在观测射线上 (射线沿 y = 0), 否则会被自由票扣死
        data.meta.map_id = folder + "/map";
        KeyFrame k;
        k.cloud.reset(new CloudType);
        PointType base{};
        base.x = 1.1f;
        base.y = 2.0f;
        k.cloud->push_back(base);
        data.keyframes.push_back(k);
        ASSERT_TRUE(loc->setMapData(data));
        CloudType::Ptr observation(new CloudType);
        PointType p{};
        p.x = 4.1f;                              // 离底图点足够远: 新结构
        observation->push_back(p);
        PoseStamped pose;
        pose.time = 3;
        for (int i = 0; i < 20; ++i) {
            auto job = wmMerge(*loc, pose, observation);
            loc->onMapUpdateJob(job);
        }

        ASSERT_TRUE(wmDriveSave(*loc));
        ASSERT_EQ(loc->m_save_ok_n.load(), 1u);
        MapModel saved;
        WorkingMapLoadResult info;
        ASSERT_TRUE(saved.load(workingMapPath(folder + "/map"), &info));
        ASSERT_EQ(saved.size(), 2u);
        int novel = 0;
        for (size_t i = 0; i < saved.size(); ++i) {
            if (saved.points->points[i].x < 4) continue;
            ++novel;
            EXPECT_EQ(saved.meta[i].flags, static_cast<std::uint8_t>(VoxelMeta::kNovel | VoxelMeta::kStatic));
            EXPECT_FLOAT_EQ(saved.meta[i].w, 160.0f * kT);
            EXPECT_FLOAT_EQ(saved.meta[i].v, 0.5f);
        }
        EXPECT_EQ(novel, 1);
    }

    // ---- 读不了的工作图 (评审修复): 存在但打不开、被截断。两条路径都按拒绝处理, 不覆盖、不重生成、不保存 ----
    static void wmWriteU2(const std::string& path, int n, float w = 0.5f) {
        MapModel m;
        for (int i = 0; i < n; ++i) {
            PointType p{};
            p.x = static_cast<float>(i);
            VoxelMeta vm;
            vm.flags = VoxelMeta::kStatic;
            vm.w = w;
            vm.v = 0.5f;
            m.push(p, vm);
        }
        ASSERT_TRUE(m.save(path));
    }
    /// 按 PCD 头算出 (数据区起点, 每点字节, 点数)
    static void wmHeader(const std::string& path, size_t& data_offset, size_t& point_step, size_t& n) {
        const std::string b = wmBytes(path);
        const size_t end = b.find("\nDATA ");
        ASSERT_NE(end, std::string::npos);
        std::istringstream hdr(b.substr(0, end));
        std::string line;
        data_offset = b.find('\n', end + 1) + 1;
        point_step = 0;
        n = 0;
        while (std::getline(hdr, line)) {
            std::istringstream ls(line);
            std::string key;
            ls >> key;
            if (key == "SIZE") {
                int v;
                while (ls >> v) point_step += static_cast<size_t>(v);
            } else if (key == "POINTS") {
                ls >> n;
            }
        }
        ASSERT_GT(point_step, 0u);
        ASSERT_GT(n, 0u);
    }
    /// 把一份合法的工作图截成"头部完好、数据只剩一半"
    static void wmTruncateHalf(const std::string& path) {
        size_t data_offset, point_step, n;
        wmHeader(path, data_offset, point_step, n);
        const off_t keep = static_cast<off_t>(data_offset + point_step * n / 2);
        ASSERT_LT(keep, static_cast<off_t>(wmBytes(path).size()));
        ASSERT_EQ(::truncate(path.c_str(), keep), 0);
    }

    static void verifyWorkingMapFileProtectionUnreadable() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const std::string working = workingMapPath(folder + "/map");
        wmWriteU2(working, 400);
        const std::string good = wmBytes(working);

        // (1) 存在但打不开 (没有读权限): 以前被判成"文件不存在", 随后被重新生成的图覆盖
        if (::geteuid() != 0) {
            ASSERT_EQ(::chmod(working.c_str(), 0000), 0);
            const bool ok = loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f}));
            const bool rejected = loc->m_working_map_rejected.load();
            const bool save_requested = loc->requestWorkingMapSave(loc->m_next_save);
            ASSERT_EQ(::chmod(working.c_str(), 0644), 0);   // 无论结果如何都把权限改回来
            ASSERT_TRUE(ok);
            EXPECT_TRUE(rejected) << "读不了的工作图必须按拒绝处理, 不能当成文件不存在";
            EXPECT_FALSE(save_requested);
            EXPECT_EQ(wmBytes(working), good) << "文件必须原样保留";
            wmWaitIdle(*loc);
        }
        // (2) 被截断 (xzmap 路径): 拒绝, 不保存
        wmTruncateHalf(working);
        const std::string truncated = wmBytes(working);
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
        EXPECT_TRUE(loc->m_working_map_rejected.load());
        EXPECT_FALSE(loc->requestWorkingMapSave(loc->m_next_save));
        EXPECT_EQ(wmBytes(working), truncated);
        // (3) 被截断 (pcd 路径): 拒绝, 不当场覆盖
        const std::string folder2 = root + "/floor2";
        ASSERT_EQ(::mkdir(folder2.c_str(), 0700), 0);
        wmWriteBasePcd(folder2 + "/map", {1.0f, 2.0f, 3.0f});
        const std::string working2 = workingMapPath(folder2 + "/map.pcd");
        wmWriteU2(working2, 400);
        wmTruncateHalf(working2);
        const std::string truncated2 = wmBytes(working2);
        ASSERT_TRUE(loc->setMap(folder2 + "/map.pcd"));
        EXPECT_TRUE(loc->m_working_map_rejected.load());
        EXPECT_EQ(wmBytes(working2), truncated2) << "pcd 路径不得覆盖读不了的工作图";
        EXPECT_FALSE(loc->requestWorkingMapSave(loc->m_next_save));
        wmExpectNoTempLeft(working2);
    }

    // 从被拒绝 (或旧格式) 的图切到另一张图: 标志按新图复位, 保存恢复
    static void verifyWorkingMapFileProtectionRecoversAfterSwitch() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);

        const std::string bad = root + "/rejected";
        ASSERT_EQ(::mkdir(bad.c_str(), 0700), 0);
        std::vector<legacy_wm_fixture::Pt> pts(2);
        pts[0].x = 1; pts[0].w = 0.5f;
        pts[1].x = 2; pts[1].w = 0.5f; pts[1].wm_version = 3;      // 版本混用: 认不出
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(workingMapPath(bad + "/map"), legacy_wm_fixture::kU2, pts));
        ASSERT_TRUE(loc->setMapData(wmMapData(bad + "/map", {1.0f, 2.0f})));
        EXPECT_TRUE(loc->m_working_map_rejected.load());

        // 切到一张没有工作图的正常地图: 复位, 保存恢复正常
        const std::string fresh = root + "/fresh";
        ASSERT_EQ(::mkdir(fresh.c_str(), 0700), 0);
        ASSERT_TRUE(loc->setMapData(wmMapData(fresh + "/map", {1.1f, 2.2f, 3.3f})));
        EXPECT_FALSE(loc->m_working_map_rejected.load());
        EXPECT_FALSE(loc->m_working_map_needs_rewrite.load());
        ASSERT_TRUE(wmDriveSave(*loc));
        EXPECT_EQ(loc->m_save_ok_n.load(), 1u);
        ASSERT_TRUE(wmExists(workingMapPath(fresh + "/map")));

        // 再切到一张旧格式的图: 待重写标记重新置位
        const std::string legacy = root + "/legacy";
        ASSERT_EQ(::mkdir(legacy.c_str(), 0700), 0);
        std::vector<legacy_wm_fixture::Pt> l1(3);
        for (int i = 0; i < 3; ++i) { l1[i].x = 1.0f + static_cast<float>(i); l1[i].w = 128.0f; }
        ASSERT_TRUE(legacy_wm_fixture::writeRaw(workingMapPath(legacy + "/map"), legacy_wm_fixture::kL1, l1));
        ASSERT_TRUE(loc->setMapData(wmMapData(legacy + "/map", {1.0f, 2.0f, 3.0f})));
        EXPECT_FALSE(loc->m_working_map_rejected.load());
        EXPECT_TRUE(loc->m_working_map_needs_rewrite.load());
    }

    // ================= 观测身份、光束表与结算 (2026-12-27, 任务书 4.1、4.2、4.3; P2 后半) =================
    static CloudType::Ptr wmScan(std::initializer_list<float> xs, float z = 1.0f) {
        CloudType::Ptr c(new CloudType);
        for (float x : xs) {
            PointType p{};
            p.x = x;
            p.y = 0.0f;
            p.z = z;
            c->push_back(p);
        }
        c->width = static_cast<uint32_t>(c->size());
        c->height = 1;
        return c;
    }
    static std::shared_ptr<const BeamRays> wmRays(const CloudType::Ptr& scan) {
        BeamRays b;
        for (const auto& p : scan->points) {
            const Eigen::Vector3f d(p.x, p.y, p.z);
            const float len = d.norm();
            if (!(len > 0.f)) continue;
            BeamRay r;
            r.dir = d / len;
            r.range = len;
            r.flags = kBeamValid | kBeamCarve;
            b.rays.push_back(r);
        }
        b.carveable = static_cast<uint32_t>(b.rays.size());
        return std::make_shared<const BeamRays>(std::move(b));
    }
    static int wmTicks(LocalizationPipeline& loc, double x) {
        const auto* m = dynamic_cast<const OverlayMapMaintainer*>(loc.m_maintainer.get());
        return m ? m->persistencyTicksAt(V3D(x, 0.0, 0.0)) : -2;
    }
    /// 等地图更新线程做完 >= n 个任务
    static bool wmWaitDone(LocalizationPipeline& loc, size_t n) {
        if (!loc.m_map_update) return n == 0;
        const auto t0 = std::chrono::steady_clock::now();
        while (loc.m_map_update->stats().done < n) {
            if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(8)) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return true;
    }
    static MapUpdateWorker::Job wmMerge(LocalizationPipeline& loc, const PoseStamped& pose,
                                        const CloudType::Ptr& world) {
        MapUpdateWorker::Job job{MapUpdateWorker::Kind::Merge, pose, world, {}};
        job.gen = loc.m_map_gen.load();
        auto* m = dynamic_cast<OverlayMapMaintainer*>(loc.m_maintainer.get());
        job.obs = m->nextObservation(pose, true);
        CloudType::Ptr body(new CloudType(*world));
        for (auto& p : body->points)
            p.getVector3fMap() = (pose.rot.transpose() * (p.getVector3fMap().cast<double>() - pose.trans)).cast<float>().eval();
        job.rays = wmRays(body);
        return job;
    }
    static MapUpdateWorker::Job wmObservation(LocalizationPipeline& loc, MapUpdateWorker::Kind kind,
                                              const PoseStamped& pose, const CloudType::Ptr& cloud,
                                              bool trusted, double t) {
        MapUpdateWorker::Job job;
        job.kind = kind;
        job.pose = pose;
        job.cloud = cloud;
        job.gen = loc.m_map_gen.load();
        job.obs = loc.makeFrameObservation(pose, t, trusted);
        job.rays = wmRays(cloud);
        return job;
    }

    // 采集时的观测身份: 序号递增; 视角号按连续局部运动生成, 重锚不算运动; 换图后视角从头、序号不归零。
    static void verifyObservationIdentity() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "    persistency_unit: view\n    view_min_trans: 2.0\n    view_min_rot_deg: 30.0\n");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        PoseStamped a;
        a.rot = M3D::Identity();
        a.time = 100.0;
        const auto o1 = loc->makeFrameObservation(a, 100.0, false);
        const auto o2 = loc->makeFrameObservation(a, 100.1, true);
        ASSERT_EQ(o1.id.scan_seq, 1u);
        ASSERT_EQ(o2.id.scan_seq, 2u);
        EXPECT_EQ(o1.id.map_generation, loc->m_map_gen.load());
        EXPECT_NE(o1.id.session_id, 0u);
        EXPECT_EQ(o1.unit.kind, view_voting::VoteUnit::View);
        EXPECT_TRUE(o1.unit == o2.unit);                  // 原地: 同一个视角
        EXPECT_FALSE(o1.trusted);
        EXPECT_TRUE(o2.trusted);
        PoseStamped b = a;
        b.trans = V3D(1.9, 0.0, 0.0);
        EXPECT_TRUE(loc->makeFrameObservation(b, 100.2, true).unit == o1.unit);     // 1.9 m: 不到阈值
        b.trans = V3D(2.0, 0.0, 0.0);
        const auto o4 = loc->makeFrameObservation(b, 100.3, true);
        EXPECT_FALSE(o4.unit == o1.unit);                 // 2 m: 新视角
        EXPECT_EQ(o4.unit.value, o1.unit.value + 1);
        // 重锚: 世界系整体平移 5 m, 不算运动
        Eigen::Matrix4d c = Eigen::Matrix4d::Identity();
        c(0, 3) = 5.0;
        loc->m_view_tracker.rebase(c);
        b.trans = V3D(7.0, 0.0, 0.0);
        EXPECT_TRUE(loc->makeFrameObservation(b, 100.4, true).unit == o4.unit);
        // 换图: 视角从头开始, 扫描序号不归零, 地图代号变了
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
        const auto o6 = loc->makeFrameObservation(b, 100.5, true);
        EXPECT_EQ(o6.id.scan_seq, 6u);
        EXPECT_EQ(o6.unit.value, 1u);
        EXPECT_NE(o6.id.map_generation, o1.id.map_generation);
    }

    // 计票单位的配置取值: 字符串 frame / view / session / day, 数字 0~3 也认 (以前数字被静默忽略)。
    static void verifyUnitConfigParsing() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        struct Case {
            const char* value;
            view_voting::VoteUnit kind;
        };
        const Case cases[] = {
            {"0", view_voting::VoteUnit::Frame},
            {"frame", view_voting::VoteUnit::Frame},
            {"1", view_voting::VoteUnit::View},
            {"view", view_voting::VoteUnit::View},
            {"2", view_voting::VoteUnit::Session},
            {"session", view_voting::VoteUnit::Session},
            {"3", view_voting::VoteUnit::Day},
            {"day", view_voting::VoteUnit::Day},
            {"fortnight", view_voting::VoteUnit::View},      // 未识别: 报出来, 回落到类默认
        };
        for (const Case& c : cases) {
            const std::string config = root + "/unit.yaml";
            wmWriteConfig(config, std::string("    persistency_unit: ") + c.value + "\n");
            auto loc = wmPipe(config);
            ASSERT_TRUE(loc) << c.value;
            const PoseStamped a;
            const auto o = loc->makeFrameObservation(a, 100.0, true);
            EXPECT_EQ(o.unit.kind, c.kind) << "persistency_unit: " << c.value;
        }
    }

    // 光束表 -> 帧末车体系: 光心与端点走同一条路 (同一个去畸变模型); 高度带外的束作废。
    static void verifyBeamPreparation() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        LidarFrame f;
        f.start_time = 100.0;
        f.end_time = 100.1;
        f.cloud.reset(new CloudType);
        const float xs[3] = {3.f, 4.f, 5.f};
        const float zs[3] = {1.f, 1.f, 0.1f};
        const float ts[3] = {0.f, 50.f, 100.f};
        std::vector<RawPoint> raw;
        for (int i = 0; i < 3; ++i) {
            PointType p{};
            p.x = xs[i];
            p.z = zs[i];
            p.curvature = ts[i];
            f.cloud->push_back(p);
            RawPoint r;
            r.x = xs[i];
            r.z = zs[i];
            r.t_ms = ts[i];
            r.ring = static_cast<uint16_t>(i);     // 三条不同的线 (同线同方位的回波会被归成一束)
            raw.push_back(r);
        }
        f.cloud->width = 3;
        f.cloud->height = 1;
        f.beams = std::make_shared<const BeamTable>(buildBeamTable(raw.data(), raw.size(), [](const RawPoint&) { return false; }));
        // 帧内雷达沿 x 移动 0.5 m (线性), 姿态不变: 与 deskewScan 的插值同一套
        LocalizationPipeline::DeskewModel dm;
        dm.valid = true;
        dm.span_ms = 100.0;
        dm.qf = Eigen::Quaterniond::Identity();
        dm.q1 = Eigen::Quaterniond::Identity();
        dm.tf = V3D::Zero();
        dm.te = V3D(0.5, 0.0, 0.0);
        // 高度带 (车体系): 0.2 ~ 2.2 m, 与扫描点云的裁剪同一套
        loc->m_matcher_cfg.match_z_filter = true;
        loc->m_matcher_cfg.match_z_min = 0.2;
        loc->m_matcher_cfg.match_z_max = 2.2;
        loc->m_matcher_cfg.crop_r_valid = true;
        loc->m_matcher_cfg.crop_r = M3D::Identity();
        loc->m_matcher_cfg.crop_t = V3D::Zero();
        loc->m_lidar_to_imu_valid = false;       // 雷达系 = 车体系

        const auto rays = loc->prepareBeams(f, dm);
        ASSERT_TRUE(rays);
        ASSERT_EQ(rays->rays.size(), 3u);
        // 雷达沿 +x 前进: 在帧末坐标系里, 越早时刻的光心越靠后 (x = −0.5·(1−alpha))
        const double want_origin[3] = {-0.5, -0.25, 0.0};
        for (int i = 0; i < 3; ++i) {
            const BeamRay& r = rays->rays[i];
            EXPECT_NEAR(r.origin.x(), want_origin[i], 1e-5) << "beam " << i;
            EXPECT_FLOAT_EQ(r.range, std::sqrt(xs[i] * xs[i] + zs[i] * zs[i])) << "beam " << i;
            EXPECT_NEAR((r.origin + r.range * r.dir).x(), want_origin[i] + xs[i], 1e-4) << "beam " << i;
        }
        EXPECT_TRUE(beamCanCarve(rays->rays[0].flags));
        EXPECT_TRUE(beamCanCarve(rays->rays[1].flags));
        EXPECT_FALSE(beamHasEndpoint(rays->rays[2].flags)) << "端点在高度带外 (z=0.1): 整束作废";
        EXPECT_TRUE(rays->rays[2].flags & kBeamFiltered);
        // 去畸变后的扫描端点与对应的光束端点是同一个点: 两条路走的是同一个变换
        PoseStamped end;
        end.rot = M3D::Identity();
        end.time = 100.1;
        const CloudType::Ptr scan = loc->prepareScan(f, end, nullptr, &dm);
        ASSERT_EQ(scan->size(), 2u);            // 高度带外的那个点被裁掉
        EXPECT_NEAR(scan->points[0].x, 3.0 + want_origin[0], 1e-4);
        EXPECT_NEAR(scan->points[1].x, 4.0 + want_origin[1], 1e-4);
        // 跟踪用的点云不变 (光束表是另一步)
        EXPECT_FLOAT_EQ(f.cloud->points[1].x, 4.f);
    }

    // 结算带着关键帧采集时的身份 (任务书 4.2): 采集时没过写图门的帧不入账; 同一观测的结算任务是重复;
    // 旧地图代号的任务丢弃。
    static void verifySettlementIdentity() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "    persistency_unit: frame\n    base_voxel_w: 128\n    persistency_hit_gain: 8\n");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
        PoseStamped pose;
        pose.rot = M3D::Identity();
        pose.time = 100.0;
        ASSERT_EQ(wmTicks(*loc, 2.0), 128);

        // (1) 采集时没过写图门的关键帧: 结算时不入账
        MapUpdateWorker::Job untrusted =
            wmObservation(*loc, MapUpdateWorker::Kind::Merge, pose, wmScan({2.0f}, 0.0f), false, 100.1);
        loc->onMapUpdateJob(untrusted);
        EXPECT_EQ(wmTicks(*loc, 2.0), 128) << "不可信的关键帧结算后 W 不应变化";

        // (2) 受信的观测经实时路径记一次
        MapUpdateWorker::Job live =
            wmObservation(*loc, MapUpdateWorker::Kind::Localized, pose, wmScan({2.0f}, 0.0f), true, 100.2);
        loc->onMapUpdateJob(live);
        EXPECT_EQ(wmTicks(*loc, 2.0), 136);
        // 同一身份的结算任务是重复
        MapUpdateWorker::Job dup = live;
        dup.kind = MapUpdateWorker::Kind::Merge;
        loc->onMapUpdateJob(dup);
        EXPECT_EQ(wmTicks(*loc, 2.0), 136) << "同一观测的结算任务是重复, 不再记";
        // (3) 旧地图代号的任务: 丢弃
        MapUpdateWorker::Job again =
            wmObservation(*loc, MapUpdateWorker::Kind::Localized, pose, wmScan({2.0f}, 0.0f), true, 100.3);
        loc->onMapUpdateJob(again);
        EXPECT_EQ(wmTicks(*loc, 2.0), 144);      // 对照: 新身份的新任务是会记的
        MapUpdateWorker::Job stale =
            wmObservation(*loc, MapUpdateWorker::Kind::Localized, pose, wmScan({2.0f}, 0.0f), true, 100.4);
        stale.gen = stale.gen - 1;
        loc->onMapUpdateJob(stale);
        EXPECT_EQ(wmTicks(*loc, 2.0), 144) << "旧代号的任务不得落到新图上";
        // (4) 再一个受信观测 (新身份): 再记一次
        MapUpdateWorker::Job last =
            wmObservation(*loc, MapUpdateWorker::Kind::Localized, pose, wmScan({2.0f}, 0.0f), true, 100.5);
        loc->onMapUpdateJob(last);
        EXPECT_EQ(wmTicks(*loc, 2.0), 152);
    }

    // 回滚不污染 (任务书 4.2): 重锚观察窗内不投递受信的实时观测, 也不结算; 窗口结束后结算照常,
    // 带着关键帧采集时的身份。
    static void verifyReanchorWindow() {
        const std::string root = wmMkRoot();
        ASSERT_FALSE(root.empty());
        const std::string config = root + "/test.yaml";
        wmWriteConfig(config, "    persistency_unit: frame\n    base_voxel_w: 128\n    persistency_hit_gain: 8\n");
        auto loc = wmPipe(config);
        ASSERT_TRUE(loc);
        const std::string folder = root + "/floor1";
        ASSERT_EQ(::mkdir(folder.c_str(), 0700), 0);
        ASSERT_TRUE(loc->setMapData(wmMapData(folder + "/map", {1.0f, 2.0f, 3.0f})));
        ASSERT_TRUE(wmWaitDone(*loc, 0));
        PoseStamped pose;
        pose.rot = M3D::Identity();
        pose.time = 100.0;

        loc->m_reanchor_rollback.valid = true;           // 观察窗打开 (修正已生效, 还没确认)
        MapUpdateWorker::Job held =
            wmObservation(*loc, MapUpdateWorker::Kind::Localized, pose, wmScan({2.0f}, 0.0f), true, 100.1);
        loc->submitObservationJob(std::move(held));
        EXPECT_EQ(loc->m_window_dropped.load(), 1u);
        if (loc->m_map_update) EXPECT_EQ(loc->m_map_update->stats().queued, 0u);
        // 两个关键帧都看到了地图点 (2, 0, 0): 相距 1 m, 是两个关键帧; 都过了子图的瞬态过滤 (至少两个关键帧看到)
        loc->m_session_map.reset(pose, 100.0);
        loc->m_session_map.update(*wmScan({2.0f}, 0.0f), pose, loc->makeFrameObservation(pose, 100.2, true), nullptr);
        PoseStamped pose_b = pose;
        pose_b.trans = V3D(1.0, 0.0, 0.0);
        loc->m_session_map.update(*wmScan({1.0f}, 0.0f), pose_b, loc->makeFrameObservation(pose_b, 100.3, true), nullptr);
        ASSERT_EQ(loc->m_session_map.keyframes(), 2u);
        EXPECT_EQ(loc->settleSubmap(LocalizationPipeline::SettleReason::SessionEnd, pose), 0u);
        EXPECT_EQ(loc->m_settle_deferred.load(), 1u);
        EXPECT_EQ(loc->m_session_map.keyframes(), 2u) << "观察窗内不结算: 关键帧留在子图里";
        EXPECT_EQ(wmTicks(*loc, 2.0), 128);

        loc->clearReanchorRollback();                   // 观察窗结束 (确认或回滚都走这里)
        EXPECT_EQ(loc->settleSubmap(LocalizationPipeline::SettleReason::SessionEnd, pose), 2u);
        EXPECT_EQ(loc->m_session_map.keyframes(), 0u);
        ASSERT_TRUE(wmWaitDone(*loc, 2));
        EXPECT_EQ(wmTicks(*loc, 2.0), 144) << "结算带着各关键帧采集时的身份: 两帧各记一次";
        MapUpdateWorker::Job after =
            wmObservation(*loc, MapUpdateWorker::Kind::Localized, pose, wmScan({2.0f}, 0.0f), true, 100.4);
        loc->submitObservationJob(std::move(after));
        ASSERT_TRUE(wmWaitDone(*loc, 3));
        EXPECT_EQ(wmTicks(*loc, 2.0), 152) << "窗口结束后照常投递";
    }
};
} // namespace rosiwit_slam

TEST(SlamPipeline, DiscardsSupersededRelocalization) {
    LocalizationTestAccess::verifyCommands();
}
TEST(SlamPipeline, RejectsEmptyMapAndInvalidSnapshot) {
    LocalizationTestAccess::verifyMapAndOutput();
}
TEST(SlamPipeline, OnlyPublishesFiniteStampedPoses) {
    LocalizationTestAccess::verifyPoseValidation();
}
TEST(SlamPipeline, RejectsStaleAndPreviousFloorObservations) {
    LocalizationTestAccess::verifyElevator();
}
TEST(SlamPipeline, WorkingMapRetryAndFloorIsolation) {
    LocalizationTestAccess::verifyWorkingMap();
}
TEST(SlamPipeline, RelocalizerEnvironmentRefreshesOnReplaceAndClear) {
    LocalizationTestAccess::verifyEnvironmentRefresh();
}
// ---- 工作图文件保护 (任务书 3.1) ----
TEST(LocalizationPipeline, WorkingMapFileProtectionRejectedFileIsNeverOverwritten) {
    LocalizationTestAccess::verifyWorkingMapFileProtectionRejected();
}
TEST(LocalizationPipeline, WorkingMapFileProtectionFirstSaveIsAtomic) {
    LocalizationTestAccess::verifyWorkingMapFileProtectionFirstSave();
}
TEST(LocalizationPipeline, WorkingMapFileProtectionLegacyLoadIsRewrittenAsU2) {
    LocalizationTestAccess::verifyWorkingMapFileProtectionLegacyRewrite();
}
TEST(LocalizationPipeline, WorkingMapFileProtectionLegacyFileWithUnitConfigMatchesUnitFileWithLegacyConfig) {
    LocalizationTestAccess::verifyWorkingMapFileProtectionUnitsRoundTrip();
}
TEST(LocalizationPipeline, WorkingMapSaveKeepsOverlayFlags) {
    LocalizationTestAccess::verifyWorkingMapSaveKeepsOverlayFlags();
}
// ---- 读不了的工作图 (评审修复) ----
TEST(LocalizationPipeline, WorkingMapFileProtectionUnreadableFileIsNeverOverwritten) {
    LocalizationTestAccess::verifyWorkingMapFileProtectionUnreadable();
}
TEST(LocalizationPipeline, WorkingMapFileProtectionRecoversAfterSwitch) {
    LocalizationTestAccess::verifyWorkingMapFileProtectionRecoversAfterSwitch();
}
// ---- 观测身份、光束表与结算 (P2 后半, 2026-12-27) ----
TEST(LocalizationPipeline, ObservationIdentityIsAssignedAtCapture) {
    LocalizationTestAccess::verifyObservationIdentity();
}
TEST(LocalizationPipeline, VoteUnitAcceptsNamesAndNumbers) {
    LocalizationTestAccess::verifyUnitConfigParsing();
}
TEST(LocalizationPipeline, EligibilityPropagationReachesProviderAndTarget) {
    LocalizationTestAccess::verifyEligibilityPropagation();
}
TEST(LocalizationPipeline, StoreErasesDemotedPoints) {
    LocalizationTestAccess::verifyStoreErasesDemotedPoints();
}
TEST(LocalizationPipeline, VolatilityConfigIsReadPerKey) {
    LocalizationTestAccess::verifyVolatilityConfig();
}
TEST(LocalizationPipeline, SaveCarriesVolatility) {
    LocalizationTestAccess::verifySaveCarriesVolatility();
}
TEST(LocalizationPipeline, RestartMatchesTheOnlineEligibility) {
    LocalizationTestAccess::verifyRestartMatchesOnlineEligibility();
}
TEST(LocalizationPipeline, RelocalizerEnvironmentExcludesUnmatchablePoints) {
    LocalizationTestAccess::verifyRelocalizerExcludesUnmatchable();
}
TEST(LocalizationPipeline, BackgroundTargetIsSwappedOnlyWhenNotOlder) {
    LocalizationTestAccess::verifySpareSwapRule();
}
TEST(LocalizationPipeline, MovingCorridorRelockClosesPreviousSession) {
    LocalizationTestAccess::verifyMovingCorridorRelock();
}
TEST(LocalizationPipeline, RejectedScanRollbackMovesBothEstimatorsAndLimitsPublication) {
    LocalizationTestAccess::verifyRejectedRollback();
}
TEST(LocalizationPipeline, BaseSupportExpiresAndCannotCrossSegments) {
    LocalizationTestAccess::verifyProbeBoundaries();
}
TEST(LocalizationPipeline, CorridorTargetIsIndependentOfBridgeRequest) {
    LocalizationTestAccess::verifyCorridorTarget();
}
TEST(LocalizationPipeline, RejectedMatchCannotBootstrapTargetAnchor) {
    LocalizationTestAccess::verifyAnchorBootstrap();
}
TEST(LocalizationPipeline, BridgeShadowDecidesWithoutChangingBehavior) {
    LocalizationTestAccess::verifyBridgeShadow();
}
TEST(LocalizationPipeline, NewWriteGateNeedsBothSwitches) {
    LocalizationTestAccess::verifyNewWriteGateNeedsBothSwitches();
}
TEST(LocalizationPipeline, BridgeSwitchFollowsDecisions) {
    LocalizationTestAccess::verifyBridgeSwitchFollowsDecisions();
}
TEST(LocalizationPipeline, ReflectorSwitchesAreIndependent) {
    LocalizationTestAccess::verifyReflectorSwitches();
}
TEST(LocalizationPipeline, SlipGuardAndObserverAreIndependent) {
    LocalizationTestAccess::verifySlipSwitches();
}
TEST(LocalizationPipeline, BridgeConfigIsReadPerKey) {
    LocalizationTestAccess::verifyBridgeConfig();
}
TEST(LocalizationPipeline, BridgeEndToEndSwitchOnKeepsTrackingThroughOcclusion) {
    LocalizationTestAccess::verifyBridgeEndToEnd(true, true);
}
// 同样是底图约 0.40、联合目标接近 1。两组都有学习锚，只有第一组几何足够唯一。
TEST(LocalizationPipeline, IndependentStructureSupportsBridgeAtFortyPercent) {
    LocalizationTestAccess::verifyBridgeEndToEnd(true, true, true, true, true, 2.4f);
}
TEST(LocalizationPipeline, AmbiguousStructureRejectsWriteAtFortyPercent) {
    LocalizationTestAccess::verifyBridgeEndToEnd(true, true, true, true, true, 2.2f, true);
}
TEST(LocalizationPipeline, BridgeEndToEndSwitchOffBehavesAsBefore) {
    LocalizationTestAccess::verifyBridgeEndToEnd(false, false);
}
TEST(LocalizationPipeline, NewWriteGateNeedsLearningAnchorsNotJustBasePoints) {
    LocalizationTestAccess::verifyBridgeEndToEnd(true, true, true, true);
}
TEST(LocalizationPipeline, NewWriteGateProvenanceWiring) {
    LocalizationTestAccess::verifyNewWriteGateProvenanceWiring();
}
TEST(LocalizationPipeline, BridgeCredibleBarFollowsWeakLine) {
    LocalizationTestAccess::verifyBridgeCredibleBar();
}
TEST(LocalizationPipeline, BridgeForbiddenConditionsAreWired) {
    LocalizationTestAccess::verifyBridgeForbiddenWiring();
}
TEST(LocalizationPipeline, BridgeProbeAgeAndFloorAreHonoured) {
    LocalizationTestAccess::verifyBridgeProbeAge();
}
TEST(LocalizationPipeline, TraceVoxelConfigIsReadPerItem) {
    LocalizationTestAccess::verifyTraceVoxelConfig();
}
TEST(LocalizationPipeline, NewWriteGateStaysShutWithoutIndependentSupport) {
    LocalizationTestAccess::verifyBridgeEndToEnd(true, true, true, false);
}
TEST(LocalizationPipeline, NewWriteGateWritesDuringBridgingWithProvenAnchors) {
    LocalizationTestAccess::verifyBridgeEndToEnd(true, true, true, true, true);
}
TEST(LocalizationPipeline, BeamsFollowTheSameDeskewAsTheScan) {
    LocalizationTestAccess::verifyBeamPreparation();
}
TEST(LocalizationPipeline, SettlementCarriesTheCaptureTimeIdentity) {
    LocalizationTestAccess::verifySettlementIdentity();
}
TEST(LocalizationPipeline, ReanchorWindowHoldsLongTermWrites) {
    LocalizationTestAccess::verifyReanchorWindow();
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
