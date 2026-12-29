#include <gtest/gtest.h>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "algorithms/scan_context/scan_context_lc.h"
#include "algorithms/scan_context/batch_loop_refine.h"
#include "algorithms/ceres_backend/ceres_backend.h"
#include "algorithms/pcd_map_manager/pcd_map_manager.h"
#include "slam_core/slam_pipeline.h"

using namespace rosiwit_slam;

namespace {

CloudType::Ptr makeRoomCloud(float cx = 0.0f, float cy = 0.0f) {
    CloudType::Ptr c(new CloudType());
    for (int i = -20; i <= 20; ++i) {
        const float t = static_cast<float>(i) * 0.1f;
        for (float z : {0.5f, 1.0f}) {
            PointType p;
            // 方形房间四面墙, 局部坐标系
            p.x = cx + 2.0f; p.y = cy + t; p.z = z; c->push_back(p);
            p.x = cx - 2.0f; p.y = cy + t; p.z = z; c->push_back(p);
            p.x = cx + t; p.y = cy + 2.0f; p.z = z; c->push_back(p);
            p.x = cx + t; p.y = cy - 2.0f; p.z = z; c->push_back(p);
        }
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

KeyFrame makeKf(const std::string& id, double x, double y, float yaw) {
    KeyFrame kf;
    kf.id = id;
    kf.timestamp = 1;
    kf.pose.time = 1.0;
    kf.pose.trans = Eigen::Vector3d(x, y, 0.0);
    kf.pose.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    kf.cloud = makeRoomCloud();
    return kf;
}

std::string writeLoopConfig(bool batch_enabled, int gap = 0) {
    const std::string path = "/tmp/rosiwit_test_scan_context_lc.yaml";
    std::ofstream f(path);
    f << "mapping:\n"
      << "  loop_closure:\n"
      << "    min_keyframe_gap: " << gap << "\n"
      << "    spatial_loop_radius_m: 3.0\n"
      << "    max_spatial_candidates: 24\n"
      << "    odom_gate_m: 10.0\n"
      << "    loop_min_index_gap: 1\n"
      << "    match_range: 8.0\n"
      << "    match_inlier_min: 0.5\n"
      << "    match_inlier_rev_min: 0.35\n"
      << "    batch:\n"
      << "      enabled: " << (batch_enabled ? "true" : "false") << "\n"
      << "      radius: 3.0\n"
      << "      gap: 1\n";
    return path;
}

}  // namespace

// 扩展建图 seeded 的旧图关键帧只用于跨会话回环, 不能出现在本会话关键帧导出里
// (否则 finalizeExtendMapping 会把旧图关键帧再加一次 init 变换 -> 重复/错位).
TEST(ScanContextLoopClosureTest, PriorKeyframesNotExportedAsSessionKeyframes) {
    ScanContextLoopClosure lc;
    ASSERT_TRUE(lc.init(writeLoopConfig(false)));
    lc.addPriorKeyFrames({makeKf("prior:old0", 0.0, 0.0, 0.0f)});
    lc.addKeyFrame(makeKf("new0", 0.2, 0.0, 0.0f));

    std::vector<KeyFrame> out;
    ASSERT_TRUE(lc.getKeyframes(out));
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].id, "new0");
}

// 旧图关键帧作为固定锚点加入后, 新会话重访旧区域时回环约束应指向旧图关键帧 id.
TEST(ScanContextLoopClosureTest, DetectsLoopAgainstPriorKeyframe) {
    ScanContextLoopClosure lc;
    ASSERT_TRUE(lc.init(writeLoopConfig(false)));
    lc.addPriorKeyFrames({makeKf("prior:old0", 0.0, 0.0, 0.0f)});
    lc.addKeyFrame(makeKf("new0", 0.25, 0.0, 0.0f));

    bool any = false;
    const std::vector<Constraint> cs = lc.detectConstraints(any);
    ASSERT_TRUE(any);
    ASSERT_FALSE(cs.empty());
    EXPECT_EQ(cs.front().from_kf, "prior:old0");
    EXPECT_EQ(cs.front().to_kf, "new0");
}

TEST(ScanContextLoopClosureTest, PriorIsNotSubjectToSessionTimeGap) {
    ScanContextLoopClosure lc;
    ASSERT_TRUE(lc.init(writeLoopConfig(false, 30)));
    lc.addPriorKeyFrames({makeKf("prior:room", 0., 0., 0.f)});
    lc.addKeyFrame(makeKf("new", .1, 0., 0.f));
    bool any = false;
    const auto cs = lc.detectConstraints(any);
    ASSERT_EQ(cs.size(), 1u);
    EXPECT_EQ(cs[0].from_kf, "prior:room");
}

TEST(ScanContextLoopClosureTest, ExactGapIncludesBoundaryButNeverSelf) {
    ScanContextLoopClosure lc;
    ASSERT_TRUE(lc.init(writeLoopConfig(false, 8)));
    for (int i = 0; i < 8; ++i) lc.addKeyFrame(makeKf(std::to_string(i), 0., 0., 0.f));
    bool any = false;
    EXPECT_TRUE(lc.detectConstraints(any).empty());
    lc.addKeyFrame(makeKf("8", 0., 0., 0.f));
    const auto cs = lc.detectConstraints(any);
    ASSERT_EQ(cs.size(), 1u);
    EXPECT_EQ(cs[0].from_kf, "0");
    EXPECT_EQ(cs[0].to_kf, "8");
}

TEST(BatchLoopTest, LastPruningRoundMustResolveRemainingGraph) {
    std::vector<BatchLoopKeyframe> kfs(2);
    kfs[1].x = 1.;
    BatchLoopParams cfg;
    cfg.iters = 1;
    cfg.odom_sigma = .10;
    cfg.resid_thr = 1.;
    BatchLoop bad;
    bad.i = 1;
    bad.j = 0;
    bad.tx = 2.;
    bad.w_xx = bad.w_yy = 10.;
    bad.w_yaw = 10.;
    std::vector<BatchLoop> loops{bad};
    std::vector<double> poses;
    bool sane = false;
    BatchLoopRefine::solve(kfs, cfg, loops, poses, &sane);
    ASSERT_FALSE(loops[0].active);
    EXPECT_NEAR(poses[3], 1., 1e-5);
    EXPECT_TRUE(sane);
}

TEST(BatchLoopTest, SpatialPairsAgreeWithExhaustiveSearch) {
    std::vector<BatchLoopKeyframe> kfs(100);
    for (int i = 0; i < 100; ++i) {
        kfs[i].x = (i * 19 % 23) - 11;
        kfs[i].y = (i * 17 % 11) - 5;
    }
    BatchLoopParams p;
    p.radius = 4.;
    p.stride = 2;
    p.gap = 8;
    p.time_budget_s = 0.;
    std::vector<BatchMatchRecord> out;
    BatchLoopRefine::match(kfs, p, out);
    size_t pos = 0;
    for (int i = 0; i < 100; i += p.stride)
        for (int j = 0; j + p.gap <= i; j += p.stride) {
            if (std::hypot(kfs[i].x-kfs[j].x, kfs[i].y-kfs[j].y) > p.radius) continue;
            ASSERT_LT(pos, out.size());
            EXPECT_EQ(i, out[pos].i);
            EXPECT_EQ(j, out[pos].j);
            ++pos;
        }
    EXPECT_EQ(pos, out.size());
}

TEST(BatchLoopTest, EqualLengthSidewaysJumpFailsStrainCheck) {
    std::vector<BatchLoopKeyframe> kfs(2);
    kfs[1].x = 1.;
    BatchLoopParams p;
    p.odom_sigma = 1.;
    BatchLoop l;
    l.i = 1;
    l.j = 0;
    l.ty = 1.;
    l.w_xx = l.w_yy = l.w_yaw = 100.;
    std::vector<BatchLoop> loops{l};
    std::vector<double> poses;
    bool sane = true;
    BatchLoopRefine::solve(kfs, p, loops, poses, &sane);
    EXPECT_FALSE(sane);
}

TEST(BackendWorkerMapping, SaveDrainsBothWorkersAndDoesNotRetryEmptyDetection) {
    struct Loop : ScanContextLoopClosure {
        int frames = 0, attempts = 0, fallback = 0, snapshot = -1;
        void addKeyFrame(const KeyFrame&) override { ++frames; }
        std::vector<Constraint> detectConstraints(bool& any) override {
            ++attempts;
            any = false;
            return {};
        }
        bool detect(PoseStamped&, double&, std::string&) override {
            ++fallback;
            return false;
        }
        std::vector<Constraint> detectConstraintsBatch() override {
            snapshot = frames;
            return {};
        }
    };
    auto backend = std::make_shared<CeresBackend>();
    auto loop = std::make_shared<Loop>();
    auto map = std::make_shared<PcdMapManager>();
    ASSERT_TRUE(map->init("nonexistent.yaml"));
    auto worker = std::make_shared<BackendWorker>(backend, map, loop, std::make_shared<AnchorState>());
    for (int i = 1; i <= 15; ++i) {
        auto kf = makeKf(std::to_string(i), .1*i, 0., 0.f);
        kf.pose.time = i;
        worker->push(BackendTask::MAPPING_FRAME, kf);
    }
    worker->start();
    EXPECT_FALSE(worker->refineAllLoops());
    worker->stopAsync();
    EXPECT_EQ(15, loop->snapshot);
    EXPECT_EQ(1, loop->attempts);
    EXPECT_EQ(0, loop->fallback);
    PoseStamped last;
    EXPECT_TRUE(backend->getPoseById("15", last));
    std::vector<Observation> obs;
    ASSERT_TRUE(map->getObservations(obs));
    EXPECT_EQ(15u, obs.size());
}

TEST(LoopMatcher2D, DenseAdjacentCellsMatchBruteForce) {
    ScanMatcher2D::Points target, src;
    for (int i = 0; i < 120; ++i) {
        target.x.push_back((i % 9) * .012f);
        target.y.push_back((i % 4) * .29f + (i % 5) * .004f);
        src.x.push_back(.03f);
        src.y.push_back(i * .009f);
    }
    for (double radius : {.02, .10, .34}) {
        int expected = 0;
        for (size_t i = 0; i < src.size(); ++i)
            for (size_t j = 0; j < target.size(); ++j)
                if (std::hypot(double(src.x[i])-target.x[j], double(src.y[i])-target.y[j]) < radius) {
                    ++expected;
                    break;
                }
        EXPECT_DOUBLE_EQ(double(expected) / src.size(),
                         ScanMatcher2D::inlierFraction(src, target, 0., 0., 0., radius));
    }
}

TEST(LoopMatcher2D, OffCenterPointsRecoverRigidTransform) {
    MatcherConfig2D cfg;
    cfg.t_max = .25;
    cfg.yaw_max_deg = 2.;
    const double a = .0017, dx = .014, dy = -.013;
    ScanMatcher2D::Points src, tgt;
    for (int i = 0; i < 50; ++i) {
        const double x = 5. + (i%10)*.19, y = .8 + (i/10)*.24 + .008*(i%7);
        src.x.push_back(x);
        src.y.push_back(y);
        tgt.x.push_back(std::cos(a)*x - std::sin(a)*y + dx);
        tgt.y.push_back(std::sin(a)*x + std::cos(a)*y + dy);
    }
    const auto r = ScanMatcher2D(cfg).match(src, src, tgt, 0., 0., 0.);
    ASSERT_TRUE(r.ok);
    EXPECT_NEAR(1., r.inlier_fwd, 1e-9);
    EXPECT_NEAR(1., r.inlier_rev, 1e-9);
    EXPECT_NEAR(dx, r.tx, 1e-5);
    EXPECT_NEAR(dy, r.ty, 1e-5);
    EXPECT_NEAR(a, r.yaw, 1e-5);
    EXPECT_LT(r.rmse, 1e-5);
}
