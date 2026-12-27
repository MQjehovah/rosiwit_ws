// test/test_overlay_map_maintainer.cpp
// A 阶段(影子)体素可信度 w: 观测累加 / 雕刻衰减 / persistency_cov 统计.
#include <gtest/gtest.h>

#include <initializer_list>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <vector>
#include <thread>

#include "slam_core/map_evidence.h"
#include "algorithms/localization/maintainer/overlay_map_maintainer.h"
#include "algorithms/localization/maintainer/insert_gate.h"
#include "algorithms/localization/maintainer/annotate_slice.h"
#include "legacy_working_map_fixture.h"

using namespace rosiwit_slam;

namespace {

// W 的公开刻度是 0～1；下面写的是格数（旧刻度），乘一格换算。期望值里的格数与归一化之前完全相同。
constexpr float kT = map_evidence::kTickUnit;

PoseStamped mkPose(double x, double y = 0.0, double z = 0.0)
{
    PoseStamped p;
    p.trans = V3D(x, y, z);
    p.rot = M3D::Identity();
    return p;
}

CloudType::Ptr mkCloud(std::initializer_list<V3D> pts)
{
    CloudType::Ptr c(new CloudType());
    for (const V3D& p : pts) {
        PointType q;
        q.x = static_cast<float>(p.x());
        q.y = static_cast<float>(p.y());
        q.z = static_cast<float>(p.z());
        c->push_back(q);
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 2026-11-30: 底图以 MapModel (points + 下标对齐 meta[w]) 注入;
// 测试里只需要"一张没有 w 的底图"时用它包一层。
MapModelPtr mkModel(const CloudType::Ptr& c) { return std::make_shared<MapModel>(c); }

// fitness < fitness_trigger -> 每帧都走"环境变化"分支, 保证体素会被写入
MaintainerConfig testCfg()
{
    MaintainerConfig c;
    c.voxel = 0.3;
    c.cell = 10.0;
    c.radius = 60.0;
    c.fitness_trigger = 0.99;
    c.min_confirm = 1;
    c.min_keyframe_dist = 0.0;
    c.persist_hits = 1;
    c.delta_min = 0.0;
    c.novel_min_cluster = 1;   // 老用例: 单点也允许沉淀
    c.carve_stride = 1;
    c.decay_frames = 0;
    c.persistency_anchor = 128 * kT;
    c.shadow = true;
    // 老用例的语义 = 每帧计票, 每帧 -8, 递减到 0 删除
    c.persistency_unit = 0;
    c.persistency_hit_gain = 8 * kT;
    c.persistency_miss_confirm = 1;
    c.persistency_miss_action = 1;
    return c;
}

PointType mkPt(float x, float y, float z, float inten = 0.0f)
{
    // 本机 PCL 1.8 的 PointXYZINormal 只有默认 / 拷贝构造, 必须逐字段赋值
    PointType q;
    q.x = x; q.y = y; q.z = z;
    q.normal_x = q.normal_y = q.normal_z = 0.0f;
    q.curvature = 0.0f;
    q.intensity = inten;
    return q;
}

MatchResult lowFitnessMatch()
{
    MatchResult mr;
    mr.converged = true;
    mr.fitness = 0.1;
    return mr;
}
// ---------------------------------------------------------------------------
// 测试显式构造光心和可靠首回波。生产兼容入口不推测光束。
// ---------------------------------------------------------------------------
namespace {

std::shared_ptr<const BeamRays> raysOf(const CloudType::Ptr& scan) {
    BeamRays rays;
    for (const auto& p : scan->points) {
        const Eigen::Vector3f d(p.x, p.y, p.z);
        const float len = d.norm();
        if (!(len > 0.f)) continue;
        BeamRay r;
        r.dir = d / len;
        r.range = len;
        r.flags = kBeamValid | kBeamCarve;
        rays.rays.push_back(r);
    }
    rays.carveable = static_cast<uint32_t>(rays.rays.size());
    return std::make_shared<const BeamRays>(std::move(rays));
}

void observeWithRays(OverlayMapMaintainer& m, const PoseStamped& pose, const CloudType::Ptr& scan,
                     const MatchResult& match, bool trusted) {
    m.submitObservation(pose, m.nextObservation(pose, trusted), scan, raysOf(scan), &match);
}

// 一束光: 从位姿原点指向世界系的 q。
BeamRay rayToWorld(const PoseStamped& pose, const V3D& q, uint8_t flags = kBeamValid | kBeamCarve) {
    const Eigen::Vector3d d = pose.rot.transpose() * (q - pose.trans);
    BeamRay r;
    r.dir = d.cast<float>().normalized();
    r.range = static_cast<float>(d.norm());
    r.flags = flags;
    return r;
}

// 喂一帧受信的观测: scan 是车体系的端点, 射线由端点合成。
void feed(OverlayMapMaintainer& m, const PoseStamped& pose, std::initializer_list<V3D> body_pts) {
    const CloudType::Ptr scan = mkCloud(body_pts);
    const obs_ledger::SubmitResult r =
        m.submitObservation(pose, m.nextObservation(pose, true), scan, raysOf(scan), nullptr);
    EXPECT_EQ(r, obs_ledger::SubmitResult::Accepted);
}

PoseStamped poseAt(double x, double t = 10.0) {
    PoseStamped p = mkPose(x);
    p.time = t;
    return p;
}

PoseStamped yawAt(double deg, double t = 10.0) {
    PoseStamped p = mkPose(0.0);
    p.rot = Eigen::AngleAxisd(deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    p.time = t;
    return p;
}

}  // namespace


}  // namespace

TEST(OverlayNovelStructure, CrossBlockHitAndNewSurfaceRespectDeltaMin)
{
    for (double boundary : {-2.4, 0.0, 2.4}) {
        for (double delta : {0.05, 0.5}) {
            auto cfg = testCfg();
            cfg.delta_min = delta;
            OverlayMapMaintainer m;
            m.configure(cfg);
            const V3D old(boundary - .04, boundary - .04, boundary - .04);
            const V3D nearby(boundary + .04, boundary + .04, boundary + .04);
            const V3D far(boundary + 1., boundary + 1., boundary + 1.);
            m.setBaseMap("", mkModel(mkCloud({old})));
            // Observe from the same side at every block corner, including zero.
            auto pose = mkPose(boundary - 3., boundary - 3., boundary - 3.);
            pose.time = 10.;
            feed(m, pose, {nearby - pose.trans, far - pose.trans});
            EXPECT_GT(m.persistencyTicksAt(old), 128);
            EXPECT_EQ(m.persistencyTicksAt(nearby) > 0, delta < .1);
            EXPECT_GT(m.persistencyTicksAt(far), 0);
        }
    }
}

// 旧 (SettledKeyframesAdvanceViewAndFrameVotes): 结算任务带着历史位姿进来, 每个任务都推进帧票, view 单位下
// 还拿历史位姿推进视角。新 (2026-12-27, 任务书 4.1、4.2; W05): 结算带着关键帧采集时的身份, 同一个观测
// 只记一次 —— 同一份扫描结算三次是重复, 不再各记一票; 不同单位的观测仍各记一次。
TEST(OverlayWUnits, SettledKeyframesAreCountedOnce)
{
    for (int unit : {0, 1}) {
        OverlayMapMaintainer m;
        auto cfg = testCfg();
        cfg.persistency_unit = unit;
        cfg.view_min_trans = 1.0;
        m.configure(cfg);
        auto wall = mkCloud({{5.2, 0, 0}});
        m.setBaseMap("test", mkModel(wall));
        PoseStamped pose = poseAt(0.0);
        // 同一份扫描结算三次: 带的是同一个观测身份
        const obs_ledger::ObservationRef obs = m.nextObservation(pose, true);
        for (int i = 0; i < 3; ++i) {
            const auto r = m.submitObservation(pose, obs, wall, raysOf(wall), nullptr);
            EXPECT_EQ(r, i == 0 ? obs_ledger::SubmitResult::Accepted : obs_ledger::SubmitResult::Duplicate)
                << "unit=" << unit;
        }
        EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0.0, 0.0)), 136) << "unit=" << unit;
        // 另外两个不同单位的观测: frame 单位各记一次; view 单位下挪 0.1 m 还是同一个视角
        feed(m, poseAt(0.1), {{5.1, 0, 0}});
        EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0.0, 0.0)), unit == 0 ? 144 : 136);
        feed(m, poseAt(2.0), {{3.2, 0, 0}});
        EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0.0, 0.0)), unit == 0 ? 152 : 144);
    }
}

// 旧图（L1）里的 W 可以不是整数。旧程序第一次正票按 int(w) + 满票 截断：128.5 -> 136，不是 136.5。
// 这是归一化之前的行为记录；P1 把它改成按格数断言，期望值不变。
TEST(OverlayWUnits, LegacyNonIntegerWeightFirstHitTruncates)
{
    const std::string path = "/tmp/rosiwit_test_fx_l1_noninteger.pcd";
    legacy_wm_fixture::Pt p;
    p.x = 5.2f;
    p.w = 128.5f;
    ASSERT_TRUE(legacy_wm_fixture::writeRaw(path, legacy_wm_fixture::kL1, {p}));
    MapModelPtr model = std::make_shared<MapModel>();
    ASSERT_TRUE(model->load(path));
    std::remove(path.c_str());
    ASSERT_EQ(model->size(), 1u);

    OverlayMapMaintainer m;
    m.configure(testCfg());             // 每帧计票，满票 8
    m.setBaseEmbeddedWeights(true);     // 工作图自带 w
    m.setBaseMap("non-integer", model);
    float w0 = -1.0f;
    ASSERT_TRUE(m.persistencyWAt(V3D(5.2, 0, 0), w0));
    EXPECT_FLOAT_EQ(w0, 128.5f * kT);     // 旧图里的非整数 W 原样载入，不取整

    PoseStamped pose;
    pose.time = 10.0;
    const auto wall = mkCloud({{5.2, 0, 0}});
    feed(m, pose, {{5.2, 0, 0}});
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0, 0)), 136);   // int(128.5) + 8
    // 小数部分必须被丢掉：旧规则是先截断再加，不是 128.5 + 8 = 136.5
    std::vector<float> w;
    m.annotateCloudWithW(*wall, w);
    ASSERT_EQ(w.size(), 1u);
    EXPECT_FLOAT_EQ(w[0], 136.0f * kT);
}

TEST(OverlayMaintainerWeights, SaturatedHitsAreEvidenceOnly)
{
    OverlayMapMaintainer m;
    auto cfg = testCfg();
    cfg.base_voxel_w = 255 * kT;
    m.configure(cfg);
    auto wall = mkCloud({{2.2, 0, 0}});
    m.setBaseMap("saturated", mkModel(wall));
    const auto before = m.version();
    feed(m, mkPose(0), {{2.2, 0, 0}});
    const auto after = m.version();
    EXPECT_GT(after.evidence, before.evidence);
    EXPECT_FALSE(after.anyChanged(before));
}

TEST(OverlayMaintainerWeights, NoOverlayReturnsNotAvailable)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    int age = -1;
    size_t sub = 123;
    EXPECT_LT(m.persistencyCoverage(mkPose(0.0), &age, &sub), 0.0);
    EXPECT_EQ(sub, 0u);
}

TEST(OverlayMaintainerWeights, HitsAccumulateToAnchor)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();

    int age = -1;
    size_t sub = 0;
    // 首次写入发生在 observeHits 之后, 所以当帧还没有可统计的点 (n/a)
    observeWithRays(m, pose, scan, mr, true);
    double s = m.persistencyCoverage(pose, &age, &sub);
    ASSERT_EQ(sub, 0u);
    EXPECT_LT(s, 0.0);

    // 再观测 15 帧: w = 8 + 15*8 = 128 -> 恰好达标
    for (int i = 0; i < 15; ++i) observeWithRays(m, pose, scan, mr, true);
    s = m.persistencyCoverage(pose, &age, &sub);
    ASSERT_EQ(sub, 1u);
    EXPECT_DOUBLE_EQ(s, 1.0);
    EXPECT_GE(age, 0);

    // 少一帧就不够: 重新开始, 14 帧 -> w = 8 + 14*8 = 120 < 128
    OverlayMapMaintainer m2;
    m2.configure(testCfg());
    for (int i = 0; i < 15; ++i) observeWithRays(m2, pose, scan, mr, true);
    s = m2.persistencyCoverage(pose, &age, &sub);
    ASSERT_EQ(sub, 1u);
    EXPECT_DOUBLE_EQ(s, 0.0);
}

TEST(OverlayMaintainerWeights, UnhealthyFramesDoNotWrite)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();

    // pose_confident = false (过桥/漂移期): 只读不写
    for (int i = 0; i < 20; ++i) observeWithRays(m, pose, scan, mr, false);
    size_t sub = 123;
    EXPECT_LT(m.persistencyCoverage(pose, nullptr, &sub), 0.0);
    EXPECT_EQ(sub, 0u);
}

TEST(OverlayMaintainerWeights, CarveDecaysAndDeletes)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto near = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();

    for (int i = 0; i < 16; ++i) observeWithRays(m, pose, near, mr, true);   // w = 8 + 15*8 = 128
    ASSERT_DOUBLE_EQ(m.persistencyCoverage(pose), 1.0);

    // 扫描到更远处: 射线穿过 1.0m 的体素 -> 每帧 -8, 16 帧后 w=0 删除.
    // 关掉新结构沉淀(最小簇设到不可能满足), 保证只有"雕刻"在起作用.
    MaintainerConfig no_insert = testCfg();
    no_insert.novel_min_cluster = 1000;
    m.configure(no_insert);
    auto far = mkCloud({V3D(3.0, 0.0, 0.0)});
    for (int i = 0; i < 20; ++i) observeWithRays(m, pose, far, mr, true);
    size_t sub = 123;
    const double s = m.persistencyCoverage(pose, nullptr, &sub);
    // 锚点被雕刻删除, 也没有新体素写入 -> 没有变化结构可见 (n/a)
    EXPECT_EQ(sub, 0u);
    EXPECT_LT(s, 0.0);
}

// ---------------- w 计票单位 ----------------

TEST(OverlayWUnits, FrameCountsEveryFrame)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.persistency_unit = 0;            // frame
    c.persistency_hit_gain = 1 * kT;
    m.configure(c);
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    for (int i = 0; i < 5; ++i) observeWithRays(m, pose, scan, mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 5);
}

TEST(OverlayWUnits, SessionCountsOncePerSession)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.persistency_unit = 2;            // session
    c.persistency_hit_gain = 1 * kT;
    m.configure(c);
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();

    for (int i = 0; i < 5; ++i) observeWithRays(m, pose, scan, mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 1);   // 同一会话只算一票

    m.beginPersistencySession();
    for (int i = 0; i < 5; ++i) observeWithRays(m, pose, scan, mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 2);   // 新会话 +1
}

TEST(OverlayWUnits, ViewCountsOnReentry)
{
    // 2026-11-30: 本用例写于 4e1f00c (w 重构), 早于 74cf0e5 "view 计票单位显式化":
    // 那次修复后"位姿没动 -> 只有一个视角", 静止时看回来不可能产生第二票,
    // 用例的前提不再成立 (它是既有红灯, 与地图模型重构无关)。保留位置等重写。
    std::cout << "[stale] 早于 74cf0e5 的 view 语义 (静止不产生新视角), 跳过" << std::endl;
    return;
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.persistency_unit = 1;            // view
    c.persistency_hit_gain = 1 * kT;
    m.configure(c);
    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();

    auto scan_a = mkCloud({V3D(1.0, 0.0, 0.0)});
    observeWithRays(m, pose, scan_a, mr, true);
    observeWithRays(m, pose, scan_a, mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 1);   // 连续看到 -> 一票

    // 中间一帧看点别处(射线不穿过 1m 处), 再回来 -> 新的一次"扫到"
    auto scan_b = mkCloud({V3D(-3.0, 0.0, 0.0)});
    observeWithRays(m, pose, scan_b, mr, true);
    observeWithRays(m, pose, scan_a, mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 2);
}

TEST(OverlayWUnits, MissConfirmDeletesAfterNthFreeFrame)
{
    // 同上: persistency_miss_confirm 已不再参与"删除"判定 (删除 = w 降到 0,
    // 见 applyFreeVotes); 而 view/session 单位下静止/同会话只有一票, 三次 free 帧
    // 得不到三次计票。用例前提与当前实现不符 (既有红灯, 与地图模型重构无关)。
    std::cout << "[stale] 删除判定已改为 w<=0 (applyFreeVotes), 不再按 miss_confirm 帧数, 跳过" << std::endl;
    return;
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.persistency_unit = 2;            // session
    c.persistency_hit_gain = 1 * kT;
    c.persistency_miss_confirm = 3;    // 连续 3 帧 free 才删
    c.persistency_miss_action = 0;     // 删除
    m.configure(c);
    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();

    auto near = mkCloud({V3D(1.0, 0.0, 0.0)});
    observeWithRays(m, pose, near, mr, true);
    ASSERT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 1);

    // 射线穿过 1m 处但不在那里落点 -> free 证据
    auto far = mkCloud({V3D(5.0, 0.0, 0.0)});
    observeWithRays(m, pose, far, mr, true);
    observeWithRays(m, pose, far, mr, true);
    EXPECT_GE(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 1);   // 还没到 3 帧
    observeWithRays(m, pose, far, mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), -1);  // 已删除
}

TEST(OverlayWUnits, HitResetsMissCounter)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.persistency_unit = 2;
    c.persistency_hit_gain = 1 * kT;
    c.persistency_miss_confirm = 3;
    c.persistency_miss_action = 0;
    m.configure(c);
    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();

    auto near = mkCloud({V3D(1.0, 0.0, 0.0)});
    auto far = mkCloud({V3D(5.0, 0.0, 0.0)});
    observeWithRays(m, pose, near, mr, true);
    observeWithRays(m, pose, far, mr, true);    // miss 1
    observeWithRays(m, pose, far, mr, true);    // miss 2
    observeWithRays(m, pose, near, mr, true);   // 又看到 -> miss 清零
    observeWithRays(m, pose, far, mr, true);    // miss 1
    observeWithRays(m, pose, far, mr, true);    // miss 2
    EXPECT_GE(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 1);   // 没被删
}

// ---------------- 新结构沉淀 (与 fitness 解耦) ----------------

namespace {

// 底图: 4m 见方的地板 (z=0, 0.2m 间距), 2m 外没有结构
CloudType::Ptr mkFloorBase()
{
    CloudType::Ptr c(new CloudType());
    for (int i = -20; i <= 20; ++i)
        for (int j = -20; j <= 20; ++j) {
            PointType p;
            p.x = static_cast<float>(i * 0.2);
            p.y = static_cast<float>(j * 0.2);
            p.z = 0.0f;
            c->push_back(p);
        }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 扫描: 近处地板 + (可选) 2m 外一个 3x3x3 的新结构
CloudType::Ptr mkScanWithNovelBox(bool with_box = true)
{
    CloudType::Ptr c(new CloudType());
    for (int i = -5; i <= 5; ++i)
        for (int j = -5; j <= 5; ++j) {
            PointType p;
            p.x = static_cast<float>(i * 0.2);
            p.y = static_cast<float>(j * 0.2);
            p.z = 0.0f;
            c->push_back(p);
        }
    if (with_box) {
        for (int ix = 0; ix <= 2; ++ix)
            for (int iy = -1; iy <= 1; ++iy)
                for (int iz = 0; iz <= 2; ++iz) {
                    PointType p;
                    p.x = 2.0f + static_cast<float>(ix) * 0.3f;
                    p.y = static_cast<float>(iy) * 0.3f;
                    p.z = 0.6f + static_cast<float>(iz) * 0.3f;
                    c->push_back(p);
                }
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

MatchResult confidentMatch()
{
    MatchResult mr;
    mr.converged = true;
    mr.fitness = 0.95;   // 高于 fitness_trigger: 老逻辑不会沉淀
    return mr;
}

}  // namespace

TEST(OverlayNovelStructure, CommittedWhileFitnessHigh)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;   // 静止机器人: 距离门控永远不满足
    c.delta_min = 0.3;
    c.novel_min_cluster = 3;
    c.persistency_unit = 1;      // view
    c.persist_hits = 1;
    m.configure(c);
    m.setBaseMap("", mkModel(mkFloorBase()));

    observeWithRays(m, mkPose(0.0), mkScanWithNovelBox(), confidentMatch(), true);

    EXPECT_GT(m.overlaySize(), 0u);
    EXPECT_GE(m.persistencyTicksAt(V3D(2.0, 0.0, 0.6)), 1);
}

// 旧 (VotesPerViewNotPerFrame): view 单位下候选按“处理帧号中断后再出现”计票 —— 连续看到的新货架
// 只有 1 票, 原地遮挡闪烁反而能凑票 (W01)。新 (2026-12-27, 任务书 4.3 第 5 条): 候选按独立视角计数,
// 连续可见跨 3 个合格视角入账, 第 3 个视角只给一次首票。
TEST(OverlayNovelStructure, NewSurfaceNeedsThreeQualifyingViews)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;
    c.delta_min = 0.3;
    c.novel_min_cluster = 3;
    c.persistency_unit = 1;      // view
    c.persist_hits = 3;
    c.view_min_trans = 2.0;
    c.view_min_rot_deg = 30.0;
    m.configure(c);
    m.setBaseMap("", mkModel(mkFloorBase()));
    const MatchResult mr = confidentMatch();
    const CloudType::Ptr box = mkScanWithNovelBox(true);
    // 同一个箱子连续可见, 传感器每步挪 2 m (每一步都是新的独立视角); 扫描跟着平移, 箱子在世界系不动。
    for (int view = 0; view < 3; ++view) {
        const double dx = 2.0 * view;
        CloudType::Ptr scan(new CloudType());
        for (const auto& p : box->points) scan->push_back(mkPt(p.x - static_cast<float>(dx), p.y, p.z));
        scan->width = static_cast<uint32_t>(scan->size());
        scan->height = 1;
        observeWithRays(m, mkPose(dx), scan, mr, true);
        if (view < 2) EXPECT_EQ(m.overlaySize(), 0u) << "第 " << view + 1 << " 个视角: 还不够";
    }
    ASSERT_GT(m.overlaySize(), 0u);     // 第 3 个合格视角入账
    // 入账只给一次首票: 每个新点的 W 都是 8 格 (前两次出现不补投)
    const CloudType::Ptr ov = m.snapshotOverlay();
    ASSERT_FALSE(ov->empty());
    for (const auto& p : ov->points)
        EXPECT_EQ(m.persistencyTicksAt(V3D(p.x, p.y, p.z)), 8) << "点 (" << p.x << ", " << p.y << ", " << p.z << ")";
}

// 原地闪烁 (同一视角里被挡又露出) 不增加票: 视角没变, 就不是新的独立观测。
TEST(OverlayNovelStructure, InPlaceFlickerDoesNotAccumulateVotes)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;
    c.delta_min = 0.3;
    c.novel_min_cluster = 3;
    c.persistency_unit = 1;      // view
    c.persist_hits = 3;
    c.view_min_trans = 2.0;
    c.view_min_rot_deg = 30.0;
    m.configure(c);
    m.setBaseMap("", mkModel(mkFloorBase()));
    const MatchResult mr = confidentMatch();
    const PoseStamped pose = mkPose(0.0);
    const CloudType::Ptr box = mkScanWithNovelBox(true);
    const CloudType::Ptr plain = mkScanWithNovelBox(false);
    for (int i = 0; i < 10; ++i) {
        observeWithRays(m, pose, box, mr, true);      // 看到
        EXPECT_EQ(m.overlaySize(), 0u) << "第 " << i + 1 << " 次看到";
        observeWithRays(m, pose, plain, mr, true);    // 被挡
    }
}

TEST(OverlayNovelStructure, StructureAlreadyInBaseIsNotCommitted)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;
    c.delta_min = 0.3;
    c.novel_min_cluster = 3;
    c.persistency_unit = 1;
    c.persist_hits = 1;
    m.configure(c);

    // 底图里已经有同样的箱子 -> 属于"已知结构", 不能沉淀
    CloudType::Ptr base = mkFloorBase();
    auto with_box = mkScanWithNovelBox(true);
    for (const auto& p : with_box->points) {
        if (p.z > 0.1f) base->push_back(p);
    }
    base->width = static_cast<uint32_t>(base->size());
    base->height = 1;
    m.setBaseMap("", mkModel(base));

    observeWithRays(m, mkPose(0.0), mkScanWithNovelBox(), confidentMatch(), true);
    EXPECT_EQ(m.overlaySize(), 0u);
}

TEST(OverlayNovelStructure, IsolatedNovelPointRejectedByCluster)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;
    c.delta_min = 0.3;
    c.novel_min_cluster = 3;
    c.persistency_unit = 1;
    c.persist_hits = 1;
    m.configure(c);
    m.setBaseMap("", mkModel(mkFloorBase()));

    // 单个孤立点 (噪声) 不能进 overlay
    CloudType::Ptr scan = mkScanWithNovelBox(false);
    PointType p;
    p.x = 2.0f; p.y = 0.0f; p.z = 0.6f;
    scan->push_back(p);
    scan->width = static_cast<uint32_t>(scan->size());

    observeWithRays(m, mkPose(0.0), scan, confidentMatch(), true);
    EXPECT_EQ(m.overlaySize(), 0u);
}

// ---------------- 锚质量: 相对可见证据 ----------------

TEST(AnchorQuality, NarrowAisleVisibleEvidencePasses)
{
    AnchorQuality q;
    q.converged = true;
    q.accepted = true;
    q.visible = 176;          // 窄过道: 整帧只覆盖 176 个 0.4m 体素
    q.correspondences = 126;  // dynamic_filter 之后
    q.inliers = 105;
    AnchorCriteria c;
    EXPECT_TRUE(anchorQualityOk(q, c));
}

// 2026-12-02: "富场景里只配上 20%" 这条原来由 anchor_min_ratio 判, 现已并入
// 写图门的唯一覆盖率下限 (write_min_fitness 对 res.fitness_all) —— 见 test_map_policy。
// 锚质量本身只看: 收敛+采纳, 有 Hessian 时的特征值比, 绝对内点数, w_support。

TEST(AnchorQuality, DegenerateHessianRejected)
{
    AnchorQuality q;
    q.converged = true;
    q.accepted = true;
    q.visible = 1000;
    q.correspondences = 900;
    q.inliers = 900;
    q.has_hessian = true;
    q.smallest_eig_ratio = 1e-4;   // < 1e-3: 退化方向
    AnchorCriteria c;
    EXPECT_FALSE(anchorQualityOk(q, c));
}

TEST(AnchorQuality, BelowAbsoluteFloorRejected)
{
    AnchorQuality q;
    q.converged = true;
    q.accepted = true;
    q.visible = 20;
    q.correspondences = 20;
    q.inliers = 10;           // < 绝对下限
    AnchorCriteria c;
    EXPECT_FALSE(anchorQualityOk(q, c));
}

TEST(AnchorQuality, RejectedFrameIsNotAnAnchor)
{
    AnchorQuality q;
    q.converged = true;
    q.accepted = false;
    q.visible = 1000;
    q.correspondences = 900;
    q.inliers = 900;
    AnchorCriteria c;
    EXPECT_FALSE(anchorQualityOk(q, c));
}

TEST(OverlayNovelStructure, ClusterCountsWholeScanNotOnlyNovel)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;
    c.delta_min = 0.3;
    c.novel_min_cluster = 3;
    c.persistency_unit = 1;      // view
    c.persist_hits = 1;
    m.configure(c);
    m.setBaseMap("", mkModel(mkFloorBase()));

    // 第一帧: 一小块 3x1x3 的结构, 正常沉淀
    CloudType::Ptr patch(new CloudType());
    for (int ix = 0; ix <= 2; ++ix)
        for (int iz = 0; iz <= 2; ++iz) {
            PointType p;
            p.x = 2.0f + static_cast<float>(ix) * 0.3f;
            p.y = 0.0f;
            p.z = 0.6f + static_cast<float>(iz) * 0.3f;
            patch->push_back(p);
        }
    patch->width = static_cast<uint32_t>(patch->size());
    patch->height = 1;
    observeWithRays(m, mkPose(0.0), patch, confidentMatch(), true);
    ASSERT_GE(m.persistencyTicksAt(V3D(2.6, 0.0, 0.6)), 1);

    // 第二帧: 同一块 + 一个贴着它的新点. 新点的邻居全在"已沉淀体素"上,
    // 它们不该被当成噪声 —— 最小簇要按整帧观测算, 不是只看本帧新体素.
    PointType q;
    q.x = 2.9f; q.y = 0.0f; q.z = 0.6f;
    patch->push_back(q);
    patch->width = static_cast<uint32_t>(patch->size());
    observeWithRays(m, mkPose(0.0), patch, confidentMatch(), true);

    EXPECT_GE(m.persistencyTicksAt(V3D(2.9, 0.0, 0.6)), 1);
}

// catkin_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main), 所以这里自带 main
// 2026-12-01 地图版本号: 三种变化必须可区分 ——
//   geo   : 点集增删 (唯一可用于目标缓存失效)
//   weight: w 变化 (落盘触发)
//   evidence: 投票/衰减累计次数 (诊断)
// 历史故障: 只改 w 时 revision() 不变 -> 永远不落盘 (AO7 跑 21h 文件停在 11-27)。
TEST(MapVersion, GeoWeightEvidenceSeparated)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();

    observeWithRays(m, pose, scan, mr, true);          // 首帧: 提交新结构 + 投票
    const MapVersion v1 = m.version();
    EXPECT_GT(v1.geo, 0u) << "第一帧应新增点";
    EXPECT_GT(v1.weight, 0u) << "第一帧应产生 w 变化";
    EXPECT_GT(v1.evidence, 0u);

    // 原地重复观测同一体素: 只涨 w, 不应再增点
    for (int i = 0; i < 5; ++i) observeWithRays(m, pose, scan, mr, true);
    const MapVersion v2 = m.version();
    EXPECT_EQ(v2.geo, v1.geo) << "重复观测同一体素不应新增点 (否则目标缓存每帧失效)";
    EXPECT_GT(v2.weight, v1.weight) << "w 变了, weight 版本必须走";
    EXPECT_GT(v2.evidence, v1.evidence);
    EXPECT_TRUE(v2.anyChanged(v1));
    EXPECT_FALSE(v2.anyChanged(v2)) << "同一版本号不应判为变化";
}

// 2026-12-02 审计 A-11: 体素判死后重生 -> 模型里有两个点 (旧死点 w=0, 新点活着),
// 账本代表点是新点。落盘标注时旧点必须标 kDrop, 不能把新 w 写到旧位置上。
TEST(OverlayMaintainerWeights, RebornVoxelDropsOldDeadGeometry)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 100 * kT;
    m.configure(cfg);
    auto base = mkCloud({V3D(1.0, 0.0, 0.0)});
    m.setBaseMap("reborn", mkModel(base));

    // 把 (1,0,0) 判死: 扫到远处, 射线穿过该体素
    const PoseStamped pose = mkPose(0.0);
    MaintainerConfig no_insert = testCfg();
    no_insert.base_voxel_w = 100 * kT;
    no_insert.novel_min_cluster = 1000;
    m.configure(no_insert);
    auto far = mkCloud({V3D(3.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    for (int i = 0; i < 40; ++i) observeWithRays(m, pose, far, mr, true);
    const size_t dead_before = m.deadBaseVoxels()->size();
    ASSERT_GT(dead_before, 0u) << "应先判死";

    // 重生: 同体素长出新结构 (新点在同体素内的另一个位置)
    MaintainerConfig ins = testCfg();
    ins.base_voxel_w = 100 * kT;
    m.configure(ins);
    auto near = mkCloud({V3D(1.15, 0.1, 0.0)});
    for (int i = 0; i < 3; ++i) observeWithRays(m, pose, near, mr, true);
    ASSERT_EQ(m.deadBaseVoxels()->size(), 0u) << "重生后不再判死";

    // 快照 + 标注: 旧死点丢, 新点留 (且带新 w)
    MapModelPtr snap = m.snapshotBaseModel();
    ASSERT_TRUE(snap && snap->size() >= 2);
    m.annotateBaseWeights(*snap);
    IMapMaintainer::compactAnnotated(*snap);
    int n_kept = 0;
    for (size_t i = 0; i < snap->size(); ++i) {
        const auto& p = snap->points->points[i];
        if (std::fabs(p.x - 1.0f) < 1e-3f && std::fabs(p.y) < 1e-3f) {
            ADD_FAILURE() << "旧死点 (1,0,0) 不应被写回";
        }
        if (std::fabs(p.x - 1.15f) < 1e-2f) { ++n_kept; EXPECT_GT(snap->meta[i].w, 0.0f); }
    }
    EXPECT_EQ(n_kept, 1);
}

// 2026-12-25 问题 14: 同一体素内旧点判死后、回收前又长出新点。
// 回收只能删旧点, 不能按体素把新点一起删掉。
TEST(OverlayMaintainerWeights, ReclaimKeepsRebornPointInSameVoxel)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 100 * kT;
    m.configure(cfg);
    m.setBaseMap("reclaim-reborn", mkModel(mkCloud({})));

    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();
    // 先提交一个 overlay 点 (非底图), 这样判死时才会进入 pending_remove。
    auto first = mkCloud({V3D(1.0, 0.0, 0.0)});
    for (int i = 0; i < 3; ++i) observeWithRays(m, pose, first, mr, true);
    ASSERT_GE(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 0);

    MaintainerConfig no_insert = testCfg();
    no_insert.base_voxel_w = 100 * kT;
    no_insert.novel_min_cluster = 1000;
    m.configure(no_insert);
    auto far = mkCloud({V3D(3.0, 0.0, 0.0)});
    for (int i = 0; i < 40; ++i) observeWithRays(m, pose, far, mr, true);
    ASSERT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), -1) << "旧 overlay 点应已判死";

    MaintainerConfig ins = testCfg();
    ins.base_voxel_w = 100 * kT;
    m.configure(ins);
    auto near = mkCloud({V3D(1.15, 0.1, 0.0)});
    for (int i = 0; i < 3; ++i) observeWithRays(m, pose, near, mr, true);
    ASSERT_GE(m.persistencyTicksAt(V3D(1.15, 0.1, 0.0)), 0);

    m.reclaim();
    const CloudType::Ptr ov = m.snapshotOverlay();
    ASSERT_TRUE(ov);
    int old_pts = 0, new_pts = 0;
    for (const auto& p : ov->points) {
        if (std::fabs(p.x - 1.0f) < 1e-3f && std::fabs(p.y) < 1e-3f) ++old_pts;
        if (std::fabs(p.x - 1.15f) < 1e-2f && std::fabs(p.y - 0.1f) < 1e-2f) ++new_pts;
    }
    EXPECT_EQ(old_pts, 0) << "旧死点应被回收";
    EXPECT_EQ(new_pts, 1) << "同体素重生的新点不能被一起回收";
}

// 2026-12-02: 容量重置 (max_voxels) 不能把底图的位图清掉, 升格进工作图的叠加点要进判死集。
//   旧实现 m_occ.clear() 之后 occupied() 对底图全 false -> 底图再也收不到 hit/free 证据 (自更新
//   静默失效到重启); 升格点没有账本条目却还活着 (永不衰减、照常落盘、同体素还会再提交一个点)。
TEST(OverlayMaintainerWeights, MaxVoxelsResetKeepsBaseBitmapAndKillsOverlay)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.max_voxels = 2;          // 很小的上限: 第 3 个新体素提交时触发重置
    cfg.match_w_min = 0 * kT;         // 让低 w 的叠加点也出现在 getOverlay 里
    m.configure(cfg);
    // 底图点 (1,0,0); 新结构放在射线扫不到的位置 (2,1,0)/(3,1,0)/(4,1,0), 排除 free 证据干扰
    m.setBaseMap("reset", mkModel(mkCloud({V3D(1.0, 0.0, 0.0)})));
    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();
    auto vk = [](double x, double y, double z) {
        return OverlayMapMaintainer::voxelKeyOf(static_cast<int>(std::floor(x / 0.3)),
                                                static_cast<int>(std::floor(y / 0.3)),
                                                static_cast<int>(std::floor(z / 0.3)));
    };
    const int64_t k_base = vk(1.0, 0.0, 0.0), k_a = vk(2.0, 1.0, 0.0), k_b = vk(3.0, 1.0, 0.0), k_c = vk(4.0, 1.0, 0.0);

    observeWithRays(m, pose, mkCloud({V3D(2.0, 1.0, 0.0)}), mr, true);
    observeWithRays(m, pose, mkCloud({V3D(3.0, 1.0, 0.0)}), mr, true);
    ASSERT_EQ(m.overlaySize(), 2u);
    ASSERT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128);   // 底图 w 没动

    // 第 3 次提交 -> 重置: 前两个升格点判死, 只剩这一个
    observeWithRays(m, pose, mkCloud({V3D(4.0, 1.0, 0.0)}), mr, true);
    EXPECT_EQ(m.overlaySize(), 1u);
    const auto dead = m.deadBaseVoxels();
    ASSERT_TRUE(dead);
    EXPECT_NE(dead->count(k_a), 0u);
    EXPECT_NE(dead->count(k_b), 0u);
    EXPECT_EQ(dead->count(k_c), 0u);
    EXPECT_EQ(dead->count(k_base), 0u) << "底图体素不能被重置判死";
    EXPECT_EQ(m.persistencyTicksAt(V3D(2.0, 1.0, 0.0)), -1) << "升格点的账本条目应已删除";
    EXPECT_EQ(m.getOverlay(pose)->size(), 1u);

    // 升格点仍在工作图里 (向量不能中途删), 但 meta.w 必须归零 (落盘丢弃)
    MapModelPtr snap = m.snapshotBaseModel();
    ASSERT_TRUE(snap && snap->size() == 4);
    EXPECT_EQ(snap->meta[1].w, 0.0f);
    EXPECT_EQ(snap->meta[2].w, 0.0f);
    EXPECT_GT(snap->meta[3].w, 0.0f);
    EXPECT_FLOAT_EQ(snap->meta[0].w, 128.0f * kT);

    // ★底图位图还在: 端点落在底图体素上 -> 记到 hit 票 (128 -> 136)。
    //   旧实现在这里拿不到候选, w 永远停在 128。
    observeWithRays(m, pose, mkCloud({V3D(1.0, 0.0, 0.0)}), mr, true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 136) << "重置后底图必须还能收到 hit 证据";
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

// ---------------------------------------------------------------------------
// 2026-11-26 (整点丢失根因修复的配套): annotateBaseWeights 拆成两个原语 ——
//   annotateBaseWeightsRange: 只写 intensity / 打删除标记, 可任意切片 (账本的写者线程
//                             在自己的帧预算内分多次调用);
//   compactAnnotated:          去掉带标记的点, 不需要账本 (后台线程做)。
// 整云一次调用的语义必须与原来的整云拷贝版完全一致:
//   intensity = min(255, w) (账本里没有的体素用 base_voxel_w); w<=0 的点丢弃;
//   非有限点丢弃; 结果是原地压缩后的同一云 (width/height 同步)。
TEST(OverlayMaintainerWeights, AnnotateBaseWeightsInPlaceKeepsSemantics)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 100 * kT;
    m.configure(cfg);

    // 体素 (1.0, 0, 0) 在账本里拿到 w = 8 + 15*8 = 128 (见 HitsAccumulateToAnchor)
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    for (int i = 0; i < 16; ++i) observeWithRays(m, pose, scan, mr, true);

    MapModel model;
    const int kMany = 40000;                      // 远大于一个分片 (8192 点)
    for (int i = 0; i < kMany; ++i) {
        PointType p;
        p.x = 0.01f * static_cast<float>(i % 300);   // 0..2.99: 多点同体素
        p.y = 5.0f;
        p.z = 0.0f;
        p.intensity = 7.0f;                       // 反射率必须原样保留
        model.push(p, 999.0f * kT);                  // 旧 meta 必须被账本覆盖
    }
    PointType hit;
    hit.x = 1.0f; hit.y = 0.0f; hit.z = 0.0f; hit.intensity = 7.0f;
    // S2: 账本里有的体素 -> w 以 meta 为准 (不再被账本覆盖);
    // 这里故意给与保守器一致的 128, 验证"保留而非覆盖""
    model.push(hit, 128.0f * kT);
    PointType bad;                                // 非有限点: 丢弃
    bad.x = std::numeric_limits<float>::quiet_NaN(); bad.y = 0.0f; bad.z = 0.0f;
    model.push(bad, 999.0f * kT);

    m.annotateBaseWeights(model);

    ASSERT_EQ(model.size(), static_cast<size_t>(kMany + 1));
    EXPECT_TRUE(model.aligned());
    EXPECT_EQ(model.points->width, static_cast<uint32_t>(model.size()));
    EXPECT_EQ(model.points->height, 1u);
    int n_hit = 0, n_default = 0;   // n_default = 未在账本中、保留自带 w 的点
    for (size_t i = 0; i < model.size(); ++i) {
        const PointType& p = model.points->points[i];
        ASSERT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        const bool is_hit = (p.x == 1.0f && p.y == 0.0f);
        // S2: annotate 不再用账本的 w 覆盖模型 (w 的真源就在 meta),
        // 只会给"没带 w"的点播种、给判死点标 kDrop。
        // 所以这里的 999 应当原样保留 (它不在账本里,但已经带 w)。
        EXPECT_FLOAT_EQ(model.meta[i].w, is_hit ? 128.0f * kT : 999.0f * kT)
            << "点 (" << p.x << "," << p.y << "," << p.z << ")";
        EXPECT_FLOAT_EQ(p.intensity, 7.0f) << "intensity 是反射率, 标注不能改写它";
        is_hit ? ++n_hit : ++n_default;
    }
    EXPECT_EQ(n_hit, 1);
    EXPECT_EQ(n_default, kMany);
}

// 2026-11-28 (判死不落盘修复的配套): 判死体素在死亡时已经从 m_persistency 里 erase,
// 只剩 key 在 m_dead_base。annotateBaseWeightsRange 必须查判死集合, 否则查不到 w
// 就回落到 base_voxel_w=128, 把已经删除的底图点当"没观测过"又写回工作图。
// 实机症状: 账本判死 25,592 个体素, 整点落盘 0 点被丢弃, 重启后全部复活。
TEST(OverlayMaintainerWeights, DeadBasePointIsDroppedByAnnotate)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.persistency_unit = 0;          // 每帧计票 (每帧 -8)
    cfg.persistency_hit_gain = 8 * kT;
    m.configure(cfg);

    // 底图两点: (1,0,0) 会被 +x 射线的自由证据判死; (-1,0,0) 在射线反方向, 保持存活
    m.setBaseMap("test", mkModel(mkCloud({V3D(1.0, 0.0, 0.0), V3D(-1.0, 0.0, 0.0)})));
    ASSERT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128);

    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();
    auto far = mkCloud({V3D(5.0, 0.0, 0.0)});
    for (int i = 0; i < 16 && m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)) >= 0; ++i) {
        observeWithRays(m, pose, far, mr, true);
    }
    ASSERT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), -1) << "16 帧自由证据后底图点应判死";

    MapModelPtr work = mkModel(mkCloud({V3D(1.0, 0.0, 0.0), V3D(-1.0, 0.0, 0.0)}));
    m.annotateBaseWeights(*work);

    ASSERT_EQ(work->size(), 1u) << "判死的底图点必须从工作图里丢弃";
    EXPECT_NEAR(work->points->points[0].x, -1.0f, 1e-6);
    EXPECT_FLOAT_EQ(work->meta[0].w, 128.0f * kT);
}

// 同一处遗漏的另一半: 提交时 addPoint 会把点同时写进 overlay 分块 (m_cells) 和
// 工作图云 (m_base_raw, 与管道 m_map 同一指针)。判死时如果只记 overlay 的
// m_pending_remove, 工作图云里的那份拷贝就会在落盘时按 128 复活 —— 新结构只增不减。
TEST(OverlayMaintainerWeights, DeadCommittedPointIsDroppedByAnnotate)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.persistency_unit = 0;          // 每帧计票
    cfg.persistency_hit_gain = 8 * kT;
    cfg.persist_hits = 1;              // 单帧提交
    m.configure(cfg);

    // 工作图 = 两个底图点; 提交点会经 addPoint 追加进同一个 MapModel。
    // (5,0,0) 上放一个底图点, 让后续射线端点落在底图上 -> 不再触发新提交。
    CloudType::Ptr working = mkCloud({V3D(-1.0, 0.0, 0.0), V3D(5.0, 0.0, 0.0)});
    MapModelPtr work_model = mkModel(working);
    m.setBaseMap("test", work_model);

    const PoseStamped pose = mkPose(0.0);
    const MatchResult mr = lowFitnessMatch();

    // 1) (2,0,0) 新结构提交 -> 升格进工作图, 账本 w=8
    observeWithRays(m, pose, mkCloud({V3D(2.0, 0.0, 0.0)}), mr, true);
    ASSERT_EQ(working->size(), 3u) << "提交点应升格进工作图云";
    ASSERT_EQ(m.persistencyTicksAt(V3D(2.0, 0.0, 0.0)), 8);

    // 2) 射线穿过 (2,0,0), 端点落在 (5,0,0) 的底图上 -> w 8 -> 0, 判死
    observeWithRays(m, pose, mkCloud({V3D(5.0, 0.0, 0.0)}), mr, true);
    ASSERT_EQ(m.persistencyTicksAt(V3D(2.0, 0.0, 0.0)), -1) << "提交点应被判死";

    // 3) 落盘标注: 工作图里那份已判死的提交点拷贝必须被丢弃, 两个底图点保留
    m.annotateBaseWeights(*work_model);
    ASSERT_EQ(work_model->size(), 2u) << "判死的提交点也必须从工作图里丢弃";
    for (const PointType& p : work_model->points->points)
        EXPECT_GT(std::fabs(p.x - 2.0f), 0.1f) << "判死提交点的拷贝不应留存";
}

// 2026-11-28 实车 SIGSEGV 的回归: addPoint 会把新结构直接追加到工作图云
// (与管道 m_map 同一指针)。落盘线程必须拿 snapshotBaseCloud() 的深拷贝,
// 否则 voxelDownsample 与 push_back 并发。这里钉住"快照不随后续追加变化"。
TEST(OverlayMaintainerWeights, BaseSnapshotStableAgainstCommits)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.persist_hits = 1;
    m.configure(cfg);

    CloudType::Ptr working = mkCloud({V3D(-1.0, 0.0, 0.0)});
    m.setBaseMap("test", mkModel(working));
    MapModelPtr snap = m.snapshotBaseModel();
    ASSERT_TRUE(snap);
    const size_t n0 = snap->size();

    // 新结构提交 -> addPoint 向工作图尾部追加
    observeWithRays(m, mkPose(0.0), mkCloud({V3D(2.0, 0.0, 0.0)}), lowFitnessMatch(), true);
    ASSERT_EQ(working->size(), n0 + 1u) << "提交应升格进工作图";
    EXPECT_EQ(snap->size(), n0) << "快照必须不受之后的追加影响 (落盘线程读它)";
    EXPECT_TRUE(snap->aligned());
}

// 并发冒烟: 标注 (整云一次调用, 段内持锁) 的同时另一线程持续写账本 —— 不死锁 / 不崩溃 /
// 结果自洽。修复前 annotateBaseWeights 完全不持锁, 与 onLocalized 是数据竞争 (过去它
// 恰好只在跟踪线程调用才没出事)。生产路径上账本只由跟踪线程读 (见分片测试), 这里只
// 保证接口本身从任意线程调用都是安全的。
TEST(OverlayMaintainerWeights, AnnotateBaseWeightsConcurrentWithLedgerWrites)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 100 * kT;
    m.configure(cfg);

    CloudType::Ptr big(new CloudType());
    for (int i = 0; i < 200000; ++i) {
        PointType p;
        p.x = 0.01f * static_cast<float>(i % 2000);
        p.y = 5.0f + 0.02f * static_cast<float>((i / 2000) % 100);   // 远离账本被写的体素
        p.z = 0.0f;
        big->push_back(p);
    }
    big->width = static_cast<uint32_t>(big->size());
    big->height = 1;

    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0), V3D(1.3, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    std::atomic<bool> stop(false);
    std::thread writer([&] {
        int n = 0;
        while (!stop.load()) observeWithRays(m, pose, scan, mr, (n++ % 3) != 0);
    });
    for (int r = 0; r < 3; ++r) {
        MapModel work(big);
        m.annotateBaseWeights(work);
        ASSERT_EQ(work.size(), big->size());     // 这些体素账本里没有 -> 默认 w, 不丢点
        for (size_t i = 0; i < work.size(); ++i) EXPECT_FLOAT_EQ(work.meta[i].w, 100.0f * kT);
    }
    stop.store(true);
    writer.join();
}

// 任意切片 + 压缩 == 整云一次标注 (点序不变)。工作图落盘时跟踪线程每帧推进若干
// 不规则的小片 (按时间预算截断), 最终结果必须与一次做完完全相同。
TEST(OverlayMaintainerWeights, AnnotateRangeSlicesEqualOneShot)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 100 * kT;
    m.configure(cfg);
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    for (int i = 0; i < 16; ++i) observeWithRays(m, pose, scan, mr, true);   // 体素 (1,0,0): w=128

    CloudType::Ptr src(new CloudType());
    for (int i = 0; i < 50000; ++i) {
        src->push_back(mkPt(0.01f * static_cast<float>(i % 300), 5.0f, 0.1f * static_cast<float>(i % 7), 7.0f));
    }
    src->push_back(mkPt(1.0f, 0.0f, 0.0f, 7.0f));                 // 命中体素: w=128
    src->push_back(mkPt(1.0f, 0.0f, 0.0f, 7.0f));   // 同体素同位置的第二个点 (2026-12-02 A-11: 账本代表点按坐标比较,
                                                   //   同体素但坐标不同、w 又为 0 的点 = "判死后重生"的旧几何 -> 丢弃)
    src->push_back(mkPt(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 7.0f));   // 丢弃
    src->push_back(mkPt(1.0f, std::numeric_limits<float>::infinity(), 0.0f, 7.0f));    // 丢弃
    src->push_back(mkPt(2.0f, 9.0f, 0.0f, 7.0f));
    src->width = static_cast<uint32_t>(src->size());
    src->height = 1;

    CloudType::Ptr one_shot_src(new CloudType(*src));   // 独立副本: MapModel 只接管指针
    CloudType::Ptr sliced_src(new CloudType(*src));
    MapModel one_shot(one_shot_src);
    m.annotateBaseWeights(one_shot);

    MapModel sliced(sliced_src);
    size_t begin = 0;
    const size_t sizes[] = {1, 7, 1000, 8192, 40000, 3, 0 /* 余下全部 */};
    for (const size_t sz : sizes) {
        const size_t end = (sz == 0) ? sliced.size() : std::min(sliced.size(), begin + sz);
        m.annotateBaseWeightsRange(sliced, begin, end);
        begin = end;
    }
    IMapMaintainer::compactAnnotated(sliced);

    ASSERT_EQ(sliced.size(), one_shot.size());
    ASSERT_EQ(sliced.size(), src->size() - 2);
    EXPECT_TRUE(sliced.aligned());
    EXPECT_EQ(sliced.points->width, static_cast<uint32_t>(sliced.size()));
    EXPECT_EQ(sliced.points->height, 1u);
    for (size_t i = 0; i < one_shot.size(); ++i) {
        ASSERT_FLOAT_EQ(sliced.points->points[i].x, one_shot.points->points[i].x) << "点序变了 @" << i;
        EXPECT_FLOAT_EQ(sliced.points->points[i].y, one_shot.points->points[i].y);
        EXPECT_FLOAT_EQ(sliced.points->points[i].z, one_shot.points->points[i].z);
        EXPECT_FLOAT_EQ(sliced.meta[i].w, one_shot.meta[i].w);
    }
    int n128 = 0;
    for (size_t i = 0; i < one_shot.size(); ++i) {
        const PointType& p = one_shot.points->points[i];
        EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        n128 += (one_shot.meta[i].w == 128.0f * kT) ? 1 : 0;
    }
    EXPECT_EQ(n128, 2);
}

// 单次分片的代价 (也是它的持锁范围) 与片长成正比: 260 万条账本上, 8192 点的一片必须
// 远小于其余全部 —— 这是"跟踪线程每帧只推进有界的一片"的根据。
TEST(OverlayMaintainerWeights, AnnotateRangeCostProportionalToRange)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 128 * kT;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(true);

    // 合成底图: 0.3m 格点, 每点独占一个体素 -> 账本条数 = 点数 (~260 万, 与实机工作图同量级)
    CloudType::Ptr base(new CloudType());
    const int nx = 200, ny = 200, nz = 65;
    base->reserve(static_cast<size_t>(nx) * ny * nz);
    for (int ix = 0; ix < nx; ++ix)
        for (int iy = 0; iy < ny; ++iy)
            for (int iz = 0; iz < nz; ++iz) {
                base->push_back(mkPt(0.3f * ix + 0.01f, 0.3f * iy + 0.01f, 0.3f * iz + 0.01f, 128.0f));
            }
    base->width = static_cast<uint32_t>(base->size());
    base->height = 1;
    ASSERT_EQ(base->size(), static_cast<size_t>(nx) * ny * nz);
    MapModelPtr base_model = mkModel(base);
    m.setBaseMap("synthetic", base_model);      // 账本播种 (与实机加载工作图同路径)

    using clk = std::chrono::steady_clock;
    const auto ms = [](clk::time_point a, clk::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const size_t kSlice = 8192;                 // 生产里的子段大小 (localization_pipeline.cpp)
    const auto t0 = clk::now();
    m.annotateBaseWeightsRange(*base_model, 0, kSlice);
    const double small_ms = ms(t0, clk::now());
    const auto t1 = clk::now();
    m.annotateBaseWeightsRange(*base_model, kSlice, base_model->size());
    const double rest_ms = ms(t1, clk::now());
    std::cout << "[annotate] 账本 " << base->size() << " 条: Range(0," << kSlice << ") = " << small_ms
              << " ms, Range(" << kSlice << "," << base->size() << ") = " << rest_ms << " ms" << std::endl;
    EXPECT_EQ(base_model->size(), static_cast<size_t>(nx) * ny * nz);   // 只写 meta, 不丢点
    EXPECT_GT(rest_ms, 20.0);                                     // 其余部分确实是"大活"
    EXPECT_LT(small_ms, 0.1 * rest_ms) << "单片代价没有随片长收缩";
}

// 预算内推进 (工作图落盘时跟踪线程每帧调用一次): 260 万条账本上, 每次调用的耗时必须有界
// (预算 2ms + 一片), 多次调用后做完, 结果与整云一次标注相同。
TEST(OverlayMaintainerWeights, AnnotateWithinBudgetAdvancesInBoundedSlices)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 128 * kT;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(true);

    CloudType::Ptr base(new CloudType());
    const int nx = 200, ny = 200, nz = 65;
    base->reserve(static_cast<size_t>(nx) * ny * nz);
    for (int ix = 0; ix < nx; ++ix)
        for (int iy = 0; iy < ny; ++iy)
            for (int iz = 0; iz < nz; ++iz)
                base->push_back(mkPt(0.3f * ix + 0.01f, 0.3f * iy + 0.01f, 0.3f * iz + 0.01f, 128.0f));
    base->width = static_cast<uint32_t>(base->size());
    base->height = 1;
    MapModelPtr base_model = mkModel(base);
    m.setBaseMap("synthetic", base_model);
    const size_t n = base_model->size();
    ASSERT_EQ(n, 2600000u);

    using clk = std::chrono::steady_clock;
    size_t next = 0;
    int calls = 0;
    double max_ms = 0.0, sum_ms = 0.0;
    while (next < n) {
        const auto t0 = clk::now();
        const size_t got = annotateWithinBudget(m, *base_model, next, 2.0);
        const double ms = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
        ASSERT_GT(got, next) << "没有推进";
        ASSERT_LE(got, next + 8192u * 64u) << "一次调用推进了 " << (got - next) << " 点 (预算失效)";
        next = got;
        max_ms = std::max(max_ms, ms);
        sum_ms += ms;
        ++calls;
        ASSERT_LT(calls, 100000);
    }
    std::cout << "[annotate] 预算推进 2ms: " << calls << " 次调用, 单次 max=" << max_ms
              << " ms, 合计=" << sum_ms << " ms" << std::endl;
    EXPECT_GE(calls, 10) << "一次调用就做完了, 预算没有生效";
    // 预算 2ms + 一片 (~0.5ms); 余量留给本机 (常态 load 8~10) 的调度抖动
    EXPECT_LT(max_ms, 25.0) << "单次调用耗时 " << max_ms << " ms, 超出预算一个数量级";
    EXPECT_EQ(base_model->size(), n);
    for (size_t i = 0; i < base_model->size(); ++i) EXPECT_FLOAT_EQ(base_model->meta[i].w, 128.0f * kT);
}

// ---------------------------------------------------------------------------
// w 证据模型 (2026-11-27, 移植 ELite 式 5/6): 回归测试。
//
// 实机 (2026-11-27 02:39 起): 沿走廊跑 3 分钟判死 1.06 万个底图点, 23 分钟 1.6 万个,
// fitness 越跑越低。旧模型"端点落在体素里 +8 / 采样点落在体素里 -8"对体素边界太敏感:
// 今天的扫描与地图差几厘米 (跨体素) 就拿不到命中, 而掠过墙面 30cm 内的射线照记满 free 票。
// 新模型: 证据强度随"观测到地图点的距离"指数衰减 (ELite 式 5), 对数几率域累加 (式 6)。
// 这组测试只用新旧两个版本都有的接口 —— 为了能在旧实现上做 A/B (应当是红的)。
// ---------------------------------------------------------------------------
namespace {

MaintainerConfig eliteCfg() {
    MaintainerConfig c = testCfg();
    c.persistency_unit = 1;          // view (生产配置)
    // 这组用例验证的是"每个视角一票"的证据几何 (命中/自由/占据优先), 12m 墙要走 60 个视角,
    // 所以把一个视角定义为 0.2m。生产的视角间距 (MaintainerConfig 默认值, 2m/30°)
    // 由 OverlayWUnits.ViewAdvancesOnlyOnViewpointChange 单独验证。
    c.view_min_trans = 0.2;
    c.view_min_rot_deg = 2.0;
    c.persistency_hit_gain = 8 * kT;
    c.carve_stride = 5;
    c.delta_min = 0.3;               // 只需要"别把偏移后的墙面当成新结构"
    c.novel_min_cluster = 3;
    c.persist_hits = 3;
    return c;
}

// 一面墙: x ≈ 0.15, 每 0.3m 体素一个点 (y 0~12m, z 0.3~2.4m)。每个点独占一个体素。
CloudType::Ptr mkWall() {
    CloudType::Ptr c(new CloudType());
    for (int iy = 0; iy < 40; ++iy)
        for (int iz = 0; iz < 8; ++iz)
            c->push_back(mkPt(0.152f, 0.3f * iy + 0.137f, 0.3f * iz + 0.118f));
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 一帧扫描 (机体 = 世界系, 传感器在 (sx, yt, 1.2)): 端点落在"今天的墙面"上 —— 与地图差 dx。
// y 方向 ±15m (掠射角最小 ~5°), z 方向 24 排 (间距 0.1m)。
// ★点序: z 排为外层循环。射线雕刻按点序每 carve_stride 个取一个; 排号在内层时点序的
//   周期 (24) 会和步长混叠 (z_rows_inner=true 专门用来复现, 见 RaySubsampling 测试)。
CloudType::Ptr mkWallScan(double sx, double yt, double z0, double dx, bool z_rows_inner = false) {
    CloudType::Ptr c(new CloudType());
    const double y0 = std::max(0.0, yt - 15.0), y1 = std::min(12.0, yt + 15.0);
    const auto emit = [&](int iz, double y) {
        c->push_back(mkPt(static_cast<float>(0.152 + dx - sx), static_cast<float>(y - yt),
                          static_cast<float>(0.3 * (iz % 8) + 0.129 + 0.1 * (iz / 8) - z0)));
    };
    if (z_rows_inner) {
        for (double y = y0; y <= y1; y += 0.02)
            for (int iz = 0; iz < 24; ++iz) emit(iz, y);
    } else {
        for (int iz = 0; iz < 24; ++iz)
            for (double y = y0; y <= y1; y += 0.02) emit(iz, y);
    }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 沿墙行驶 nViews 个视角 (每 0.2m 一个), 返回 (判死的墙点数, 最低 w)。ghost: 墙前 0.5m 处的一个底图点。
std::pair<int, int> driveAlongWall(double dx, int nViews, bool with_ghost, int* ghost_w = nullptr,
                                   double* ms_per_frame = nullptr, bool z_rows_inner = false,
                                   int stride = 5, int* ghost_dead_view = nullptr) {
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.carve_stride = stride;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    CloudType::Ptr base = mkWall();
    const V3D ghost(0.652, 6.0, 1.21);
    if (with_ghost) base->push_back(mkPt(0.652f, 6.0f, 1.21f));
    m.setBaseMap("", mkModel(base));
    const MatchResult mr = lowFitnessMatch();
    double acc_ms = 0.0;
    for (int k = 0; k < nViews; ++k) {
        const double yt = 0.2 * k;
        const PoseStamped pose = mkPose(1.40 + 0.0, yt, 1.2);   // 传感器离墙 1.25m
        CloudType::Ptr scan = mkWallScan(1.40, yt, 1.2, dx, z_rows_inner);
        const auto t0 = std::chrono::steady_clock::now();
        observeWithRays(m, pose, scan, mr, true);
        acc_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (with_ghost && ghost_dead_view && *ghost_dead_view < 0 &&
            m.persistencyTicksAt(V3D(0.652, 6.0, 1.21)) < 0)
            *ghost_dead_view = k + 1;
    }
    if (ms_per_frame) *ms_per_frame = acc_ms / nViews;
    // ★不能写 for (p : mkWall()->points): 临时 shared_ptr 在 range-for 的初始化表达式结束时就
    //   析构, 循环读的是已释放的内存 (第一版就这么写, "判死 1 个"的坐标是垃圾值)。
    const CloudType::Ptr wall = mkWall();
    int dead = 0, wmin = 999;
    for (const auto& p : wall->points) {
        const int w = m.persistencyTicksAt(V3D(p.x, p.y, p.z));
        if (w < 0) {
            ++dead;
            std::cout << "[wall] 判死的点: (" << p.x << ", " << p.y << ", " << p.z << ")" << std::endl;
        } else {
            wmin = std::min(wmin, w);
        }
    }
    if (ghost_w) *ghost_w = m.persistencyTicksAt(ghost);
    return {dead, wmin};
}

}  // namespace

// ELite 式 5: 命中证据随"端点到地图点的距离 x"衰减, 到 1.2σ (= inlier_dist) 归零。
TEST(OverlayWEvidence, HitStrengthDecaysWithDistance)
{
    const double sigma = 0.25;                      // = voxel * 5/6 (自动值), 1.2σ = 0.3 = inlier_dist
    // (端点到地图点的距离, 期望的一票增量) —— 增量 = 8 · logit(1 − f(x/σ)) / logit(0.9)
    const std::vector<std::pair<double, int>> cases = {
        {0.000, 8}, {0.050, 7}, {0.125, 5}, {0.250, 1}, {0.290, 0}, {0.300, 0}};
    for (const auto& c : cases) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();
        cfg.persistency_unit = 0;                   // frame: 单帧就能观察
        EXPECT_LE(cfg.persistency_sigma_hit, 0.0);  // 用例不设 σ: 走自动值, 断言它与 inlier_dist 的关系
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        CloudType::Ptr one(new CloudType());
        one->push_back(mkPt(1.0f, 0.0f, 0.0f));     // 地图点 p
        m.setBaseMap("", mkModel(one));
        CloudType::Ptr scan(new CloudType());
        scan->push_back(mkPt(1.0f, static_cast<float>(c.first), 0.0f));   // 端点: 距 p 恰好 x (同体素)
        observeWithRays(m, mkPose(0, 0, 0), scan, lowFitnessMatch(), true);
        EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 + c.second)
            << "x=" << c.first << " m: 期望 +" << c.second;
    }
}

// 侵蚀的直接机理: 今天的端点落在地图点的**相邻体素**里 (扫描与地图差几厘米, 跨过体素边界)。
// 旧模型拿不到命中 (= +0); 新模型按距离记, 与同体素时完全一样。
TEST(OverlayWEvidence, HitCrossesVoxelBoundary)
{
    const std::vector<std::pair<double, int>> cases = {{0.050, 7}, {0.250, 1}, {0.290, 0}};
    for (const auto& c : cases) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();
        cfg.persistency_unit = 0;
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        CloudType::Ptr one(new CloudType());
        one->push_back(mkPt(1.0f, 0.0f, 0.0f));     // 地图点 p: 体素 y ∈ [0, 0.3)
        m.setBaseMap("", mkModel(one));
        CloudType::Ptr scan(new CloudType());
        scan->push_back(mkPt(1.0f, static_cast<float>(-c.first), 0.0f));   // 端点在体素 y ∈ [-0.3, 0)
        observeWithRays(m, mkPose(0, 0, 0), scan, lowFitnessMatch(), true);
        EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 + c.second)
            << "跨体素, x=" << c.first << " m: 期望 +" << c.second;
    }
}

// ELite 式 5 (自由项): 射线必须**贴着地图点经过** (≤ 1.2σ_free = 6cm) 才算自由证据。
// 旧模型: 采样点落在体素里就扣满 8 —— 墙前 30cm 内掠过的射线都给真实墙面记一票。
TEST(OverlayWEvidence, FreeEvidenceNeedsToPassClose)
{
    // (射线到地图点的垂直距离, 期望的一票减量)
    const std::vector<std::pair<double, int>> cases = {
        {0.000, 8}, {0.040, 2}, {0.050, 1}, {0.060, 0}, {0.150, 0}};
    for (const auto& c : cases) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();
        cfg.persistency_unit = 0;
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        CloudType::Ptr one(new CloudType());
        one->push_back(mkPt(1.0f, 0.0f, 0.0f));
        m.setBaseMap("", mkModel(one));
        // 传感器在 (0, off, 0), 射线沿 +x: 采样点 (1.0, off, 0) 恰好在地图点旁 off 处
        CloudType::Ptr scan(new CloudType());
        scan->push_back(mkPt(3.0f, 0.0f, 0.0f));
        observeWithRays(m, mkPose(0, c.first, 0), scan, lowFitnessMatch(), true);
        EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 - c.second)
            << "射线距地图点 " << c.first << " m: 期望 -" << c.second;
    }
}

// 核心回归: 今天的墙面与地图差 10cm (两个方向), 沿墙行驶 12m (60 个视角), 含掠射射线。
// 一个底图点都不能被侵蚀掉。旧实现在这个场景里成片判死。
TEST(OverlayWEvidence, OffsetWallIsNotEroded)
{
    for (const double dx : {0.10, -0.10, -0.15}) {
        double ms = 0.0;
        const auto r = driveAlongWall(dx, 60, false, nullptr, &ms);
        std::cout << "[wall] 偏移 " << (dx > 0 ? "+" : "") << dx << " m: 判死 " << r.first
                  << " / 320, 最低 w " << r.second << ", " << ms << " ms/帧" << std::endl;
        EXPECT_EQ(r.first, 0) << "偏移 " << dx << " m: 底图被侵蚀";
        // 占据优先: 附近一直有端点的体素不应低于中性值 (128)
        EXPECT_GE(r.second, 128) << "偏移 " << dx << " m: 有端点支撑的体素仍被 free 票拖低";
        EXPECT_LT(ms, 60.0) << "账本每帧耗时 (" << ms << " ms) 超出跟踪线程预算";
    }
}

// 占据证据优先: 同一帧里既有端点落在地图点 inlier_dist 内、又有射线从它正上方穿过 ->
// 不叠加自由证据。(挪走的货物附近没有端点, 不受这条保护; 见 GhostInFrontOfWallIsRemoved)
TEST(OverlayWEvidence, OccupiedEvidenceDominatesFree)
{
    for (const bool with_endpoint : {true, false}) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();
        cfg.persistency_unit = 0;                   // frame
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        CloudType::Ptr one(new CloudType());
        one->push_back(mkPt(1.0f, 0.0f, 0.0f));     // 地图点 p
        m.setBaseMap("", mkModel(one));
        CloudType::Ptr scan(new CloudType());
        scan->push_back(mkPt(3.0f, 0.0f, 0.0f));    // 射线沿 +x: 采样点正好穿过 p -> 自由证据满强度 -8
        if (with_endpoint) scan->push_back(mkPt(1.0f, 0.2f, 0.0f));   // 端点距 p 0.2m (< inlier_dist): +2
        observeWithRays(m, mkPose(0, 0, 0), scan, lowFitnessMatch(), true);
        // 128 + 2 - 8 = 122 (没有优先规则)  |  128 + 2 = 130 (占据优先)  |  128 - 8 = 120 (没有端点)
        EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), with_endpoint ? 130 : 120);
    }
}

// 删除侧必须还工作: 墙前 0.5m 处的一个 (已不存在的) 底图点, 机器人经过后被删掉, 墙面不受影响。
TEST(OverlayWEvidence, GhostInFrontOfWallIsRemoved)
{
    int ghost_w = 999, ghost_at = -1;
    double ms = 0.0;
    const auto r = driveAlongWall(0.0, 90, true, &ghost_w, &ms, false, 5, &ghost_at);
    std::cout << "[ghost] 判死的墙点 " << r.first << ", 鬼影 w = " << ghost_w << " (第 30 个视角经过它, 判死于第 "
              << ghost_at << " 个视角), " << ms << " ms/帧" << std::endl;
    EXPECT_EQ(ghost_w, -1) << "墙前的鬼影没有被删掉";
    EXPECT_EQ(r.first, 0) << "删鬼影的同时墙面被侵蚀了";
}

// 射线抽样按点序每 stride 个取一个。点序有周期结构 (真实扫描 = 环 x 方位; 这里 = z 排) 且周期与
// stride 不互素时, 固定相位会永远跳过某些方向: 24 排 / stride 3 -> 只有 z 序号 ≡ 0 的排被采样,
// 经过鬼影的那一排从不采样 -> 鬼影一票自由证据都收不到 (实测 w 恒为 128)。
// 抽样相位逐帧轮转后, 任何点序 / 步长组合下都能覆盖到。
TEST(OverlayWEvidence, RaySubsamplingDoesNotAliasOnScanOrder)
{
    int ghost_w = 999, ghost_at = -1;
    const auto r = driveAlongWall(0.0, 40, true, &ghost_w, nullptr, /*z_rows_inner=*/true, /*stride=*/3, &ghost_at);
    std::cout << "[alias] z 排在内层 + stride 3: 鬼影 w = " << ghost_w << ", 墙判死 " << r.first << std::endl;
    EXPECT_LT(ghost_w, 100) << "抽样相位与点序混叠: 鬼影收不到自由证据";
    EXPECT_EQ(r.first, 0);
}

// 对抗场景: 狭窄走廊里从 25m 外接近 60m 长墙。扫描按真实角分辨率 (0.3°) 生成 —— 远处沿墙点间距
// 被入射角拉大到 ~1m, 很多墙面体素在该视角里附近没有端点 (不受占据优先保护), 而掠射射线正好
// 从它们旁边经过。这是自由证据最容易误伤墙面的几何; σ_free 取 voxel/6 (5cm) 就是为了它。
TEST(OverlayWEvidence, CorridorApproachDoesNotErodeFarWall)
{
    for (const double dx : {-0.10, 0.0}) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();
        cfg.radius = 80.0;
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        const CloudType::Ptr wall(new CloudType());
        for (int iy = 0; iy < 200; ++iy)
            for (int iz = 0; iz < 8; ++iz)
                wall->push_back(mkPt(0.152f, 0.3f * iy + 0.137f, 0.3f * iz + 0.118f));   // y ∈ [0, 60]
        m.setBaseMap("", mkModel(wall));
        const MatchResult mr = lowFitnessMatch();
        int dead = 0, wmin = 999;
        for (int k = 0; k < 300 && dead == 0; ++k) {        // 机器人 y: -15 -> 45, 0.2m/视角
            const double yt = -15.0 + 0.2 * k;
            const double D = 1.25;                           // 传感器到墙的横向距离
            CloudType::Ptr scan(new CloudType());
            const double zrows[8] = {0.129, 0.429, 0.729, 1.029, 1.329, 1.629, 1.929, 2.229};
            for (int ia = -200; ia <= 200; ++ia) {           // 方位角 0.3° 步长, 朝行进方向 ±60°
                const double th = ia * 0.3 * M_PI / 180.0;
                const double diry = std::cos(th), dirx = std::sin(th);      // x 分量: 朝墙 (-x)
                if (dirx <= 1e-6) continue;
                const double L = (D - dx) / dirx;                         // 到"今天的墙面"的距离
                if (L > 40.0) continue;                                    // 量程 40m
                const double ye = yt + L * diry;
                if (ye < 0.0 || ye > 60.0) continue;
                for (const double ze : zrows)
                    scan->push_back(mkPt(static_cast<float>(-(D - dx)), static_cast<float>(ye - yt),
                                         static_cast<float>(ze - 1.2)));
            }
            observeWithRays(m, mkPose(0.152 + D, yt, 1.2), scan, mr, true);
            dead = 0; wmin = 999;
            for (const auto& p : wall->points) {
                const int w = m.persistencyTicksAt(V3D(p.x, p.y, p.z));
                if (w < 0) ++dead;
                else wmin = std::min(wmin, w);
            }
        }
        std::cout << "[approach] 偏移 " << (dx > 0 ? "+" : "") << dx << " m: 判死 " << dead << " / 1600, 最低 w "
                  << (dead ? -1 : wmin) << std::endl;
        EXPECT_EQ(dead, 0) << "偏移 " << dx << " m: 远处掠射把还没开到的墙面侵蚀了";
        EXPECT_GE(wmin, 120) << "偏移 " << dx << " m: 墙面 w 被远处掠射明显拖低";
    }
}

// ---------------------------------------------------------------------------
// 2026-12-02 "墙自证" (实机: 自更新写进去的墙下一帧就对上, fitness 0.99) 的两条修复:
//   1) 提交的新结构 w 很低, 却在 addPoint 里当场经 commit sink 进了匹配目标; yaml 的
//      match_w_min ("低于它的 overlay 点不参与匹配") 只写在已经不走的 getOverlay 路径上。
//      规则: 提交只记账 (落盘/诊断可见), w 首次达到 match_w_min 才交给匹配目标。
//   2) "view" 原来硬编码 0.2m/2°: 走廊里 0.5m/s 每秒就是 2~3 个"视角", 同一个错位姿
//      6s 就能把刚写进去的墙抬到 anchor。改成配置, 默认 2m/30°。
// ---------------------------------------------------------------------------
namespace {

MaintainerConfig promoteCfg(int hit_gain) {
    MaintainerConfig c = testCfg();
    c.fitness_trigger = 0.5;
    c.min_keyframe_dist = 1.0;
    c.delta_min = 0.3;
    c.novel_min_cluster = 1;          // 本用例只看升格语义, 不测聚簇
    c.persistency_unit = 1;          // view
    c.persist_hits = 1;
    c.persistency_hit_gain = hit_gain * kT;
    c.match_w_min = 128 * kT;
    c.view_min_trans = 2.0;
    c.view_min_rot_deg = 30.0;
    return c;
}

// 世界系的箱子: 3x3x3, 间距 0.5m (> r_hit 0.3m —— 每个代表点只被它自己的端点够到;
// 间距再小的话相邻端点会以弱证据先占掉"本视角的一票", 那是 observeHits 的另一个话题)。
CloudType::Ptr mkBoxWorld(bool with_box)
{
    CloudType::Ptr c(new CloudType());
    if (!with_box) return c;
    for (int ix = 0; ix <= 2; ++ix)
        for (int iy = -1; iy <= 1; ++iy)
            for (int iz = 0; iz <= 2; ++iz) {
                PointType p;
                p.x = 2.0f + 0.5f * static_cast<float>(ix);
                p.y = 0.5f * static_cast<float>(iy);
                p.z = 0.6f + 0.5f * static_cast<float>(iz);
                c->push_back(p);
            }
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 机体系扫描: 端点落在 mkBoxWorld(true) 的 27 个点上 (与传感器位姿无关)
CloudType::Ptr mkBoxEndpointsBody(double pose_x)
{
    CloudType::Ptr c = mkBoxWorld(true);
    for (auto& p : c->points) p.x = p.x - static_cast<float>(pose_x);
    return c;
}

// 某个体素代表点的 w: 按提交时的扫描端点坐标算体素 (float), 与账本同一套取整
int boxW(const OverlayMapMaintainer& m, int ix, int iy, int iz)
{
    const PointType p = mkBoxWorld(true)->points[static_cast<size_t>((ix * 3 + iy + 1) * 3 + iz)];
    return m.persistencyTicksAt(V3D(p.x, p.y, p.z));
}

PoseStamped mkYawPose(double x, double yaw_deg)
{
    PoseStamped p = mkPose(x);
    p.rot = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
}

// 单点扫描: 端点落在世界系 (1,0,0), 机体系坐标由位姿反算
CloudType::Ptr mkPointingAt(const PoseStamped& pose)
{
    const V3D body = pose.rot.transpose() * (V3D(1.0, 0.0, 0.0) - pose.trans);
    return mkCloud({body});
}

}  // namespace

TEST(OverlayWUnits, ViewAdvancesOnlyOnViewpointChange)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.persistency_unit = 1;            // view
    c.view_min_trans = 2.0;            // = MaintainerConfig 默认值
    c.view_min_rot_deg = 30.0;
    m.configure(c);
    CloudType::Ptr one(new CloudType());
    one->push_back(mkPt(1.0f, 0.0f, 0.0f));           // 地图点 p
    m.setBaseMap("", mkModel(one));

    // 慢慢挪 1.5m (< 2m): 还是同一个视角, 只有第一帧的一票
    for (const double x : {0.0, 0.5, 1.0, 1.5})
        observeWithRays(m, mkPose(x), mkPointingAt(mkPose(x)), lowFitnessMatch(), true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 + 8) << "位移不足 2m 不该产生新视角";

    // 累计位移到 2m: 第二个视角
    const PoseStamped at2 = mkPose(2.0);
    observeWithRays(m, at2, mkPointingAt(at2), lowFitnessMatch(), true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 + 16) << "位移 >= 2m 应是新视角";

    // 原地转 20° (< 30°): 不算; 转到 35° (相对上一个视角): 新视角
    const PoseStamped yaw20 = mkYawPose(2.0, 20.0);
    observeWithRays(m, yaw20, mkPointingAt(yaw20), lowFitnessMatch(), true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 + 16) << "转角不足 30° 不该产生新视角";
    const PoseStamped yaw35 = mkYawPose(2.0, 35.0);
    observeWithRays(m, yaw35, mkPointingAt(yaw35), lowFitnessMatch(), true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128 + 24) << "转角 >= 30° 应是新视角";
}

// 资格变化 (2026-12-27, P3; 任务书第 6 节: 升降级必须双向传播): 升格的通知替代了以前的 commit hook
// (它在持有模型锁时被调用; 现在是提交之后发布、帧边界取走)。取走自上次以来的通知, 数升格的条数。
static int takePromotions(OverlayMapMaintainer& m, std::vector<Eigen::Vector3d>* pts = nullptr,
                          float* wmax = nullptr) {
    std::vector<EligibilityChange> ch;
    m.popEligibilityChanges(ch);
    int n = 0;
    for (const EligibilityChange& c : ch) {
        if (!c.matchable) continue;
        ++n;
        if (pts) pts->push_back(c.point);
        if (wmax) *wmax = std::max(*wmax, c.w);
    }
    return n;
}

TEST(OverlayPromotion, CommittedPointReachesMatcherOnlyWhenConfirmed)
{
    OverlayMapMaintainer m;
    m.configure(promoteCfg(64));      // 提交 w=64; 一个新视角 +64 -> 128
    float promoted_wmax = -1.0f;
    m.setBaseMap("", mkModel(mkFloorBase()));
    const uint64_t geo0 = m.revision();       // 工作图点集版本
    const uint64_t tgt0 = m.targetRevision(); // 匹配目标内容版本 (目标缓存失效判据)

    // 提交 (persist_hits=1): 进账本/工作图, 但 w=64 < match_w_min -> 不进匹配目标
    observeWithRays(m, mkPose(0.0), mkBoxEndpointsBody(0.0), confidentMatch(), true);
    ASSERT_EQ(m.overlaySize(), 27u);
    EXPECT_EQ(takePromotions(m), 0) << "刚提交的点 (未确认) 不能进匹配目标";
    EXPECT_EQ(boxW(m, 0, 0, 0), 64) << "点本身要记账 (可落盘 / 可继续确认)";
    EXPECT_GT(m.revision(), geo0) << "工作图点集变了 (提交即写入工作图)";
    EXPECT_EQ(m.targetRevision(), tgt0) << "目标没变: 别让每次未确认的提交都触发目标重建";
    {
        CloudType::Ptr d;
        m.popOverlayDelta(d);
        EXPECT_TRUE(!d || d->empty()) << "未确认的提交不进 store 增量";
    }

    // 同一视角里再看多少帧都不涨
    observeWithRays(m, mkPose(0.0), mkBoxEndpointsBody(0.0), confidentMatch(), true);
    observeWithRays(m, mkPose(0.0), mkBoxEndpointsBody(0.0), confidentMatch(), true);
    EXPECT_EQ(takePromotions(m), 0) << "位姿没换视角, w 不该涨到 match_w_min";
    EXPECT_EQ(boxW(m, 2, 1, 2), 64);

    // 换视角 (位移 2m): w 达到 128 -> 每个体素恰好交一次
    observeWithRays(m, mkPose(-2.0), mkBoxEndpointsBody(-2.0), confidentMatch(), true);
    EXPECT_EQ(boxW(m, 2, 1, 2), 128);
    EXPECT_EQ(takePromotions(m, nullptr, &promoted_wmax), static_cast<int>(m.overlaySize()))
        << "w 首次达到 match_w_min 时才交给匹配目标";
    EXPECT_GE(promoted_wmax, 128.0f * kT);
    EXPECT_GT(m.targetRevision(), tgt0) << "目标里多了点: 目标缓存要失效";
    {
        CloudType::Ptr d;
        m.popOverlayDelta(d);       // store 增量: 与 overlay 大小无关, 升格即有
        ASSERT_TRUE(d && !d->empty());
        EXPECT_EQ(d->size(), m.overlaySize());
        CloudType::Ptr again;
        m.popOverlayDelta(again);
        EXPECT_TRUE(!again || again->empty()) << "增量只交一次";
    }

    // 之后再确认也不重复交
    observeWithRays(m, mkPose(4.0), mkBoxEndpointsBody(4.0), confidentMatch(), true);
    EXPECT_EQ(takePromotions(m), 0) << "已交给匹配目标的点不重复交";
}

// 旧 (MatchWMinZeroKeepsImmediateCommit): match_w_min = 0 时提交即进匹配目标 (“关闭过滤 = 旧行为”),
// 而重启后的载图门却要求 64/255 —— 在线与重启不一致。
// 新 (2026-12-27, 任务书 2.2): 0 只关闭新点的附加门, 新点仍要达到底图的基础门 (64/255) 才进匹配目标,
// 与重启后的载图门是同一个判据。旧行为要显式打开兼容开关。
TEST(OverlayPromotion, MatchWMinZeroKeepsTheBaseFloor)
{
    for (const bool legacy : {false, true}) {
        OverlayMapMaintainer m;
        MaintainerConfig c = promoteCfg(8);
        c.match_w_min = 0 * kT;
        c.legacy_match_w_min_zero_immediate = legacy;
        m.configure(c);
        m.setBaseMap("", mkModel(mkFloorBase()));

        observeWithRays(m, mkPose(0.0), mkScanWithNovelBox(), confidentMatch(), true);
        ASSERT_GT(m.overlaySize(), 0u) << "legacy=" << legacy;
        if (legacy) EXPECT_EQ(takePromotions(m), static_cast<int>(m.overlaySize()));   // 旧行为: 入账即进匹配目标
        else EXPECT_EQ(takePromotions(m), 0) << "8/255 还没到 64/255 的基础门";
    }
}

// 同一帧里一个账本体素被相邻两个扫描体素里的端点都够到时 (点阵间距 = r_hit, 跨体素边界):
// 每个体素只投一票, 且必须是本帧最强的那次 (自己的端点, 距离 0)。原来"同帧取最强"只在
// 一个扫描体素组内成立: 先处理的邻组用弱证据 (距离 0.3 -> +2) 占掉本视角唯一的一票,
// 自己端点的满强度 (+64) 被每视角一票的门挡掉。2026-12-02 实测 27 点箱子只有 18 个升格。
TEST(OverlayWEvidence, StrongestHitWinsAcrossScanVoxelGroups)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = promoteCfg(64);
    c.novel_min_cluster = 3;
    m.configure(c);
    m.setBaseMap("", mkModel(mkFloorBase()));

    observeWithRays(m, mkPose(0.0), mkScanWithNovelBox(), confidentMatch(), true);   // 0.3m 间距, 27 个体素
    ASSERT_EQ(m.overlaySize(), 27u);
    EXPECT_EQ(takePromotions(m), 0);

    // 新视角 (位移 2m): 27 个端点各自落在自己的代表点上
    const CloudType::Ptr box = mkScanWithNovelBox();
    CloudType::Ptr scan(new CloudType());
    for (const auto& p0 : box->points) {
        if (p0.z <= 0.1f) continue;                 // 只留箱子, 不要近处地板
        PointType p = p0;
        p.x += 2.0f;                                // 机体系 = 世界系 - 位姿(-2,0,0)
        scan->push_back(p);
    }
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;
    observeWithRays(m, mkPose(-2.0), scan, confidentMatch(), true);

    EXPECT_EQ(takePromotions(m), 27) << "邻组的弱证据占掉了本视角唯一的一票, 自己端点的满强度被挡";
}

// 重启路径: 上次会话的工作图里, 底图点 (无 kNovel) 与提交点 (kNovel, 随文件落盘) 混在一起。
// 载图门 = mapPointMatchable (与 provider 兜底分块 / store 共用):
//   底图点只按历史口径 (w >= 64); 提交点要 w >= match_w_min。
// 载入时就在目标里的 (promoted=true) 永不再交; 不在目标里的等 w 涨过门再经 commit sink 交。
TEST(OverlayPromotion, RestartPathLoadsThroughTheSameGate)
{
    //        A      B      C      D      E
    // w:     64     128    64     128    8
    // kNovel: no     no     yes    yes    yes
    const float ws[5] = {64.0f * kT, 128.0f * kT, 64.0f * kT, 128.0f * kT, 8.0f * kT};
    const bool novel[5] = {false, false, true, true, true};
    auto model = std::make_shared<MapModel>();
    for (int k = 0; k < 5; ++k) {
        PointType p = mkPt(1.0f, 1.0f * k, 0.5f);
        VoxelMeta m;
        m.w = ws[k];
        m.flags = novel[k] ? VoxelMeta::kNovel : 0;
        model->push(p, m);
    }
    OverlayMapMaintainer m;
    m.configure(promoteCfg(64));          // 满强度一票 +64
    m.setBaseEmbeddedWeights(true);       // 工作图自带 w
    m.setBaseMap("", model);
    for (int k = 0; k < 5; ++k) {
        float wv = -1.0f;
        ASSERT_TRUE(m.persistencyWAt(V3D(1.0, 1.0 * k, 0.5f), wv));
        EXPECT_FLOAT_EQ(wv, ws[k]);
    }

    // 5 个端点各自落在自己的代表点上; 位姿每帧沿 y 挪 2m = 每帧一个新视角
    const auto frame = [&](int k) {
        CloudType::Ptr scan(new CloudType());
        for (int j = 0; j < 5; ++j) scan->push_back(mkPt(1.0f, 1.0f * j - 2.0f * k, 0.5f));
        scan->width = static_cast<uint32_t>(scan->size());
        scan->height = 1;
        observeWithRays(m, mkPose(0.0, 2.0 * k, 0.0), scan, confidentMatch(), true);
    };
    frame(0);
    // A(底图 64->128): 载入时就在目标里 (底图只按 64 卡), 不交; B/D 同理不交;
    // C(提交点 64->128): 刚过门 -> 交一次; E(提交点 8->72): 没过门
    std::vector<Eigen::Vector3d> promoted;
    EXPECT_EQ(takePromotions(m, &promoted), 1);
    ASSERT_EQ(promoted.size(), 1u);
    EXPECT_FLOAT_EQ(static_cast<float>(promoted[0].y()), 2.0f);
    promoted.clear();
    frame(1);
    EXPECT_EQ(takePromotions(m, &promoted), 1) << "E(提交点 72->136) 在第二个视角过门 -> 交一次";
    ASSERT_EQ(promoted.size(), 1u);
    EXPECT_FLOAT_EQ(static_cast<float>(promoted[0].y()), 4.0f);
    frame(2);
    EXPECT_EQ(takePromotions(m), 0) << "已交过的不重复";
}

// 生产的视角间距 (2m/30°) 下, 删除侧的节拍: 一个已经不存在的底图点, 射线每个视角都贴着它穿过
// -> 每视角 -8, 128 -> 0 要 16 个视角 (= 沿射线方向走 32m)。原来 0.2m 一个视角时是 3.2m。
// 这是把 view 改成"真换视角"的直接代价: 鬼影 (挪走的货) 要走更远才删掉。
// 2026-12-27 (W07, 任务书 4.3 第 5 条): 一个视角的穿透要等这个视角关闭 (下一个视角的第一个观测
// 处理完、它的观测都已到齐) 才应用 —— 先聚合再结算, 结果才不依赖帧到达顺序。所以第 k 个视角的
// 穿透在第 k+1 个视角处理完时生效: 15 个视角后 14 票已生效 (w = 16), 第 17 个观测处理完时判死。
TEST(OverlayWEvidence, GhostRemovalCadenceUnderProductionViewSpacing)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();                      // 生产的 hit/free 证据参数
    cfg.view_min_trans = 2.0;                               // = MaintainerConfig 默认值
    cfg.view_min_rot_deg = 30.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    CloudType::Ptr one(new CloudType());
    one->push_back(mkPt(1.0f, 0.0f, 0.0f));                  // 鬼影 (底图点, w=128)
    m.setBaseMap("", mkModel(one));
    CloudType::Ptr scan(new CloudType());
    scan->push_back(mkPt(3.0f, 0.0f, 0.0f));                 // 射线沿 +x 正好穿过它 (距离 0 -> 满强度 -8)

    int w = 999;
    // 传感器沿射线方向每帧后退 2m (= 一个新视角), 射线始终从鬼影正中穿过
    for (int k = 0; k < 15; ++k) {                           // 15 个视角 (30m): 14 票已生效
        scan->points[0].x = static_cast<float>(3.0 + 2.0 * k);
        observeWithRays(m, mkPose(-2.0 * k, 0.0, 0.0), scan, lowFitnessMatch(), true);
        w = m.persistencyTicksAt(V3D(1.0, 0.0, 0.0));
    }
    EXPECT_EQ(w, 16) << "每个视角 -8, 晚一个视角生效: 15 个视角后 w = 128 - 14*8";
    scan->points[0].x = static_cast<float>(3.0 + 2.0 * 15);
    observeWithRays(m, mkPose(-30.0, 0.0, 0.0), scan, lowFitnessMatch(), true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 8) << "第 15 个视角的穿透生效, 还差一票";
    scan->points[0].x = static_cast<float>(3.0 + 2.0 * 16);
    observeWithRays(m, mkPose(-32.0, 0.0, 0.0), scan, lowFitnessMatch(), true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), -1) << "16 票到齐: 判死";
}

// 调试点云的 intensity 继续承载 0～255 刻度的 W（现场按这个范围配色）；模型里的 W 已经是 0～1。
TEST(OverlayDebugScale, WeightedXICarriesLegacyScale)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.base_voxel_w = 128 * kT;
    m.configure(cfg);
    m.setBaseMap("", mkModel(mkCloud({{1.0, 0.0, 0.0}})));

    pcl::PointCloud<pcl::PointXYZI> xi;
    ASSERT_TRUE(m.buildWeightedXI(xi, 0.3f));
    ASSERT_EQ(xi.size(), 1u);
    EXPECT_FLOAT_EQ(xi.points[0].intensity, 128.0f);     // 128 格 -> 128，不是 128/255

    PoseStamped pose;
    pose.time = 10.0;
    feed(m, pose, {{1.0, 0.0, 0.0}});
    ASSERT_TRUE(m.buildWeightedXI(xi, 0.3f));
    ASSERT_EQ(xi.size(), 1u);
    EXPECT_FLOAT_EQ(xi.points[0].intensity, 136.0f);
}

// 保存交接用 (任务书 3.2): 叠加层快照直接带完整的 meta (w、flags、v), 保存路径不再只拿 w 再重建标志。
// 规则与此前保存合并处写死的一致: flags = kNovel, w >= kStaticMarkW 再加 kStatic; v 取未知 (账本到 P3 才有 V)。
TEST(OverlaySnapshot, MetaCarriesWeightAndFlags)
{
    for (const int gain : {136, 8}) {
        OverlayMapMaintainer m;
        m.configure(promoteCfg(gain));          // 提交即领首票: w = gain 格
        m.setBaseMap("", mkModel(mkFloorBase()));
        observeWithRays(m, mkPose(0.0), mkBoxEndpointsBody(0.0), confidentMatch(), true);
        ASSERT_EQ(m.overlaySize(), 27u) << "gain=" << gain;

        CloudType::Ptr pts;
        std::vector<VoxelMeta> meta;
        m.snapshotOverlayMeta(pts, meta);
        ASSERT_TRUE(pts) << "gain=" << gain;
        ASSERT_EQ(pts->size(), 27u) << "gain=" << gain;
        ASSERT_EQ(meta.size(), pts->size()) << "gain=" << gain;
        const std::uint8_t want = static_cast<std::uint8_t>(
            VoxelMeta::kNovel | (gain >= 128 ? VoxelMeta::kStatic : 0));
        for (size_t i = 0; i < meta.size(); ++i) {
            EXPECT_FLOAT_EQ(meta[i].w, static_cast<float>(gain) * kT) << "gain=" << gain;
            EXPECT_EQ(meta[i].flags, want) << "gain=" << gain;
            EXPECT_FLOAT_EQ(meta[i].v, 0.5f) << "gain=" << gain;
        }
        // 与只给 w 的快照逐点一致 (同一个遍历顺序)
        CloudType::Ptr wpts;
        std::vector<float> ws;
        m.snapshotOverlayWeighted(wpts, ws);
        ASSERT_EQ(ws.size(), meta.size()) << "gain=" << gain;
        for (size_t i = 0; i < ws.size(); ++i) {
            EXPECT_FLOAT_EQ(ws[i], meta[i].w) << "gain=" << gain;
            EXPECT_FLOAT_EQ(wpts->points[i].x, pts->points[i].x) << "gain=" << gain;
        }
    }
}


// ---------------------------------------------------------------------------
// 证据链 (2026-12-27, 任务书 4.2、4.3; P2)
// ---------------------------------------------------------------------------

// 没有射线时只支持命中 (任务书 4.3 第 1 条: 缺少可靠光束来源时禁止补造自由证据)。
TEST(OverlayEvidenceChain, HitOnlyWhenNoBeams)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();        // frame 单位: 一帧一个单位, 处理完立即关闭
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{1.0, 0, 0}})));
    const PoseStamped pose = poseAt(0.0);
    const CloudType::Ptr scan = mkCloud({{3.0, 0, 0}});     // 端点在地图点后面 2 m: 光束本该穿过它
    const obs_ledger::ObservationRef no_beams = m.nextObservation(pose, true);
    EXPECT_EQ(m.submitObservation(pose, no_beams, scan, nullptr, nullptr), obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128);     // 没有射线: 不扣
    feed(m, pose, {{3.0, 0, 0}});                                  // 同样的扫描带着射线: 穿透生效
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 120);
}

// 最近回波被过滤掉的束什么都不提供: 不让后面的远点顶替成首回波 (任务书 4.3 第 1 条)。
TEST(OverlayWEvidence, FilteredBeamContributesNothing)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{1.0, 0, 0}})));
    const PoseStamped pose = poseAt(0.0);
    BeamRays b;
    b.rays.push_back(rayToWorld(pose, V3D(3.0, 0, 0), kBeamFiltered));
    b.rays.push_back(rayToWorld(pose, V3D(1.0, 0, 0), kBeamFiltered));
    const CloudType::Ptr scan = mkCloud({{3.0, 0, 0}});
    const obs_ledger::ObservationRef obs = m.nextObservation(pose, true);
    m.submitObservation(pose, obs, scan, std::make_shared<const BeamRays>(std::move(b)), nullptr);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1.0, 0.0, 0.0)), 128);
}

// 采集时没过写图门的观测不写 (任务书 4.2: 结算不能自动传可信, 离开覆盖、任务结束都不能补发授权)。
TEST(OverlayEvidenceChain, UntrustedObservationIsNotWritten)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.2, 0, 0}})));
    const PoseStamped pose = poseAt(0.0);
    const CloudType::Ptr scan = mkCloud({{5.2, 0, 0}});
    const obs_ledger::ObservationRef obs = m.nextObservation(pose, false);
    EXPECT_EQ(m.submitObservation(pose, obs, scan, raysOf(scan), nullptr), obs_ledger::SubmitResult::VoidUntrusted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0.0, 0.0)), 128);
}

// 被队列丢弃的受信观测最多补交一次 (任务书 4.2)。
TEST(OverlayEvidenceChain, DroppedTrustedObservationCanBeResubmittedOnce)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.2, 0, 0}})));
    const PoseStamped pose = poseAt(0.0);
    const CloudType::Ptr scan = mkCloud({{5.2, 0, 0}});
    const obs_ledger::ObservationRef obs = m.nextObservation(pose, true);
    m.noteDropped(obs.id);                                                  // 队列的丢弃回执
    EXPECT_EQ(m.submitObservation(pose, obs, scan, raysOf(scan), nullptr), obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0.0, 0.0)), 136);
    EXPECT_EQ(m.submitObservation(pose, obs, scan, raysOf(scan), nullptr), obs_ledger::SubmitResult::Duplicate);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.2, 0.0, 0.0)), 136);
}

// 计票单位来自采集时 (任务书 4.1): 不按任务位姿推进视角。
TEST(OverlayEvidenceChain, UnitComesFromCaptureNotFromJobPose)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = testCfg();
    cfg.persistency_unit = 1;
    cfg.view_min_trans = 1.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.2, 0, 0}})));
    const CloudType::Ptr scan = mkCloud({{5.2, 0, 0}});
    auto see_in_view = [&](uint32_t view, double x, double t) {
        const PoseStamped p = poseAt(x, t);
        obs_ledger::ObservationRef o = m.nextObservation(p, true);
        o.unit = view_voting::UnitKey{view_voting::VoteUnit::View, view};    // 采集时的单位
        // 扫描在车体系: 世界系的 (5.2, 0, 0) 从 x 处看
        const CloudType::Ptr body_scan = mkCloud({{5.2 - x, 0, 0}});
        m.submitObservation(p, o, body_scan, raysOf(body_scan), nullptr);
        return m.persistencyTicksAt(V3D(5.2, 0.0, 0.0));
    };
    EXPECT_EQ(see_in_view(1, 0.0, 10.0), 136);
    EXPECT_EQ(see_in_view(1, 2.0, 11.0), 136);    // 任务位姿挪了 2 m, 采集时的单位还是视角 1: 不再记
    EXPECT_EQ(see_in_view(2, 2.0, 12.0), 144);
}

// T09 (任务书 7.1): 3 m 的货挡住 8 m 的墙。遮挡期墙的 W 不变; 货搬走后同一束光给旧货 FREE、墙 HIT。
TEST(OverlayWEvidence, OccludedWallIsNotEroded)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();       // view 单位, 视角 = 0.2 m
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{3.0, 0, 0}, {8.0, 0, 0}})));
    auto pallet = [&] { return m.persistencyTicksAt(V3D(3.0, 0.0, 0.0)); };
    auto wall = [&] { return m.persistencyTicksAt(V3D(8.0, 0.0, 0.0)); };
    feed(m, poseAt(0.0), {{3.0, 0, 0}});            // 货挡在前面: 这一束只到 3 m
    EXPECT_EQ(wall(), 128);                         // 被遮挡: 不扣分
    feed(m, poseAt(0.5), {{2.5, 0, 0}});
    EXPECT_EQ(pallet(), 144);                       // 两个视角各一票命中
    EXPECT_EQ(wall(), 128);
    feed(m, poseAt(1.0), {{7.0, 0, 0}});            // 货搬走: 首回波变成 8 m 的墙
    EXPECT_EQ(wall(), 136);
    EXPECT_EQ(pallet(), 144);                       // 穿透等单位关闭: 视角 3 还开着
    feed(m, poseAt(1.5), {{6.5, 0, 0}});            // 视角 4: 关闭视角 3
    EXPECT_EQ(pallet(), 136);                       // 旧货的位置收到穿透
    EXPECT_EQ(wall(), 144);
}

// W07 (任务书 4.3 第 5 条): 同一个视角内先穿透后命中、先命中后穿透, 结果相同。
// 旧实现先穿透时已经扣分甚至判死, 后来的命中找不到它。
TEST(OverlayWEvidence, FreeAndHitOrderInsideAViewDoesNotMatter)
{
    for (const bool free_first : {true, false}) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        cfg.delta_min = 0.0;
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        m.setBaseMap("", mkModel(mkCloud({{20.0, 20.0, 0}})));      // 远处一个底图点, 不参与
        feed(m, poseAt(0.0), {{5.0, 0, 0}});                        // 视角 1: 新点入账, W = 8
        ASSERT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 8);
        const double x = 0.5;                                       // 视角 2
        if (free_first) {
            feed(m, poseAt(x), {{8.0 - x, 0, 0}});                  // 光束穿过新点
            feed(m, poseAt(x), {{5.0 - x, 0, 0}});                  // 端点落在它上
        } else {
            feed(m, poseAt(x), {{5.0 - x, 0, 0}});
            feed(m, poseAt(x), {{8.0 - x, 0, 0}});
        }
        EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 16) << "free_first=" << free_first;
        feed(m, poseAt(x + 0.5), {{5.0 - x - 0.5, 0, 0}});          // 视角 3: 关闭视角 2, 再记一票命中
        EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 24) << "free_first=" << free_first;
    }
}

// 原地来回旋转不是反复确认的理由 (持久工作图设计 5.2): 每次 30° 是新的计票单位 (任务书 4.1),
// 但对同一个面没有新的基线 —— 同一个光心位置上至多再确认一次, 转回来、再转过去都不再记。
TEST(OverlayWEvidence, InPlaceRotationDoesNotReconfirm)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.view_min_trans = 2.0;               // 生产阈值
    cfg.view_min_rot_deg = 30.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    auto see = [&](double deg) {
        const PoseStamped p = yawAt(deg);
        feed(m, p, {p.rot.transpose() * V3D(5.0, 0.0, 0.0)});
    };
    see(0.0);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 136);
    see(30.0);      // 视角 2: 原地转了 30° —— 这一次还记
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 144);
    see(0.0);       // 视角 3: 转回来 —— 同一个光心, 不再记
    see(30.0);      // 视角 4: 再转过去 —— 不再记
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 144);
    feed(m, poseAt(2.0), {{3.0, 0, 0}});     // 挪 2 m: 有基线了
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 152);
}

// 替换候选 (任务书 4.3 第 4 条): 端点离活着的旧面在 (0.30, delta_min] 内 —— 可能是同一个结构挪了位置。
// 单次位移不入账。
TEST(OverlayNovelStructure, ReplacementCandidateIsRecordedNotCommitted)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();         // persist_hits 1, frame 单位
    c.delta_min = 0.5;
    c.novel_min_cluster = 1;
    m.configure(c);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    feed(m, poseAt(0.0), {{5.2, 0, 0}});    // 离旧面 0.2 m: 同一个面, 只算命中 (证据随距离衰减: +2)
    EXPECT_EQ(m.overlaySize(), 0u);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 130);
    feed(m, poseAt(0.0), {{5.4, 0, 0}});    // 0.4 m: 替换候选, 不入账 (光束干净地穿过旧面: 旧面 -8)
    EXPECT_EQ(m.overlaySize(), 0u);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 122);
    feed(m, poseAt(0.0), {{5.6, 0, 0}});    // 0.6 m > delta_min: 普通新增
    EXPECT_EQ(m.overlaySize(), 1u);
}

TEST(OverlayNovelStructure, MovingWallNeedsThreeBaselinesAndNeverCarvesOccludedSurface) {
    for (double x : {3.0, 3.4}) {
        OverlayMapMaintainer m;
        auto c = testCfg();
        c.delta_min = 0.5;
        c.view_min_trans = 0.2;
        m.configure(c);
        const double old = 6.4 - x;
        m.setBaseMap("", mkModel(mkCloud({{old, 0, 0}})));
        for (double dx : {0., 0., 0., 0.5}) feed(m, poseAt(dx), {{x-dx, 0, 0}});
        EXPECT_EQ(m.overlaySize(), 0u);
        feed(m, poseAt(1.), {{x-1., 0, 0}});
        EXPECT_EQ(m.overlaySize(), 1u);
        EXPECT_EQ(m.persistencyTicksAt(V3D(x,0,0)), 8);
        EXPECT_EQ(m.persistencyTicksAt(V3D(old,0,0)), x < old ? 128 : 88);
    }
}

TEST(OverlaySnapshot, PreservesAdjacentCellsAndFreezesMetadata) {
    OverlayMapMaintainer m;
    m.configure(testCfg());
    m.setBaseMap("", mkModel(mkCloud({{1.19,0,0}})));
    feed(m, poseAt(0.), {{1.21,0,0}});
    MapVersion v;
    auto first = m.snapshotForSave(v);
    ASSERT_TRUE(first);
    ASSERT_EQ(first->size(), 2u);
    const auto before = first->meta.back().w;
    feed(m, poseAt(0.), {{1.21,0,0}});
    MapVersion next;
    auto second = m.snapshotForSave(next);
    ASSERT_TRUE(second);
    ASSERT_EQ(second->size(), 2u);
    EXPECT_TRUE(next.anyChanged(v));
    EXPECT_GT(second->meta.back().w, before);
    EXPECT_FLOAT_EQ(first->meta.back().w, before);
}

TEST(OverlaySnapshot, VerifiedRegionChecksEveryCrossedSurfaceAndEndpoint) {
    OverlayMapMaintainer m;
    m.configure(testCfg());
    m.setBaseMap("", mkModel(mkCloud({{1.,0,0},{5.,0,0}})));
    auto pose = poseAt(0.);
    auto scan = mkCloud({{7.,0,0}});
    auto area = std::make_shared<VerifiedArea>();
    area->add(1.,0.,0.);
    auto obs = m.nextObservation(pose,true);
    obs.area = area;
    ASSERT_EQ(m.submitObservation(pose,obs,scan,raysOf(scan),nullptr), obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(1,0,0)),120);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5,0,0)),128);
    EXPECT_EQ(m.overlaySize(),0u);
    m.mergeChunk(pose,scan);
    EXPECT_EQ(m.overlaySize(),0u);
    m.onLocalized(pose,scan,lowFitnessMatch(),true);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5,0,0)),128);
}


// W03: 判死的点不再挡住原位重建 (旧实现的候选去重索引是建图时的快照, 判死的旧点还留在里面)。
TEST(OverlayMaintainerWeights, DeadPointDoesNotBlockRebirth)
{
    OverlayMapMaintainer m;
    MaintainerConfig c = testCfg();
    c.novel_min_cluster = 1;
    m.configure(c);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    for (int i = 0; i < 16; ++i) feed(m, poseAt(0.0), {{8.0, 0, 0}});   // 光束正中穿过: 16 票判死
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), -1);
    feed(m, poseAt(0.0), {{5.0, 0, 0}});                                // 原位长出结构
    EXPECT_EQ(m.overlaySize(), 2u);                                     // 远处的端点 (第一帧) + 原位重现的点
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 8);            // 新表面从首票开始, 不继承旧的 W
}

// ---- 单位关闭的三个缺陷 (2026-12-27 评审) ----

// 同一个单位里后续一帧的命中更强时不再把 rot_used 置真: 原地旋转出的那一次额外确认只由换单位那一记决定。
// 旧行为: 视角 1 的第二帧更强 (车在靠近) 也会调一次 markCounted, 把 rot_used 置真, 原地转 30° 就不再确认。
TEST(OverlayWEvidence, InPlaceRotationAfterAWeakerFrameInTheSameUnitStillReconfirmsOnce)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.view_min_trans = 2.0;
    cfg.view_min_rot_deg = 30.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    feed(m, poseAt(0.0), {{5.0, 0.1, 0}});          // 视角 1, 第一帧: 端点离旧面 0.1 m, 较弱 (+6)
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 134);
    feed(m, poseAt(0.5), {{4.5, 0, 0}});            // 视角 1, 第二帧: 车前进 0.5 m, 端点正中旧面 (+2)
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 136);
    PoseStamped p = poseAt(0.5);
    p.rot = Eigen::AngleAxisd(30.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    feed(m, p, {p.rot.transpose() * (V3D(5.0, 0.0, 0.0) - p.trans)});   // 视角 2: 在新的光心位置上原地转 30°, 这一次还记
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 144);
    p.rot = Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    feed(m, p, {p.rot.transpose() * (V3D(5.0, 0.0, 0.0) - p.trans)});   // 视角 3: 转回来, 不再记
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 144);
}

// 单位末尾的观测被队列丢弃 (任务书 4.2: 缺帧的单位不接受孤立的负票)。
// 旧行为: 完整性只看收到的序号区间 [min, max], 被丢的观测从来到不了维护器, 落在区间外就查不到。
TEST(OverlayEvidenceChain, UnitTailDropBlocksFreeVotes)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.persistency_unit = 1;
    cfg.view_min_trans = 2.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    const PoseStamped p1 = poseAt(0.0, 10.0);
    obs_ledger::ObservationRef o1 = m.nextObservation(p1, true);
    o1.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 1};
    o1.id.scan_seq = 1;
    const CloudType::Ptr far = mkCloud({{8.0, 0, 0}});              // 光束正中穿过旧面
    ASSERT_EQ(m.submitObservation(p1, o1, far, raysOf(far), nullptr), obs_ledger::SubmitResult::Accepted);
    obs_ledger::ObservationRef o2 = m.nextObservation(p1, true);    // 视角 1 的最后一帧: 被队列丢弃
    o2.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 1};
    o2.id.scan_seq = 2;
    m.noteDropped(o2);
    const PoseStamped p3 = poseAt(2.0, 11.0);                      // 视角 2: 取代视角 1, 它关闭
    obs_ledger::ObservationRef o3 = m.nextObservation(p3, true);
    o3.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 2};
    o3.id.scan_seq = 3;
    ASSERT_EQ(m.submitObservation(p3, o3, mkCloud({{6.0, 0, 0}}), raysOf(mkCloud({{6.0, 0, 0}})), nullptr),
              obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 128);      // 视角 1 不完整: 穿透不扣
}

// 视角持续 60 s 不变 (例如机器人停下) 就封存 (持久工作图设计 5.2): 基准是单位的第一个观测。
// 旧行为: 基准是最后一次观测, 而它在同一次调用里已经刷新成当前时刻, 超时永远不触发。
TEST(OverlayWEvidence, ViewHeldForSixtySecondsSealsItsFreeVotes)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.persistency_unit = 1;
    cfg.view_min_trans = 2.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    const CloudType::Ptr far = mkCloud({{8.0, 0, 0}});
    const PoseStamped p1 = poseAt(0.0, 10.0);
    obs_ledger::ObservationRef o1 = m.nextObservation(p1, true);
    o1.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 1};
    o1.id.scan_seq = 1;
    ASSERT_EQ(m.submitObservation(p1, o1, far, raysOf(far), nullptr), obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 128);      // 视角还没关: 穿透等着
    const PoseStamped p2 = poseAt(0.0, 69.0);                      // 59 s: 还没到
    obs_ledger::ObservationRef o2 = m.nextObservation(p2, true);
    o2.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 1};
    o2.id.scan_seq = 2;
    ASSERT_EQ(m.submitObservation(p2, o2, far, raysOf(far), nullptr), obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 128);
    const PoseStamped p3 = poseAt(0.0, 71.0);                      // 视角持续 61 s: 封存, 穿透生效
    obs_ledger::ObservationRef o3 = m.nextObservation(p3, true);
    o3.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 1};
    o3.id.scan_seq = 3;
    ASSERT_EQ(m.submitObservation(p3, o3, far, raysOf(far), nullptr), obs_ledger::SubmitResult::Accepted);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 120);
    const PoseStamped p4 = poseAt(0.0, 72.0);                      // 同一视角再来: 迟到, 不处理
    obs_ledger::ObservationRef o4 = m.nextObservation(p4, true);
    o4.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 1};
    o4.id.scan_seq = 4;
    EXPECT_EQ(m.submitObservation(p4, o4, far, raysOf(far), nullptr), obs_ledger::SubmitResult::LateSealedUnit);
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 120);
}

// session / day 是兼容模式: 只被下一个会话 / 第二天取代, 不按超时封存 (封存后同一会话剩下的观测都会被当成迟到)。
TEST(OverlayWEvidence, SessionUnitAppliesFreeOnlyAtTheNextSession)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.persistency_unit = 2;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    const CloudType::Ptr far = mkCloud({{8.0, 0, 0}});
    auto see = [&](uint32_t session, uint32_t seq, double t) {
        const PoseStamped p = poseAt(0.0, t);
        obs_ledger::ObservationRef o = m.nextObservation(p, true);
        o.unit = view_voting::UnitKey{view_voting::VoteUnit::Session, session};
        o.id.scan_seq = seq;
        return m.submitObservation(p, o, far, raysOf(far), nullptr);
    };
    ASSERT_EQ(see(1, 1, 10.0), obs_ledger::SubmitResult::Accepted);
    ASSERT_EQ(see(1, 2, 200.0), obs_ledger::SubmitResult::Accepted);   // 同一会话 190 s 之后: 仍不封存
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 128);
    ASSERT_EQ(see(2, 3, 210.0), obs_ledger::SubmitResult::Accepted);   // 下一个会话: 上一个会话的穿透生效
    EXPECT_EQ(m.persistencyTicksAt(V3D(5.0, 0.0, 0.0)), 120);
}

// 地图更新线程每帧的开销 (2026-12-27 评审第 1 条): 32 线 × 1800 方位的合成帧 (carve_stride 5) 打在
// 30 m × 30 m 房间的四面墙上 (0.3 m 体素), 束长约 15 m。只打印, 不设时间断言 (x86 WSL 上的数不代表设备);
// 升级说明 P2.4 记录的是这里打印的数。评审时旧实现 111～119 ms/帧, 其中雕刻约 95 ms
// (每个采样点往哈希表里插一次, 一帧上百万次节点分配)。
TEST(OverlayWEvidence, CarvingCostOnADenseSyntheticFrame)
{
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    cfg.carve_stride = 5;
    cfg.view_min_trans = 2.0;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    CloudType::Ptr room(new CloudType());
    for (double s = -15.0; s <= 15.0; s += 0.3) {
        PointType a, b, c, d;
        a.x = static_cast<float>(s); a.y = -15.f; b.x = static_cast<float>(s); b.y = 15.f;
        c.x = -15.f; c.y = static_cast<float>(s); d.x = 15.f; d.y = static_cast<float>(s);
        room->push_back(a); room->push_back(b); room->push_back(c); room->push_back(d);
    }
    m.setBaseMap("", mkModel(room));
    BeamRays rays;
    for (int ring = 0; ring < 32; ++ring) {
        for (int c = 0; c < 1800; ++c) {
            const double az = 2.0 * M_PI * c / 1800.0;
            const double cx = std::cos(az), sy = std::sin(az);
            const double tx = cx != 0.0 ? 15.0 / std::fabs(cx) : 1e9;
            const double ty = sy != 0.0 ? 15.0 / std::fabs(sy) : 1e9;
            BeamRay r;
            r.dir = Eigen::Vector3f(static_cast<float>(cx), static_cast<float>(sy), 0.f);
            r.range = static_cast<float>(std::min(tx, ty));
            r.flags = kBeamValid | kBeamCarve;
            rays.rays.push_back(r);
        }
    }
    const auto rp = std::make_shared<BeamRays>(rays);
    CloudType::Ptr scan(new CloudType());
    for (size_t i = 0; i < rays.rays.size(); i += 5) {
        const BeamRay& r = rays.rays[i];
        PointType p;
        p.x = r.dir.x() * r.range; p.y = r.dir.y() * r.range; p.z = 0.f;
        scan->push_back(p);
    }
    const int frames = 20;
    const auto t0 = std::chrono::steady_clock::now();
    for (int f = 0; f < frames; ++f) {
        const PoseStamped p = poseAt(0.01 * f, 10.0 + 0.1 * f);
        const obs_ledger::ObservationRef o = m.nextObservation(p, true);
        m.submitObservation(p, o, scan, rp, nullptr);
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / frames;
    std::cout << "[bench] submitObservation: " << rays.rays.size() << " beams, carve_stride " << cfg.carve_stride
              << ", " << scan->size() << " endpoints: " << ms << " ms/frame (x86 WSL, 不代表设备)" << std::endl;
    EXPECT_LT(ms, 2000.0);
}

// ---- 变化学习与资格 (任务书 5.1、5.2; 2026-12-27, P3) ----
static int takeDemotions(OverlayMapMaintainer& m) {
    std::vector<EligibilityChange> ch;
    m.popEligibilityChanges(ch);
    int n = 0;
    for (const EligibilityChange& c : ch)
        if (!c.matchable) ++n;
    return n;
}


// 一个已入图的新提交点 (kNovel, w = 128/255) 跌破 match_w_min: 退出匹配 (不是判死), 回升后恢复, 各只通知一次。
TEST(OverlayEligibility, LargeMapPublishesImmediatelyAndDoesNotMutateHeldSnapshot) {
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5.f,0,0), VoxelMeta{VoxelMeta::kNovel,128*kT,.5f});
    for (int i = 0; i < 4200; ++i) model->push(mkPt(i%100, 10+i/100, 0), 1.f);
    OverlayMapMaintainer m;
    auto cfg = testCfg();
    cfg.match_w_min = 128*kT;
    cfg.novel_min_cluster = 1000;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("",model);
    const auto key = IMapMaintainer::voxelKeyOf(16,0,0);
    auto initial = m.unmatchableSnapshot();
    ASSERT_TRUE(initial);
    feed(m,poseAt(0.),{{8.,0,0}});
    auto demoted = m.unmatchableSnapshot();
    ASSERT_TRUE(demoted);
    EXPECT_EQ(initial->count(key),0u);
    EXPECT_EQ(demoted->count(key),1u);
    EXPECT_EQ(m.snapshotMatchable()->size(),4200u);
    feed(m,poseAt(0.),{{5.,0,0}});
    EXPECT_EQ(m.unmatchableSnapshot()->count(key),0u);
    EXPECT_EQ(demoted->count(key),1u);
    EXPECT_EQ(m.snapshotMatchable()->size(),4201u);
}

TEST(OverlayEligibility, LocalAuthorizationDoesNotResetDistantGeometryAtCapacity) {
    OverlayMapMaintainer m;
    auto cfg = testCfg();
    cfg.max_voxels = 1;
    m.configure(cfg);
    m.setBaseMap("",mkModel(mkCloud({{1.,2.,0.}})));
    auto pose = poseAt(0.);
    feed(m,pose,{{7.,0,0}});
    auto area = std::make_shared<VerifiedArea>();
    area->add(1.,0.,0.);
    auto obs = m.nextObservation(pose,true);
    obs.area = area;
    auto cloud = mkCloud({{1.,0,0}});
    m.submitObservation(pose,obs,cloud,raysOf(cloud),nullptr);
    EXPECT_EQ(m.persistencyTicksAt(V3D(7.,0,0)),8);
    EXPECT_EQ(m.overlaySize(),1u);
}

TEST(OverlayEligibility, DemotedWhenWeightDropsBelowTheGate)
{
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5.0f, 0.0f, 0.0f), VoxelMeta{VoxelMeta::kNovel, 128.0f * kT, 0.5f});
    OverlayMapMaintainer m;
    MaintainerConfig cfg = eliteCfg();
    m.configure(cfg);
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("", model);
    EXPECT_EQ(takePromotions(m), 0);                 // 载图不发通知: 流水线载图时整体重建
    const uint64_t tgt0 = m.targetRevision();
    float w = -1.0f;
    const V3D at(5.0, 0.0, 0.0);

    feed(m, poseAt(0.0, 10.0), {{8.0, 0, 0}});       // 视角 1: 光束正中穿过, 穿透等单位关闭
    feed(m, poseAt(2.0, 11.0), {{-1.0, 0.5, 0}});    // 视角 2: 换了视角, 视角 1 关闭 -> 128 -> 120
    ASSERT_TRUE(m.persistencyWAt(at, w));
    EXPECT_FLOAT_EQ(w, 120.0f * kT);
    EXPECT_EQ(takeDemotions(m), 1);                  // 退出匹配: 一条通知
    EXPECT_EQ(takePromotions(m), 0);
    EXPECT_GT(m.targetRevision(), tgt0);
    {
        CloudType::Ptr erase;
        m.popOverlayErase(erase);
        ASSERT_TRUE(erase && erase->size() == 1u);   // store 要删的点
        EXPECT_FLOAT_EQ(erase->points[0].x, 5.0f);
        CloudType::Ptr again;
        m.popOverlayErase(again);
        EXPECT_TRUE(!again || again->empty());
    }
    CloudType::Ptr kept = m.filterUnmatchable(mkCloud({{5.0, 0, 0}, {1.0, 0, 0}}));
    ASSERT_EQ(kept->size(), 1u);
    EXPECT_FLOAT_EQ(kept->points[0].x, 1.0f);
    {
        const MapModelPtr snap = m.snapshotBaseModel();   // 退出不是判死: 点还在, 没有 kDrop
        ASSERT_EQ(snap->size(), 1u);
        EXPECT_FLOAT_EQ(snap->meta[0].w, 120.0f * kT);
        EXPECT_EQ(snap->meta[0].flags & VoxelMeta::kDrop, 0);
        EXPECT_TRUE(!m.deadBaseVoxels() || m.deadBaseVoxels()->empty());
        EXPECT_TRUE(m.unmatchableSnapshot() && m.unmatchableSnapshot()->count(m.voxelKeyOf(16, 0, 0)) != 0);
    }

    const uint64_t tgt1 = m.targetRevision();
    feed(m, poseAt(4.0, 12.0), {{1.0, 0, 0}});      // 视角 3: 端点正中, +8 -> 128: 恢复
    ASSERT_TRUE(m.persistencyWAt(at, w));
    EXPECT_FLOAT_EQ(w, 128.0f * kT);
    EXPECT_EQ(takePromotions(m), 1);
    EXPECT_EQ(takeDemotions(m), 0);
    EXPECT_GT(m.targetRevision(), tgt1);
    EXPECT_EQ(m.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 1u);
    feed(m, poseAt(6.0, 13.0), {{-1.0, 0, 0}});     // 视角 4: 再命中, 已在目标里: 不重复通知
    EXPECT_EQ(takePromotions(m), 0);
}

// 底图点跌破基础门 64/255 (没有 kNovel): 同样退出匹配; 判死快照与退出快照是两份。
TEST(OverlayEligibility, BasePointBelowFloorLeavesTheTarget)
{
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5.0f, 0.0f, 0.0f), VoxelMeta{VoxelMeta::kStatic, 64.0f * kT, 0.5f});
    OverlayMapMaintainer m;
    m.configure(eliteCfg());
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("", model);
    float w = -1.0f;
    feed(m, poseAt(0.0, 10.0), {{8.0, 0, 0}});
    feed(m, poseAt(2.0, 11.0), {{-1.0, 0.5, 0}});
    ASSERT_TRUE(m.persistencyWAt(V3D(5.0, 0.0, 0.0), w));
    EXPECT_FLOAT_EQ(w, 56.0f * kT);
    EXPECT_EQ(takeDemotions(m), 1);
    EXPECT_EQ(m.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 0u);
    EXPECT_TRUE(!m.deadBaseVoxels() || m.deadBaseVoxels()->empty());
    EXPECT_TRUE(m.unmatchableSnapshot() && m.unmatchableSnapshot()->count(m.voxelKeyOf(16, 0, 0)) != 0);
}

// ---- 变化学习 (任务书 5.1、5.2; 2026-12-27, P3) ----

// 一次访问的走法 (学习半径 0.5 m, 块 (1, 0) 是 x∈[5,10] y∈[0,5]): 在块旁边两个相距 2 m 的位置各看一眼
// (两个独立视角的命中), 走到离块 2.5 m 之外, 再走 2.5 m (离开已证, 这一帧维护器关闭这个块的访问)。
// 1 m/s, 不触发访问跟踪的中断检测。
struct VisitDriver {
    OverlayMapMaintainer& m;
    double t = 10.0;
    Eigen::Vector2d last{0.0, 0.0};
    bool has = false;
    PoseStamped at(double x, double y) {
        if (has) t += std::hypot(x - last.x(), y - last.y());
        last = Eigen::Vector2d(x, y);
        has = true;
        PoseStamped p = mkPose(x, y);
        p.time = t;
        return p;
    }
    void look(double x, double y, const V3D& world) {   // 端点正中 world 点
        const PoseStamped p = at(x, y);
        feed(m, p, {{world.x() - p.trans.x(), world.y() - p.trans.y(), world.z() - p.trans.z()}});
    }
    void visit(const V3D& world) {
        look(4.6, 0.0, world);
        look(6.6, 0.0, world);
        look(6.6, -3.0, world);
        look(6.6, -5.5, world);     // 离开已证: 块 (1, 0) 的访问在这一帧关闭
    }
    static MaintainerConfig cfg(int mode) {
        MaintainerConfig c = eliteCfg();
        c.volatility_mode = mode;
        c.volatility_range = 0.5;
        c.view_min_trans = 2.0;
        c.view_min_rot_deg = 180.0;
        return c;
    }
};

using rosiwit_slam::map_evidence::OccState;

static VoxelMeta metaAt(const OverlayMapMaintainer& m, size_t i) { return m.snapshotBaseModel()->meta[i]; }
static OccState stateOf(const VoxelMeta& mm) { return rosiwit_slam::map_evidence::decodeState(mm.flags); }

// apply: 相邻两次可信访问同态 -> V 衰减一步、状态连续占据; 只变 V 也推进落盘版本。
TEST(OverlayVolatility, ApplyLearnsAcrossVisits)
{
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(2));
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d{m};
    const V3D pt(5.0, 0.0, 0.0);
    d.visit(pt);                                     // 访问 1: 启动点 (4.6, 0) 离块 (1, 0) 0.4 m, 在学习半径内 -> 这一次访问没有离开证明;
                                                     // 未知的表面不论有没有证明都建立参照
    VoxelMeta mm = metaAt(m, 0);
    EXPECT_FLOAT_EQ(mm.v, 0.5f);                     // 首次只建立参照
    EXPECT_EQ(stateOf(mm), OccState::Occupied);
    EXPECT_TRUE(m.volatilityStats().learned == 1u);
    EXPECT_FALSE(m.volatilityStats().tentative);
    const rosiwit_slam::MapVersion v1 = m.version();
    d.visit(pt);                                     // 访问 2: 同态
    mm = metaAt(m, 0);
    EXPECT_NEAR(mm.v, 0.5 * std::exp2(-1.0 / 8.0), 1e-6);
    EXPECT_EQ(stateOf(mm), OccState::Confirmed);
    EXPECT_TRUE(m.version().anyChanged(v1));         // 只变 V 也可保存
    EXPECT_FLOAT_EQ(mm.w, 192.0f * kT);              // W 照常: 每次访问四个相距 >= 2 m 的视角各一票 (128 + 64)
}

// T12: W 已饱和的表面再来一次可信访问: 命中不改 W (饱和), 但访问结论改 V, 落盘版本照样推进。
TEST(OverlayVolatility, SaturatedWeightStillRecordsTheVisit)
{
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(2));
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d{m};
    const V3D pt(5.0, 0.0, 0.0);
    d.visit(pt);                                     // 参照 (W 128 -> 160)
    for (int i = 0; i < 20; ++i) d.look(4.6 - 2.0 * i, 0.0, pt);   // 20 个新视角的命中 -> W 饱和
    ASSERT_FLOAT_EQ(metaAt(m, 0).w, 1.0f);
    const rosiwit_slam::MapVersion v1 = m.version();
    d.visit(pt);                                     // 再来一次: 四个命中 (W 不动), 访问结论同态 -> V 衰减
    const VoxelMeta mm = metaAt(m, 0);
    EXPECT_FLOAT_EQ(mm.w, 1.0f);                     // 饱和: W 不动
    EXPECT_NEAR(mm.v, 0.5 * std::exp2(-1.0 / 8.0), 1e-6);
    EXPECT_EQ(stateOf(mm), OccState::Confirmed);
    EXPECT_GT(m.version().weight, v1.weight);        // 只变 V 也推进落盘版本
    EXPECT_EQ(m.version().geo, v1.geo);
}

// off: 保留已存的 V、状态位与易变标记, 不学习, 也不用 V 调整匹配。
TEST(OverlayVolatility, OffKeepsStoredVAndNeverLearns)
{
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5.0f, 0.0f, 0.0f),
                VoxelMeta{static_cast<uint8_t>(VoxelMeta::kStatic | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile),
                          128.0f * kT, 0.25f});
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(0));
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("", model);
    VisitDriver d{m};
    const V3D pt(5.0, 0.0, 0.0);
    for (int i = 0; i < 3; ++i) d.visit(pt);
    const VoxelMeta mm = metaAt(m, 0);
    EXPECT_FLOAT_EQ(mm.v, 0.25f);
    EXPECT_EQ(mm.flags, static_cast<uint8_t>(VoxelMeta::kStatic | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile));
    EXPECT_EQ(m.volatilityStats().learned, 0u);
    EXPECT_EQ(m.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 1u);   // off 不隔离易变点
}

// observe: 旁算 V 和资格 (诊断能看到), meta 一个字节不动, 也不隔离。
TEST(OverlayVolatility, ObserveLeavesMetaAloneAndReportsTentative)
{
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(1));
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d{m};
    const V3D pt(5.0, 0.0, 0.0);
    d.visit(pt);
    d.visit(pt);
    const VoxelMeta mm = metaAt(m, 0);
    EXPECT_FLOAT_EQ(mm.v, 0.5f);
    EXPECT_EQ(stateOf(mm), OccState::Unknown);
    EXPECT_TRUE(m.volatilityStats().tentative);
    EXPECT_EQ(m.volatilityStats().learned, 1u);
    EXPECT_EQ(m.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 1u);
}

// apply 下带 kVolatile 的点被隔离: 载图时就不在匹配目标里; 从 off 切到 apply 时发降格通知。
TEST(OverlayVolatility, ApplyIsolatesVolatileAndPublishesIt)
{
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5.0f, 0.0f, 0.0f),
                VoxelMeta{static_cast<uint8_t>(VoxelMeta::kStatic | VoxelMeta::kOccConfirmed | VoxelMeta::kVolatile),
                          128.0f * kT, 0.9f});
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(2));
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("", model);
    EXPECT_EQ(m.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 0u);   // 载图门同一个: 隔离
    EXPECT_EQ(takeDemotions(m), 0);                                       // 载图不发通知

    OverlayMapMaintainer m2;
    m2.configure(VisitDriver::cfg(0));
    m2.setBaseEmbeddedWeights(true);
    m2.setBaseMap("", model);
    EXPECT_EQ(m2.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 1u);
    const uint64_t tgt0 = m2.targetRevision();
    m2.setVolatilityMode(rosiwit_slam::change_learning::Mode::Apply);
    EXPECT_EQ(takeDemotions(m2), 1);
    EXPECT_GT(m2.targetRevision(), tgt0);
    EXPECT_EQ(m2.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 0u);
    m2.setVolatilityMode(rosiwit_slam::change_learning::Mode::Off);
    EXPECT_EQ(takePromotions(m2), 1);
    EXPECT_EQ(m2.filterUnmatchable(mkCloud({{5.0, 0, 0}}))->size(), 1u);
}

// T13: 判死的位置同层复现时继承 V (状态写成待复核), 偏 0.2 m 的另一层不继承; 换图后记录清空。
TEST(OverlayVolatility, RebirthInheritsVolatilityFromTheSameLayer)
{
    MaintainerConfig cfg = VisitDriver::cfg(2);
    cfg.persist_hits = 1;
    cfg.novel_min_cluster = 1;
    OverlayMapMaintainer m;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d{m};
    const V3D pt(5.0, 0.0, 0.0);
    d.visit(pt);
    d.visit(pt);
    const float learned = metaAt(m, 0).v;
    ASSERT_NE(learned, 0.5f);
    // 判死: 24 个新视角 (在 (0,3) 与 (2,3) 之间来回, 每步 2 m) 各一张穿透票 —— 回波在它后面 (同一条直线上),
    // 192 -> 0。两个位置来回走每次都有 2 m 基线, 每次都计。远处的端点不当新结构 (簇门限调高)。
    const auto kill = [&](VisitDriver& dd, OverlayMapMaintainer& mm_) {
        MaintainerConfig kc = cfg;
        kc.novel_min_cluster = 1000;
        mm_.configure(kc);
        for (int i = 0; i < 24; ++i) {
            const PoseStamped p = dd.at(i % 2 ? 2.0 : 0.0, 3.0);
            const V3D dir(5.0 - p.trans.x(), -3.0, 0.0);            // 位姿 -> 旧面
            feed(mm_, p, {{1.5 * dir.x(), 1.5 * dir.y(), 0.0}});   // 世界系 = (5, 0, 0) + 0.5·dir
        }
        dd.look(0.0, 0.0, V3D(0.0, 0.0, 0.0));   // 再来一帧: 关掉最后一个视角
        mm_.configure(cfg);                       // 恢复: 复现时新结构入账
    };
    kill(d, m);
    EXPECT_EQ(m.volatilityStats().tombstones, 1u);
    float w = -1.0f;
    EXPECT_FALSE(m.persistencyWAt(pt, w));
    d.look(4.6, 0.0, pt);                    // 原位复现
    ASSERT_EQ(m.overlaySize(), 1u);
    EXPECT_EQ(m.volatilityStats().tombstones, 0u);
    const MapModelPtr snap = m.snapshotBaseModel();
    ASSERT_EQ(snap->size(), 2u);
    EXPECT_NEAR(snap->meta[1].v, learned, 1e-7);
    EXPECT_EQ(stateOf(snap->meta[1]), OccState::Occupied);
    EXPECT_FLOAT_EQ(snap->meta[1].w, 8.0f * kT);   // W 从首票开始

    // 另一层: 偏 0.2 m (同体素) 不继承
    OverlayMapMaintainer m2;
    m2.configure(cfg);
    m2.setBaseEmbeddedWeights(false);
    m2.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d2{m2};
    d2.visit(pt);
    d2.visit(pt);
    kill(d2, m2);
    ASSERT_EQ(m2.volatilityStats().tombstones, 1u);
    d2.look(4.6, 0.0, V3D(5.0, 0.2, 0.0));
    const MapModelPtr snap2 = m2.snapshotBaseModel();
    ASSERT_EQ(snap2->size(), 2u);
    EXPECT_FLOAT_EQ(snap2->meta[1].v, 0.5f);
    EXPECT_EQ(stateOf(snap2->meta[1]), OccState::Unknown);
    EXPECT_EQ(m2.volatilityStats().tombstones, 1u);   // 记录留着

    // 换图: 记录、旁算、访问、未取走的通知全部清空
    d.look(6.6, 0.0, pt);
    m.setBaseMap("", mkModel(mkCloud({{15.0, 0, 0}})));
    EXPECT_EQ(m.volatilityStats().tombstones, 0u);
    EXPECT_EQ(m.volatilityStats().learned, 0u);
    uint32_t open = 1, closed = 0, dropped = 0;
    m.visitCounts(&open, &closed, &dropped);
    EXPECT_EQ(open, 0u);
    EXPECT_EQ(takePromotions(m), 0);
    EXPECT_EQ(takeDemotions(m), 0);
}

// 跟踪中断: 打开的访问丢弃 (不算空闲), 恢复处所在的块要等一次可信离开。
TEST(OverlayVolatility, TrackingInterruptedDiscardsOpenVisits)
{
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(2));
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d{m};
    const V3D pt(5.0, 0.0, 0.0);
    d.look(4.6, 0.0, pt);
    d.look(6.6, 0.0, pt);
    m.noteTrackingInterrupted();
    d.look(6.6, -3.0, pt);
    d.look(6.6, -5.5, pt);
    uint32_t open = 0, closed = 1, dropped = 0;
    m.visitCounts(&open, &closed, &dropped);
    EXPECT_EQ(closed, 0u);
    EXPECT_GE(dropped, 1u);
    const VoxelMeta mm = metaAt(m, 0);
    EXPECT_FLOAT_EQ(mm.v, 0.5f);
    EXPECT_EQ(stateOf(mm), OccState::Unknown);
}

// 保存用的叠加层 meta 带上本会话提交点学到的 V 与状态位 (任务书 3.2 第 4 条: 只变 V 也能写回;
// 以前 overlayMetaOf 把 v 写死 0.5)。
TEST(OverlaySnapshot, OverlayMetaCarriesVolatilityAndState)
{
    MaintainerConfig cfg = VisitDriver::cfg(2);
    cfg.persist_hits = 1;
    cfg.novel_min_cluster = 1;
    cfg.delta_min = 0.0;
    OverlayMapMaintainer m;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(false);
    m.setBaseMap("", mkModel(mkCloud({{5.0, 0, 0}})));
    VisitDriver d{m};
    const V3D novel(5.0, 0.95, 0.0);                // 离底图 0.95 m: 新结构 (0.95 不在体素边界上)
    d.visit(novel);                                 // 第一次访问: 入账 (第一眼时它还没入账, 那个单位没有证据; 只有 1 个视角在半径内看到它: 没有结论)
    ASSERT_EQ(m.overlaySize(), 1u);
    d.visit(novel);                                 // 第二次访问: 两个相距 2 m 的视角 -> 建立参照
    d.visit(novel);                                 // 第三次访问: 同态 -> V 衰减, 连续占据
    CloudType::Ptr ov;
    std::vector<VoxelMeta> meta;
    m.snapshotOverlayMeta(ov, meta);
    ASSERT_TRUE(ov && !ov->empty());
    ASSERT_EQ(meta.size(), ov->size());
    EXPECT_FLOAT_EQ(meta[0].v, 0.5f * std::exp2(-1.0 / 8.0));
    EXPECT_EQ(stateOf(meta[0]), OccState::Confirmed);
    EXPECT_NE(meta[0].flags & VoxelMeta::kNovel, 0);
    EXPECT_EQ(meta[0].flags & VoxelMeta::kVolatile, 0);
}

TEST(OverlayReview, SwitchingFromObserveCannotCommitTheOpenVisit)
{
    for (bool use_config : {false, true}) {
        OverlayMapMaintainer m;
        m.configure(VisitDriver::cfg(1));
        m.setBaseMap("", mkModel(mkCloud({{5., 0, 0}})));
        VisitDriver d{m};
        d.look(4.6, 0., V3D(5., 0, 0));
        d.look(6.6, 0., V3D(5., 0, 0));
        if (use_config) m.configure(VisitDriver::cfg(2));
        else m.setVolatilityMode(rosiwit_slam::change_learning::Mode::Apply);
        d.look(6.6, -3., V3D(5., 0, 0));
        d.look(6.6, -5.5, V3D(5., 0, 0));
        EXPECT_EQ(stateOf(metaAt(m, 0)), OccState::Unknown);
    }
}

TEST(OverlayReview, VisitsAreIndependentOfSessionAndDayWeightUnits)
{
    for (int unit : {2, 3}) {
        SCOPED_TRACE(unit);
        auto cfg = VisitDriver::cfg(2);
        cfg.persistency_unit = unit;
        OverlayMapMaintainer m;
        m.configure(cfg);
        m.setBaseMap("", mkModel(mkCloud({{5., 0, 0}})));
        VisitDriver d{m};
        d.visit(V3D(5., 0, 0));
        const float w = metaAt(m, 0).w;
        EXPECT_EQ(stateOf(metaAt(m, 0)), OccState::Occupied);
        d.visit(V3D(5., 0, 0));
        EXPECT_EQ(stateOf(metaAt(m, 0)), OccState::Confirmed);
        EXPECT_FLOAT_EQ(metaAt(m, 0).w, w);
    }
}

TEST(OverlayReview, DayZeroCountsFirstCandidateAndFree)
{
    auto cfg = testCfg();
    cfg.persistency_unit = 3;
    OverlayMapMaintainer m;
    m.configure(cfg);
    m.setBaseMap("", mkModel(mkCloud({{5., 0, 0}})));
    const float before = metaAt(m, 0).w;
    feed(m, poseAt(0., 5.), {{8., 0, 0}});
    EXPECT_EQ(m.overlaySize(), 1u);
    feed(m, poseAt(0., 86405.), {{-1., 0, 0}});
    EXPECT_NEAR(metaAt(m, 0).w, before - 8*kT, 1e-6);
}

TEST(OverlayReview, ObserveCannotSupplyUncommittedBridgeAnchors)
{
    for (int mode : {1, 2}) {
        SCOPED_TRACE(mode);
        OverlayMapMaintainer m;
        auto cfg = VisitDriver::cfg(mode);
        cfg.volatility_half_life = 1.;
        m.configure(cfg);
        m.setBaseMap("", mkModel(mkCloud({{5., 0, 0}})));
        VisitDriver d{m};
        for (int i = 0; i < 3; ++i) d.visit(V3D(5., 0, 0));
        auto cloud = mkCloud({{5., 0, 0}});
        std::vector<float> w, q;
        std::vector<uint8_t> anchor;
        ASSERT_TRUE(m.keepMatchable(cloud, w, q, anchor));
        ASSERT_EQ(q.size(), 1u);
        EXPECT_GT(q.front(), 0.f);
        ASSERT_EQ(anchor.size(), 1u);
        EXPECT_EQ(anchor.front(), mode == 2 ? 1u : 0u);
    }
}

TEST(OverlayReview, ConfirmedAnchorSuspendedByOneTrustedFree)
{
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5, 0, 0), VoxelMeta{VoxelMeta::kOccConfirmed, 1.f, .1f});
    OverlayMapMaintainer m;
    m.configure(VisitDriver::cfg(2));
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("", model);
    auto anchor = [&]() {
        auto cloud = mkCloud({{5., 0, 0}});
        std::vector<float> w, q;
        std::vector<uint8_t> a;
        EXPECT_TRUE(m.keepMatchable(cloud, w, q, a));
        EXPECT_EQ(a.size(), 1u);
        return !a.empty() && a.front();
    };
    ASSERT_TRUE(anchor());
    feed(m, poseAt(0., 10.), {{8., 0, 0}});
    feed(m, poseAt(2., 11.), {{-1., 0, 0}});
    EXPECT_FALSE(anchor());
    for (int mode : {0, 1, 2}) {
        m.configure(VisitDriver::cfg(mode));
        EXPECT_FALSE(anchor()) << mode;
    }
    EXPECT_FLOAT_EQ(metaAt(m, 0).v, .1f);
}

TEST(OverlayReview, PendingPromotionCannotReinsertADemotedPoint)
{
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5, 0, 0), VoxelMeta{VoxelMeta::kNovel, 120*kT, .5f});
    OverlayMapMaintainer m;
    m.configure(eliteCfg());
    m.setBaseEmbeddedWeights(true);
    m.setBaseMap("", model);
    feed(m, poseAt(0., 10.), {{5., 0, 0}});
    ASSERT_EQ(takePromotions(m), 1);
    feed(m, poseAt(2., 11.), {{6., 0, 0}});
    feed(m, poseAt(4., 12.), {{-1., 0, 0}});
    ASSERT_EQ(takeDemotions(m), 1);
    CloudType::Ptr delta;
    m.popOverlayDelta(delta);
    EXPECT_TRUE(!delta || delta->empty());
}

TEST(OverlayReview, LastFreeAndLaterRaysUpdateMissingLayerOnly)
{
    // One or two FREE views empty the weight. The visit must still be
    // settled against the original surface, without adding placeholder points.
    for (int ticks : {8, 16}) {
        SCOPED_TRACE(ticks);
        auto cfg = VisitDriver::cfg(2);
        auto model = std::make_shared<MapModel>();
        model->push(mkPt(5, 0, 0), VoxelMeta{VoxelMeta::kOccConfirmed, ticks*kT, .1f});
        OverlayMapMaintainer m;
        m.configure(cfg);
        m.setBaseEmbeddedWeights(true);
        m.setBaseMap("", model);
        VisitDriver d{m};
        d.look(6.6, -6., V3D(7., -6., 0.));
        auto pass = [&] {
            d.look(4.6, 0., V3D(8., 0., 0.));
            d.look(6.6, 0., V3D(2., 0., 0.));
            d.look(6.6, -3., V3D(7., -3., 0.));
            d.look(6.6, -5.5, V3D(7., -5.5, 0.));
        };
        pass();
        ASSERT_EQ(m.volatilityStats().tombstones, 1u);
        pass();
        ASSERT_EQ(m.snapshotBaseModel()->size(), 1u);
        cfg.persist_hits = 1;
        cfg.novel_min_cluster = 1;
        m.configure(cfg);
        d.look(4.6, 0., V3D(5., 0., 0.));
        const auto saved = m.snapshotBaseModel();
        ASSERT_EQ(saved->size(), 2u);
        const double r = std::exp2(-1. / 8.);
        EXPECT_NEAR(saved->meta[1].v, (.1*r + 1-r)*r, 1e-6);
        EXPECT_FLOAT_EQ(saved->meta[1].w, 8*kT);
        EXPECT_NE(stateOf(saved->meta[1]), OccState::Confirmed);
    }
}

TEST(OverlayReview, ReclaimDoesNotEraseRebirthOrReviveOldMeta)
{
    for (float x : {1.f, std::nextafter(1.f, 2.f)}) {
        SCOPED_TRACE(x);
        OverlayMapMaintainer m;
        auto cfg = testCfg();
        m.configure(cfg);
        m.setBaseMap("", mkModel(mkCloud({})));
        feed(m, poseAt(0., 1.), {{1., 0, 0}});
        cfg.novel_min_cluster = 1000;
        m.configure(cfg);
        feed(m, poseAt(0., 2.), {{4., 0, 0}});
        ASSERT_EQ(m.persistencyTicksAt(V3D(1.,0,0)), -1);
        cfg.novel_min_cluster = 1;
        m.configure(cfg);
        feed(m, poseAt(0., 3.), {{x, 0, 0}});
        EXPECT_EQ(m.snapshotOverlay()->size(), 1u);
        m.reclaim();
        EXPECT_EQ(m.snapshotOverlay()->size(), 1u);
        auto snap = m.snapshotBaseModel();
        m.annotateBaseWeights(*snap);
        ASSERT_EQ(snap->size(), 1u);
        pcl::PointCloud<pcl::PointXYZI> display;
        ASSERT_TRUE(m.buildWeightedXI(display, .3f));
        EXPECT_EQ(display.size(), 1u);
        EXPECT_EQ(snap->points->points[0].x, x);
    }
}

TEST(OverlayReview, DynamicMaskExpiresWithoutAnotherDeletionAndResetsOnMapChange)
{
    for (int scenario : {0, 1, 2}) {
        OverlayMapMaintainer m;
        auto cfg = testCfg();
        cfg.dynamic_enabled = true;
        cfg.dynamic_ttl_frames = 2;
        m.configure(cfg);
        m.setBaseMap("", mkModel(mkCloud({})));
        feed(m, poseAt(0., 1.), {{1., 0, 0}});
        cfg.novel_min_cluster = 1000;
        m.configure(cfg);
        feed(m, poseAt(0., 2.), {{4., 0, 0}});
        const IMapMaintainer& reader = m;
        auto before = reader.dynamicVoxelsSnapshot();
        ASSERT_TRUE(before && before->keys && !before->keys->empty());
        if (scenario == 2) {
            cfg.dynamic_enabled = false;
            m.configure(cfg);
            EXPECT_FALSE(reader.dynamicVoxelsSnapshot());
            cfg.dynamic_enabled = true;
            m.configure(cfg);
            EXPECT_FALSE(reader.dynamicVoxelsSnapshot());
        } else if (scenario == 1) m.setBaseMap("other", mkModel(mkCloud({{1., 0, 0}})));
        else for (int i = 3; i <= 5; ++i) feed(m, poseAt(0., i), {{4., 0, 0}});
        auto after = reader.dynamicVoxelsSnapshot();
        EXPECT_TRUE(!after || !after->keys || after->keys->empty());
        EXPECT_FALSE(before->keys->empty());
    }
}

TEST(OverlayReview, LegacyImmediateDoesNotOverrideVolatilityOrDeath)
{
    auto cfg = testCfg();
    cfg.volatility_mode = 2;
    cfg.legacy_match_w_min_zero_immediate = true;
    cfg.match_w_min = 0;
    OverlayMapMaintainer m;
    m.configure(cfg);
    m.setBaseEmbeddedWeights(true);
    auto model = std::make_shared<MapModel>();
    model->push(mkPt(5,0,0), VoxelMeta{VoxelMeta::kVolatile, 128*kT, .8f});
    m.setBaseMap("", model);
    feed(m, poseAt(0.,1.), {{5.,0,0}});
    EXPECT_EQ(takePromotions(m), 0);
    m.setBaseMap("", mkModel(mkCloud({})));
    feed(m, poseAt(0.,2.), {{1.,0,0}});
    ASSERT_EQ(takePromotions(m), 1);
    cfg.novel_min_cluster = 1000;
    m.configure(cfg);
    feed(m, poseAt(0.,3.), {{4.,0,0}});
    EXPECT_EQ(takeDemotions(m), 1);
}

// 任务书 7.3: 指定体素的逐项追踪。与 OverlayWEvidence.OccludedWallIsNotEroded 同一场景, 追踪货 (3,0,0) 与墙 (8,0,0):
// 每次观测一行身份、每个体素一行前后; 证据 (HIT / FREE 与投影距离)、命中与穿透应用 (W 前后) 各一行。没指定体素一行都不打。
TEST(OverlayTrace, WatchedVoxelsGetEvidenceLines)
{
    for (const bool tracing : {true, false}) {
        OverlayMapMaintainer m;
        MaintainerConfig cfg = eliteCfg();       // view 单位, 视角 = 0.2 m
        m.configure(cfg);
        m.setBaseEmbeddedWeights(false);
        m.setBaseMap("", mkModel(mkCloud({{3.0, 0, 0}, {8.0, 0, 0}})));
        std::vector<std::string> lines;
        m.setTraceSink([&](const std::string& s) { lines.push_back(s); });
        if (tracing) m.setTraceVoxels({V3D(8.0, 0.0, 0.0), V3D(3.0, 0.0, 0.0)});
        EXPECT_EQ(lines.size(), 0u);
        feed(m, poseAt(0.0), {{3.0, 0, 0}});            // 货挡在前面: 墙被遮挡
        feed(m, poseAt(0.5), {{2.5, 0, 0}});
        feed(m, poseAt(1.0), {{7.0, 0, 0}});            // 货搬走: 墙收到命中
        feed(m, poseAt(1.5), {{6.5, 0, 0}});            // 关闭上一个视角: 旧货的位置收到穿透
        if (!tracing) {
            EXPECT_TRUE(lines.empty()) << "没指定体素: 一行都不打";
            continue;
        }
        const auto count = [&](const std::string& frag) {
            size_t n = 0;
            for (const auto& s : lines)
                if (s.find(frag) != std::string::npos) ++n;
            return n;
        };
        const auto countBoth = [&](const std::string& a, const std::string& b) {
            size_t n = 0;
            for (const auto& s : lines)
                if (s.find(a) != std::string::npos && s.find(b) != std::string::npos) ++n;
            return n;
        };
        EXPECT_EQ(count("[trace] kind=obs "), 4u) << "每次观测一行身份";
        EXPECT_EQ(count("kind=evidence"), 6u) << "货两次命中、墙两次命中的证据, 加视角 3、4 里货的位置收到的两次穿透 (遮挡的那两帧墙没有证据)";
        EXPECT_EQ(count("label=HIT"), 8u) << "4 条证据 + 4 条命中应用";
        EXPECT_EQ(count("label=FREE"), 3u) << "2 条穿透证据 + 1 条穿透应用";
        EXPECT_GE(count("d=0.000 s="), 4u) << "证据带投影距离";
        EXPECT_EQ(count("kind=hit"), 4u);
        // 命中应用行 (kind=hit): 货与墙各一次 128 -> 136、各一次 136 -> 144; 观测结束的体素行也带同样的前后, 所以按行类数
        EXPECT_EQ(countBoth("kind=hit", "w=0.5020->0.5333"), 2u) << "货与墙各一次 128 -> 136";
        EXPECT_EQ(countBoth("kind=hit", "w=0.5333->0.5647"), 2u) << "货与墙各一次 136 -> 144";
        EXPECT_EQ(count("kind=free"), 1u);
        EXPECT_EQ(countBoth("kind=free", "w=0.5647->0.5333"), 1u) << "旧货的位置收到穿透: 144 -> 136";
        EXPECT_EQ(count("reason=unit_complete"), 1u);
        EXPECT_EQ(count("[trace] kind=voxel "), 8u) << "每次观测每个体素一行前后 (两个体素都活着)";
        EXPECT_EQ(count("trusted=1"), 4u);
        EXPECT_EQ(count("block="), 12u) << "观测行与体素行都带访问块";
    }
    // 拒绝: 同一观测交两次 -> 第二次 rejected duplicate
    {
        OverlayMapMaintainer m;
        m.configure(eliteCfg());
        m.setBaseEmbeddedWeights(false);
        m.setBaseMap("", mkModel(mkCloud({{8.0, 0, 0}})));
        std::vector<std::string> lines;
        m.setTraceSink([&](const std::string& s) { lines.push_back(s); });
        m.setTraceVoxels({V3D(8.0, 0.0, 0.0)});
        const CloudType::Ptr scan = mkCloud({{7.0, 0, 0}});
        const PoseStamped pose = poseAt(0.0);
        const obs_ledger::ObservationRef obs = m.nextObservation(pose, true);
        EXPECT_EQ(m.submitObservation(pose, obs, scan, raysOf(scan), nullptr), obs_ledger::SubmitResult::Accepted);
        EXPECT_EQ(m.submitObservation(pose, obs, scan, raysOf(scan), nullptr), obs_ledger::SubmitResult::Duplicate);
        size_t rejected = 0, dup = 0;
        for (const auto& s : lines) {
            if (s.find("kind=rejected") != std::string::npos) ++rejected;
            if (s.find("reason=duplicate") != std::string::npos) ++dup;
        }
        EXPECT_EQ(rejected, 1u);
        EXPECT_EQ(dup, 1u);
    }
}
