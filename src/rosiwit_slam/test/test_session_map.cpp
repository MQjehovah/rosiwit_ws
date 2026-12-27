// ============================================================================
// test_session_map.cpp — 突变场景滚动子图（B 阶段）
//
// 覆盖：未激活 / 激活后累积 / anchor 变换往返 / 半径丢弃 / 体素去重 / 关闭清空
// ============================================================================
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <utility>

#include "algorithms/localization/local_map/session_map.h"

using namespace rosiwit_slam;

namespace {

CloudType::Ptr makeCloud(const std::vector<Eigen::Vector3d>& pts) {
  CloudType::Ptr c(new CloudType());
  for (const auto& v : pts) {
    PointType p;
    p.x = static_cast<float>(v.x());
    p.y = static_cast<float>(v.y());
    p.z = static_cast<float>(v.z());
    p.intensity = 0.0f;
    c->push_back(p);
  }
  c->width = static_cast<uint32_t>(c->size());
  c->height = 1;
  return c;
}

PoseStamped makePose(double x, double y = 0.0, double yaw = 0.0) {
  PoseStamped p;
  p.time = 1.0;
  p.trans = Eigen::Vector3d(x, y, 0.0);
  p.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return p;
}


// 这些用例验证的是"累积/裁剪/去重", 每步只喂一次 update();
// 而设计上**关键帧只存它创建时刻的那一帧扫描** (ROLL 式), 原地 update 不会开新帧,
// 点数自然是 0。这里把关键帧门限置零 (每次 update 都开新帧), 只测要测的东西;
// 关键帧门控本身由 KfSpacing* / 现场逻辑覆盖 (2026-11-30)。
SessionMap::Config cfgKfEveryUpdate(double radius, double voxel, size_t max_pts) {
  SessionMap::Config c;
  c.radius = radius;
  c.voxel = voxel;
  c.max_points = max_pts;
  c.kf_min_dist = 0.0;
  return c;
}

}  // namespace

TEST(SessionMap, InactiveByDefault) {
  SessionMap sm;
  EXPECT_FALSE(sm.active());
  EXPECT_EQ(sm.size(), 0u);
  auto world = sm.pointsWorld();
  ASSERT_TRUE(world);
  EXPECT_TRUE(world->empty());
}

TEST(SessionMap, ResetActivatesAndAccumulates) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25.0, 0.15, 1000));
  sm.reset(makePose(0.0), 10.0);
  EXPECT_TRUE(sm.active());

  auto cloud = makeCloud({{1.0, 0.0, 0.0}, {0.0, 2.0, 0.0}, {0.0, 0.0, 1.0}});
  sm.update(*cloud, makePose(0.0));
  EXPECT_EQ(sm.size(), 3u);

  auto world = sm.pointsWorld();
  ASSERT_TRUE(world);
  ASSERT_EQ(world->size(), 3u);
}

TEST(SessionMap, AnchorTransformRoundTrip) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(50.0, 0.15, 1000));
  // 锚在 (10,0,0)，机器人也在 (10,0,0)
  sm.reset(makePose(10.0), 0.0);

  // 机体系点 (1,0,0) -> 世界 (11,0,0) -> anchor 系 (1,0,0)
  auto cloud = makeCloud({{1.0, 0.0, 0.0}});
  sm.update(*cloud, makePose(10.0));
  ASSERT_EQ(sm.size(), 1u);

  auto world = sm.pointsWorld();
  ASSERT_TRUE(world);
  ASSERT_EQ(world->size(), 1u);
  EXPECT_NEAR(world->points[0].x, 11.0f, 1e-3);
  EXPECT_NEAR(world->points[0].y, 0.0f, 1e-3);
}

TEST(SessionMap, RadiusDropsFarPoints) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(5.0, 0.15, 1000));
  sm.reset(makePose(0.0), 0.0);
  // 100m 外：直接丢
  auto far = makeCloud({{100.0, 0.0, 0.0}});
  sm.update(*far, makePose(0.0));
  EXPECT_EQ(sm.size(), 0u);
  // 半径内：保留
  auto near_cloud = makeCloud({{1.0, 0.0, 0.0}});
  sm.update(*near_cloud, makePose(0.0));
  EXPECT_EQ(sm.size(), 1u);
}

TEST(SessionMap, VoxelDedup) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25.0, 0.15, 1000));
  sm.reset(makePose(0.0), 0.0);
  // 同一 0.15m 体素内的两个点 -> 只留一个
  auto cloud = makeCloud({{1.000, 0.0, 0.0}, {1.010, 0.0, 0.0}});
  sm.update(*cloud, makePose(0.0));
  EXPECT_EQ(sm.size(), 1u);
}

TEST(SessionMap, DeactivateClears) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25.0, 0.15, 1000));
  sm.reset(makePose(0.0), 0.0);
  sm.update(*makeCloud({{1.0, 0.0, 0.0}}), makePose(0.0));
  ASSERT_EQ(sm.size(), 1u);
  sm.deactivate();
  EXPECT_FALSE(sm.active());
  EXPECT_EQ(sm.size(), 0u);
}

TEST(SessionMap, AgeGrows) {
  SessionMap sm;
  sm.reset(makePose(0.0), 100.0);
  EXPECT_NEAR(sm.ageS(100.0), 0.0, 1e-9);
  EXPECT_NEAR(sm.ageS(137.5), 37.5, 1e-9);
}

// 动态点剔除 (2026-11-28): 只在 1 个关键帧里出现的体素 = 行人/门/反光等瞬态,
// 不是最新关键帧时从视图剔除; 静态点被多个关键帧看到 -> 保留。
TEST(SessionMap, DynamicTransientFilteredFromView) {
  SessionMap sm;
  SessionMap::Config cfg{25.0, 0.15, 1000};
  cfg.kf_min_dist = 1.0;
  cfg.min_kf_hits = 2;
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);

  // kf1 (机器人 x=1): 世界系 (10,0,0) 静态 + (2,0,0) 行人
  sm.update(*makeCloud({{9.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}), makePose(1.0));
  auto v1 = sm.pointsWorld();
  ASSERT_TRUE(v1);
  EXPECT_EQ(v1->size(), 2u) << "最新关键帧不过滤, 刚建帧时视图应完整";

  // kf2 (机器人 x=2): 只看到 (10,0,0)
  sm.update(*makeCloud({{8.0, 0.0, 0.0}}), makePose(2.0));
  auto v2 = sm.pointsWorld();
  ASSERT_TRUE(v2);
  ASSERT_EQ(v2->size(), 1u) << "只出现 1 个关键帧的行人点应被剔除";
  EXPECT_NEAR(v2->points[0].x, 10.0f, 1e-6);
}

// 大变化区 (2026-12-27, P4): 机器人静止时子图不建新关键帧 (2026-12-02 防膨胀); 桥接准备期调用方可以
// 强制存一帧 (临时层的进入帧): 新结构以最新关键帧进入视图 (免过滤), 不改默认行为。
TEST(SessionMap, ForcedKeyframeStoresScanWhenStationary) {
  SessionMap sm;
  SessionMap::Config cfg{25.0, 0.15, 1000};
  cfg.kf_min_dist = 1.0;
  cfg.min_kf_hits = 2;
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);
  sm.update(*makeCloud({{1.0, 0.0, 0.0}}), makePose(0.0));        // kf1
  ASSERT_EQ(sm.keyframes(), 1u);
  // 静止: 普通 update 不建帧, 新点不进子图 (原行为不变)
  sm.update(*makeCloud({{0.0, 2.0, 0.0}}), makePose(0.0));
  EXPECT_EQ(sm.keyframes(), 1u);
  EXPECT_NEAR(sm.pointsWorld()->points[0].x, 1.0f, 1e-6);
  // 强制: 新点以新关键帧进入 (最新关键帧免过滤, 立刻出现在视图里)
  sm.update(*makeCloud({{0.0, 2.0, 0.0}}), makePose(0.0), obs_ledger::ObservationRef(),
            std::shared_ptr<const BeamRays>(), true);
  EXPECT_EQ(sm.keyframes(), 2u);
  auto v = sm.pointsWorld();
  ASSERT_TRUE(v);
  ASSERT_EQ(v->size(), 1u) << "旧关键帧只被看过一次 (剔除); 新关键帧免过滤";
  EXPECT_NEAR(v->points[0].y, 2.0f, 1e-6);
  // 之后没指定强制: 照旧不建帧
  sm.update(*makeCloud({{0.0, 0.0, 3.0}}), makePose(0.0));
  EXPECT_EQ(sm.keyframes(), 2u);
}

// 同一剔除也要发生在"关键帧走出覆盖、送融合"之前: 否则瞬态点会被 mergeChunk
// 当成新结构写进 w 账本 (先污染再慢慢雕刻)。
TEST(SessionMap, DynamicTransientFilteredBeforeMerge) {
  SessionMap sm;
  SessionMap::Config cfg{1.0, 0.15, 1000};   // 小半径, 方便让关键帧退出
  cfg.kf_min_dist = 1.0;
  cfg.min_kf_hits = 2;
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);

  // kf1 (机器人 x=1): 静态 (1.5,0,0) + 行人 (2.2,0,0)
  sm.update(*makeCloud({{0.5, 0.0, 0.0}, {1.2, 0.0, 0.0}}), makePose(1.0));
  // kf2 (机器人 x=2): 静态 (1.5,0,0)
  sm.update(*makeCloud({{-0.5, 0.0, 0.0}}), makePose(2.0));

  auto leaving = sm.popLeavingKfs(Eigen::Vector3d(4.0, 0.0, 0.0));
  ASSERT_EQ(leaving.size(), 2u);
  size_t total = 0;
  for (const auto& kf : leaving) {
    ASSERT_TRUE(kf.world);
    total += kf.world->size();
    for (const auto& p : kf.world->points)
      EXPECT_GT(std::fabs(p.x - 2.2f), 0.05f) << "行人点不应进入融合";
  }
  EXPECT_EQ(total, 2u) << "两个关键帧各留 1 个静态点";
}

// 2026-12-01: 锚回底图后的周期结算 (Pipeline 里的 session_flush_anchor_s) 依赖这个语义:
// popAllKfs 把历史关键帧交出去 (供 mergeChunk 进 w 账本), 但**保留最新一帧** ——
// 否则子图目标瞬间变空, 桥接态下下一帧可能就是丢跟踪的那一帧。
TEST(SessionMap, PopAllKfsKeepsNewest) {
  SessionMap sm;
  SessionMap::Config cfg{50.0, 0.15, 1000};
  cfg.kf_min_dist = 1.0;
  cfg.min_kf_hits = 0;   // 关掉动态点剔除: 单关键帧也能形成视图
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);

  sm.update(*makeCloud({{0.5, 0.0, 0.0}}), makePose(0.0));
  sm.update(*makeCloud({{0.5, 0.0, 0.0}}), makePose(1.0));
  sm.update(*makeCloud({{0.5, 0.0, 0.0}}), makePose(2.0));
  ASSERT_EQ(sm.keyframes(), 3u);

  auto out = sm.popAllKfs(/*keep_newest=*/true);
  EXPECT_EQ(out.size(), 2u) << "3 帧里应交出 2 帧, 保留最新 1 帧";
  EXPECT_EQ(sm.keyframes(), 1u);
  for (const auto& kf : out) ASSERT_TRUE(kf.world);
  EXPECT_GT(sm.size(), 0u) << "保留的最新一帧必须仍在视图里 (子图目标不为空)";

  auto out2 = sm.popAllKfs(/*keep_newest=*/true);
  EXPECT_TRUE(out2.empty()) << "只剩一帧时可交出的应为空 (不空转 mergeChunk)";
  EXPECT_EQ(sm.keyframes(), 1u);

  auto all = sm.popAllKfs(/*keep_newest=*/false);
  EXPECT_EQ(all.size(), 1u) << "keep_newest=false 才是全清";
  EXPECT_EQ(sm.keyframes(), 0u);
}

// 2026-12-09 (AO7 东侧主通道): 锚回底图后的周期结算不能把子图清到只剩 1 帧 ——
// 否则重锚后下次进入桥接时子图为空/太薄, 必须重建。popAllKfs 支持保留最近 N 帧。
TEST(SessionMap, PopAllKfsKeepsWindow) {
  SessionMap sm;
  SessionMap::Config cfg{50.0, 0.15, 1000};
  cfg.kf_min_dist = 1.0;
  cfg.min_kf_hits = 0;   // 关掉动态点剔除
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);
  for (int i = 0; i < 5; ++i)
    sm.update(*makeCloud({{0.5, 0.0, 0.0}}), makePose(static_cast<double>(i)));
  ASSERT_EQ(sm.keyframes(), 5u);

  auto out = sm.popAllKfs(/*keep_newest=*/true, /*keep_n=*/3);
  EXPECT_EQ(out.size(), 2u) << "5 帧里应交出最老的 2 帧";
  EXPECT_EQ(sm.keyframes(), 3u) << "保留最近 3 帧作为桥接窗口";
  EXPECT_GT(sm.size(), 0u) << "保留窗口内的点仍在视图里 (桥接目标不为空)";

  auto out2 = sm.popAllKfs(/*keep_newest=*/true, /*keep_n=*/3);
  EXPECT_TRUE(out2.empty()) << "只剩 3 帧时不应再交 (不空转 mergeChunk)";
  EXPECT_EQ(sm.keyframes(), 3u);
}

// catkin_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main), 所以这里自带 main
// 2026-12-02 审计 C3: v2 存的是世界系点云, 修正必须把点云/质心一起搬。
// 之前只改 pose 不动点 -> 段级修正对跟踪目标是空操作。
TEST(SessionMap, ApplyCorrectionMovesWorldPoints)
{
  SessionMap sm;
  SessionMap::Config cfg{50.0, 0.15, 100000};
  cfg.kf_min_dist = 1.0;
  cfg.min_kf_hits = 0;
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);
  sm.update(*makeCloud({{0.5, 0.0, 0.0}}), makePose(0.0));
  sm.update(*makeCloud({{0.5, 0.0, 0.0}}), makePose(1.0));
  ASSERT_EQ(sm.keyframes(), 2u);
  const auto before = sm.pointsWorld();
  ASSERT_EQ(before->size(), 2u);

  // C = 绕 z 旋 90° + 平移 (10, 20)
  Eigen::Matrix4d C = Eigen::Matrix4d::Identity();
  C.block<3,3>(0,0) = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  C.block<3,1>(0,3) = Eigen::Vector3d(10.0, 20.0, 0.0);
  sm.applyCorrection(C);
  const auto after = sm.pointsWorld();
  ASSERT_EQ(after->size(), 2u);
  // 每个旧点都能在新云里找到 C·p
  for (const auto& q : before->points) {
    const Eigen::Vector3d w = C.block<3,3>(0,0) * Eigen::Vector3d(q.x, q.y, q.z) + C.block<3,1>(0,3);
    bool found = false;
    for (const auto& p : after->points)
      if ((Eigen::Vector3d(p.x, p.y, p.z) - w).norm() < 1e-4) { found = true; break; }
    EXPECT_TRUE(found) << "点 (" << q.x << "," << q.y << ") 没有被 C 搬走";
  }
  // pose 也一起搬
  sm.popAllKfs(false);
}

// 2026-12-02 审计 C4: 离开覆盖的帧必须能被 popLeavingKfs 交出去结算, 不能被 pruneKfs 静默删掉。
// 管道顺序 = 先 pop 再 update; 这里验证 "交出的帧 + 剩下的帧 == 总帧"。
TEST(SessionMap, LeavingFramesAreHandedOverNotSilentlyPruned)
{
  SessionMap sm;
  SessionMap::Config cfg{2.0, 0.15, 100000};   // 小半径方便触发
  cfg.kf_min_dist = 0.5;
  cfg.min_kf_hits = 0;
  sm.configure(cfg);
  sm.reset(makePose(0.0), 0.0);
  for (int i = 0; i <= 4; ++i) sm.update(*makeCloud({{0.5 + 0.1 * i, 0.0, 0.0}}), makePose(0.5 * i));
  const size_t total = sm.keyframes();
  ASSERT_EQ(total, 5u);

  // 车开到 5m 外: 先按管道顺序 pop (这时还没 update, prune 没跑)
  const Eigen::Vector3d far(5.0, 0.0, 0.0);
  auto leaving = sm.popLeavingKfs(far);
  EXPECT_EQ(leaving.size() + sm.keyframes(), total) << "守恒: 交出 + 剩下 == 总数";
  EXPECT_GT(leaving.size(), 0u) << "走出覆盖的帧应被交出去结算";
  for (auto& k : leaving) ASSERT_TRUE(k.world && !k.world->empty());

  // 剩下的帧再 update 也不会被 prune 吃掉 (prune 半径 = radius*1.5 = 3m, 距离 <= 5m 的都在外面了)
  sm.update(*makeCloud({{5.5, 0.0, 0.0}}), makePose(5.0));
  EXPECT_EQ(sm.keyframes(), 1u) << "\u5269\u4e0b\u7684\u5e27\u5168\u90e8\u4ea4\u51fa\u540e, update \u53ea\u5e94\u7559\u4e0b\u672c\u5e27\u7684\u65b0\u5173\u952e\u5e27";
}

// 2026-12-02 现场 (AO3: 5.5h 涨到 6.2GB, 20MB/min):
//   I1 把 "每 kf_min_frames 帧建新帧" 从死代码激活了, 而裁剪只按"离车 > radius*1.5"。
//   静止时每 15 帧 (~1.5s) 存一整帧扫描, 且永远在半径内 -> 永不删除。
TEST(SessionMap, StationaryUpdatesDoNotGrowKeyframes) {
  SessionMap sm;
  SessionMap::Config c;
  c.radius = 35.0;
  c.voxel = 0.15;
  c.max_points = 100000;
  c.kf_min_dist = 1.0;
  c.min_kf_hits = 1;
  sm.configure(c);
  sm.reset(makePose(0.0), 0.0);
  auto cloud = makeCloud({{1.0, 0.0, 0.0}, {0.0, 2.0, 0.0}, {0.0, 0.0, 1.0}});
  for (int i = 0; i < 200; ++i) sm.update(*cloud, makePose(0.0));
  EXPECT_EQ(sm.keyframes(), 1u) << "\u9759\u6b62 200 \u5e27\u4e0d\u80fd\u957f\u51fa\u65b0\u5173\u952e\u5e27";
  EXPECT_EQ(sm.size(), 3u);
}

// 原地转向也必须产出新关键帧: 否则新看到的视角永远不进入子图.
TEST(SessionMap, InPlaceYawUpdateCreatesNewKeyframe) {
  SessionMap sm;
  SessionMap::Config c;
  c.radius = 35.0;
  c.voxel = 0.15;
  c.max_points = 100000;
  c.kf_min_dist = 1.0;
  c.min_kf_hits = 1;
  sm.configure(c);
  sm.reset(makePose(0.0, 0.0, 0.0), 0.0);
  auto cloud = makeCloud({{1.0, 0.0, 0.0}});
  sm.update(*cloud, makePose(0.0, 0.0, 0.0));
  ASSERT_EQ(sm.keyframes(), 1u);
  sm.update(*cloud, makePose(0.0, 0.0, 30.0 * M_PI / 180.0));
  EXPECT_GE(sm.keyframes(), 2u);
}

// 原地来回开 (永不出 radius) 时, 仅靠距离规则仍会无限长 -> 必须有硬上限 (FIFO 丢最老)
TEST(SessionMap, KeyframeCountIsCappedInsideRadius) {
  SessionMap sm;
  SessionMap::Config c;
  c.radius = 100.0;
  c.voxel = 0.15;
  c.max_points = 100000;
  c.kf_min_dist = 0.5;
  c.min_kf_hits = 1;
  c.max_keyframes = 8;
  sm.configure(c);
  sm.reset(makePose(0.0), 0.0);
  auto cloud = makeCloud({{1.0, 0.0, 0.0}});
  for (int i = 0; i < 40; ++i) sm.update(*cloud, makePose(0.6 * (i + 1)));
  EXPECT_LE(sm.keyframes(), 8u) << "radius \u5185\u4e5f\u8981\u53d7 max_keyframes \u7ea6\u675f";
  EXPECT_GT(sm.keyframes(), 1u);
}

// I1 的真正修复: reset() 建的空关键帧在首帧就地填入 (静止时子图不为空), 不新建帧
TEST(SessionMap, EmptyBackKeyframeIsFilledInPlace) {
  SessionMap sm;
  SessionMap::Config c;
  c.radius = 35.0;
  c.voxel = 0.15;
  c.max_points = 1000;
  c.kf_min_dist = 1.0;
  sm.configure(c);
  sm.reset(makePose(0.0), 0.0);
  EXPECT_EQ(sm.keyframes(), 1u);
  auto cloud = makeCloud({{1.0, 0.0, 0.0}, {0.0, 2.0, 0.0}, {0.0, 0.0, 1.0}});
  sm.update(*cloud, makePose(0.0));
  EXPECT_EQ(sm.keyframes(), 1u) << "\u7a7a\u5e27\u5c31\u5730\u586b\u5165, \u4e0d\u65b0\u5efa";
  EXPECT_EQ(sm.size(), 3u);
}

// ---- 段级出口修正 (退出桥接) ------------------------------------------------
// 2026-12-10 现场 (BP6): 位姿一直是对的, 但子图里混进 roll≈40° (车体安装横滚) 的飞点,
// 只在 "OPEN->BRIDGING -> probe_reanchor 退出" 之后出现。
// 根因: 旋转残差用 q0.slerp(a, qd) 把关键帧的**绝对姿态**朝**残差增量**插值 —— 末帧 (a=1)
//       被赋成增量本身 (≈单位阵), 点云跟着被转掉整个安装横滚/航向。
// 契约: 末端残差 (平移 + 旋转) 按序号线性分摊 (旋转在世界系左乘); 末帧精确落在可靠位姿上,
//       首帧不动; 每个关键帧的点云始终是该帧扫描在新位姿下的刚体像。
namespace {

PoseStamped mountedPose(double x, double yaw, double roll_deg) {
  PoseStamped p;
  p.time = 1.0;
  p.trans = Eigen::Vector3d(x, 0.0, 1.0);
  p.rot = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(roll_deg * M_PI / 180.0, Eigen::Vector3d::UnitX())).toRotationMatrix();
  return p;
}

const std::vector<Eigen::Vector3d>& exitScan() {
  static const std::vector<Eigen::Vector3d> s = {
      {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0}, {0.0, 0.0, -1.0}, {-3.0, 0.5, 0.2}};
  return s;
}

SessionMap::Config cfgExit() {
  SessionMap::Config c = cfgKfEveryUpdate(50.0, 0.05, 100000);
  c.min_kf_hits = 1;   // 关掉瞬态过滤 (popAllKfs 结算时会滤掉只被 1 帧看到的点): 这里只验证刚体一致性
  return c;
}

}  // namespace

TEST(SessionMap, ExitCorrectionPutsLastKeyframeOnReliablePose) {
  SessionMap sm;
  sm.configure(cfgExit());
  const double roll = 40.0;                       // 车体安装横滚 (本机 39~45°)
  sm.reset(mountedPose(0.0, 0.30, roll), 10.0);
  for (int k = 0; k < 3; ++k)
    sm.update(*makeCloud(exitScan()), mountedPose(2.0 * k, 0.30 + 0.10 * k, roll));

  const PoseStamped last = mountedPose(4.0, 0.50, roll);
  PoseStamped reliable = last;                    // 重锚: 平移残差 + 绕 z 2°
  reliable.trans += Eigen::Vector3d(0.30, -0.10, 0.05);
  reliable.rot = Eigen::AngleAxisd(2.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                 last.rot;
  ASSERT_EQ(sm.applyExitCorrection(reliable), 3u);

  const std::vector<SessionMap::EpKf> kfs = sm.popAllKfs(false);
  ASSERT_EQ(kfs.size(), 3u);
  // 末帧: 精确落在可靠位姿 (旧实现这里被赋成残差增量本身 ≈ 单位阵)
  EXPECT_LT((kfs[2].pose.trans - reliable.trans).norm(), 1e-9);
  EXPECT_LT((kfs[2].pose.rot - reliable.rot).norm(), 1e-9);
  // 首帧: 不动
  const PoseStamped first = mountedPose(0.0, 0.30, roll);
  EXPECT_LT((kfs[0].pose.trans - first.trans).norm(), 1e-9);
  EXPECT_LT((kfs[0].pose.rot - first.rot).norm(), 1e-9);
  // 中间帧: 平移残差的一半, 旋转残差的一半 (世界系左乘)
  const Eigen::Vector3d d_t = reliable.trans - last.trans;
  const Eigen::Matrix3d d_R = reliable.rot * last.rot.transpose();
  const PoseStamped mid = mountedPose(2.0, 0.40, roll);
  EXPECT_LT((kfs[1].pose.trans - (mid.trans + 0.5 * d_t)).norm(), 1e-9);
  const Eigen::Quaterniond q_half =
      Eigen::Quaterniond::Identity().slerp(0.5, Eigen::Quaterniond(d_R)).normalized();
  EXPECT_LT((kfs[1].pose.rot - q_half.toRotationMatrix() * mid.rot).norm(), 1e-6);
}

TEST(SessionMap, ExitCorrectionKeepsPointsRigidWithKeyframePose) {
  SessionMap sm;
  sm.configure(cfgExit());
  const double roll = 40.0;
  sm.reset(mountedPose(0.0, 0.30, roll), 10.0);
  for (int k = 0; k < 3; ++k)
    sm.update(*makeCloud(exitScan()), mountedPose(2.0 * k, 0.30 + 0.10 * k, roll));
  PoseStamped reliable = mountedPose(4.0, 0.50, roll);
  reliable.trans += Eigen::Vector3d(0.30, -0.10, 0.05);
  reliable.rot = Eigen::AngleAxisd(2.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                 reliable.rot;
  ASSERT_EQ(sm.applyExitCorrection(reliable), 3u);

  const std::vector<SessionMap::EpKf> kfs = sm.popAllKfs(false);
  ASSERT_EQ(kfs.size(), 3u);
  ASSERT_TRUE(kfs[2].world);
  ASSERT_EQ(kfs[2].world->size(), exitScan().size());
  // 末帧点云 = 该帧扫描在可靠位姿下的刚体像 (车体系下的点不变)
  for (size_t j = 0; j < exitScan().size(); ++j) {
    const Eigen::Vector3d want = reliable.rot * exitScan()[j] + reliable.trans;
    const PointType& got = kfs[2].world->points[j];
    EXPECT_LT((Eigen::Vector3d(got.x, got.y, got.z) - want).norm(), 1e-5) << "point " << j;
  }
}

TEST(SessionMap, SnapshotRestoresBeforeExitCorrection) {
  SessionMap sm;
  sm.configure(cfgExit());
  const double roll = 40.0;
  sm.reset(mountedPose(0.0, 0.30, roll), 10.0);
  for (int k = 0; k < 3; ++k)
    sm.update(*makeCloud(exitScan()), mountedPose(2.0 * k, 0.30 + 0.10 * k, roll));

  const auto before = sm.popAllKfs(false);
  // 重新构建同样状态用于快照测试.
  SessionMap sm2;
  sm2.configure(cfgExit());
  sm2.reset(mountedPose(0.0, 0.30, roll), 10.0);
  for (int k = 0; k < 3; ++k)
    sm2.update(*makeCloud(exitScan()), mountedPose(2.0 * k, 0.30 + 0.10 * k, roll));
  const SessionMap::Snapshot snap = sm2.snapshot();
  PoseStamped reliable = mountedPose(4.0, 0.50, roll);
  reliable.trans += Eigen::Vector3d(1.5, -0.8, 0.2);
  reliable.rot = Eigen::AngleAxisd(20.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                 reliable.rot;
  ASSERT_EQ(sm2.applyExitCorrection(reliable), 3u);
  sm2.restore(snap);

  const auto after = sm2.popAllKfs(false);
  ASSERT_EQ(before.size(), after.size());
  for (size_t i = 0; i < before.size(); ++i) {
    EXPECT_LT((before[i].pose.trans - after[i].pose.trans).norm(), 1e-9);
    EXPECT_LT((before[i].pose.rot - after[i].pose.rot).norm(), 1e-9);
    ASSERT_EQ(before[i].world->size(), after[i].world->size());
    for (size_t j = 0; j < before[i].world->size(); ++j) {
      EXPECT_FLOAT_EQ(before[i].world->points[j].x, after[i].world->points[j].x);
      EXPECT_FLOAT_EQ(before[i].world->points[j].y, after[i].world->points[j].y);
      EXPECT_FLOAT_EQ(before[i].world->points[j].z, after[i].world->points[j].z);
    }
  }
}

TEST(SessionMap, SnapshotIsolatedFromResetAndNewUpdates) {
  SessionMap sm;
  sm.configure(cfgExit());
  sm.reset(makePose(0.0), 1.0);
  sm.update(*makeCloud({{1.0, 0.0, 0.0}}), makePose(0.0));
  auto before = sm.pointsWorld();
  ASSERT_EQ(before->size(), 1u);
  const float old_x = before->points[0].x;
  const SessionMap::Snapshot snap = sm.snapshot();

  sm.reset(makePose(10.0), 2.0);
  sm.update(*makeCloud({{2.0, 0.0, 0.0}}), makePose(10.0));
  sm.restore(snap);
  auto after = sm.pointsWorld();
  ASSERT_EQ(after->size(), 1u);
  EXPECT_NEAR(after->points[0].x, old_x, 1e-6);
}

TEST(SessionMap, LastKeyframePoseTracksNewestKeyframe) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(50.0, 0.05, 1000));
  sm.reset(makePose(0.0), 1.0);
  PoseStamped p = makePose(0.0);
  EXPECT_TRUE(sm.lastKeyframePose(p));
  EXPECT_DOUBLE_EQ(p.trans.x(), 0.0);
  sm.update(*makeCloud(exitScan()), makePose(0.0));
  sm.update(*makeCloud(exitScan()), makePose(2.0));
  ASSERT_TRUE(sm.lastKeyframePose(p));
  EXPECT_DOUBLE_EQ(p.trans.x(), 2.0);
}

TEST(SessionMap, SettledTransientDoesNotVoteAgainOnRevisit) {
  for (bool leaving : {false, true}) {
    SessionMap sm;
    sm.configure(cfgKfEveryUpdate(10, 0.25, 100));
    sm.reset(makePose(0), 0);
    auto once = makeCloud({{0.1, 0, 0}});
    auto other = makeCloud({{5.1, 0, 0}});
    sm.update(*once, makePose(0));
    sm.update(*other, makePose(0));
    auto out = leaving ? sm.popLeavingKfs(makePose(15).trans) : sm.popAllKfs(true);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_TRUE(out.front().world->empty());
    sm.update(*once, makePose(0));
    sm.update(*other, makePose(0));
    EXPECT_EQ(sm.size(), 1u);
    auto all = sm.popAllKfs(false);
    ASSERT_EQ(all.size(), 3u);
    EXPECT_TRUE(all[1].world->empty());
    EXPECT_EQ(sm.sizeCached(), 0u);
  }
}

TEST(SessionMap, CachedSizeReflectsWritesWithoutDebugCloudReads) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25, 0.25, 3));
  sm.reset(makePose(0), 0);
  auto cloud = makeCloud({{1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}});
  sm.update(*cloud, makePose(0));
  EXPECT_EQ(sm.sizeCached(), 3u);
  EXPECT_EQ(sm.size(), 3u);
  auto saved = sm.snapshot();
  sm.deactivate();
  EXPECT_EQ(sm.sizeCached(), 0u);
  sm.restore(saved);
  EXPECT_EQ(sm.sizeCached(), 3u);
  sm.reset(makePose(0), 1);
  EXPECT_EQ(sm.sizeCached(), 0u);
}

TEST(SessionMap, MoreThan255KeyframesKeepAccurateVotes) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25, 0.25, 100));
  sm.reset(makePose(0), 0);
  auto cloud = makeCloud({{1, 0, 0}});
  for (int i = 0; i < 300; ++i) sm.update(*cloud, makePose(0));
  sm.popAllKfs(true, 2);
  sm.update(*makeCloud({{2, 0, 0}}), makePose(0));
  EXPECT_EQ(sm.sizeCached(), 2u);
  EXPECT_EQ(sm.size(), 2u);
}

TEST(SessionMap, SettlementUsesStoredPointPrecisionAndActualFirstPose) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25, 1.0, 100));
  sm.reset(makePose(0), 0);
  sm.update(*makeCloud({{0.5, 0, 0}}), makePose(0.499999999));
  sm.update(*makeCloud({{1.0, 0, 0}}), makePose(0));
  auto out = sm.popAllKfs(false);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_DOUBLE_EQ(out.front().pose.trans.x(), 0.499999999);
  EXPECT_EQ(out.front().world->size(), 1u);
  EXPECT_EQ(out.back().world->size(), 1u);
}

TEST(SessionMap, ViewCapLimitsToMaxPoints) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25, 0.25, 3));
  sm.reset(makePose(0), 0);
  sm.update(*makeCloud({{1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}}), makePose(0));
  EXPECT_EQ(sm.size(), 3u);
  EXPECT_EQ(sm.pointsWorld()->size(), 3u);
}

// 关键帧带着采集时的观测身份 (2026-12-27, 任务书 4.2): 结算时原样带回, 同一扫描只记一次;
TEST(SessionMap, CorrectionInvalidatesWritePermissionAndRollbackRestoresIt) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25.,.15,0));
  sm.reset(makePose(0.),1.);
  obs_ledger::ObservationRef obs;
  obs.trusted = true;
  obs.id.scan_seq = 9;
  auto area = std::make_shared<VerifiedArea>();
  area->add(1.,0.,0.);
  obs.area = area;
  sm.update(*makeCloud({{1.,0.,0.}}),makePose(0.),obs,std::make_shared<BeamRays>());
  auto saved = sm.snapshot();
  Eigen::Matrix4d C = Eigen::Matrix4d::Identity();
  C(0,3) = .4;
  sm.applyCorrection(C);
  auto moved = sm.popAllKfs(false);
  ASSERT_EQ(moved.size(),1u);
  EXPECT_FALSE(moved.front().obs.trusted);
  EXPECT_FALSE(moved.front().trusted);
  EXPECT_FALSE(moved.front().rays);
  EXPECT_FALSE(moved.front().obs.area);
  sm.restore(saved);
  auto original = sm.popAllKfs(false);
  ASSERT_EQ(original.size(),1u);
  EXPECT_TRUE(original.front().obs.trusted);
  EXPECT_TRUE(original.front().rays);
  EXPECT_EQ(original.front().obs.area,area);
}

// 采集时没过写图门的帧是不可信的, 结算不能替它补发授权。
TEST(SessionMap, KeyframeCarriesObservationIdentity) {
  SessionMap sm;
  sm.configure(cfgKfEveryUpdate(25.0, 0.15, 0));
  sm.reset(makePose(0.0), 1.0);
  obs_ledger::ObservationRef obs;
  obs.id.map_generation = 3;
  obs.id.session_id = 7;
  obs.id.scan_seq = 42;
  obs.trusted = true;
  obs.unit = view_voting::UnitKey{view_voting::VoteUnit::View, 5};
  BeamRays rays;
  BeamRay r;
  r.range = 3.f;
  r.flags = kBeamValid | kBeamCarve;
  rays.rays.push_back(r);
  const auto rp = std::make_shared<const BeamRays>(std::move(rays));
  sm.update(*makeCloud({{1.0, 0.0, 0.0}}), makePose(0.0), obs, rp);
  const auto kfs = sm.popAllKfs(false);
  ASSERT_EQ(kfs.size(), 1u);
  EXPECT_EQ(kfs[0].obs.id.scan_seq, 42u);
  EXPECT_EQ(kfs[0].obs.id.map_generation, 3u);
  EXPECT_EQ(kfs[0].obs.id.session_id, 7u);
  EXPECT_EQ(kfs[0].obs.unit.value, 5u);
  EXPECT_TRUE(kfs[0].trusted);
  EXPECT_EQ(kfs[0].rays.get(), rp.get());
  // 快照与恢复也带着身份
  sm.reset(makePose(0.0), 1.0);
  obs.trusted = false;
  sm.update(*makeCloud({{1.0, 0.0, 0.0}}), makePose(0.0), obs, nullptr);
  const SessionMap::Snapshot snap = sm.snapshot();
  sm.deactivate();
  sm.restore(snap);
  const auto back = sm.popAllKfs(false);
  ASSERT_EQ(back.size(), 1u);
  EXPECT_EQ(back[0].obs.id.scan_seq, 42u);
  EXPECT_FALSE(back[0].trusted);
  // 不给身份的调用方: 没有身份, 不可信 (流水线不走这条路)
  sm.reset(makePose(0.0), 1.0);
  sm.update(*makeCloud({{1.0, 0.0, 0.0}}), makePose(0.0));
  const auto plain = sm.popAllKfs(false);
  ASSERT_EQ(plain.size(), 1u);
  EXPECT_FALSE(plain[0].trusted);
  EXPECT_EQ(plain[0].obs.id.scan_seq, 0u);
  EXPECT_EQ(plain[0].rays, nullptr);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
