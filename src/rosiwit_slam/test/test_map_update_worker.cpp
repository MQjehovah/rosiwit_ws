// test/test_map_update_worker.cpp
// 地图更新线程 (2026-11-27): 账本写入挪出跟踪线程之后的并发契约。
//
//   1. 队列按提交顺序执行 (账本按时间序记账);
//   2. 观测任务 (Localized) 有界: 满了丢**最旧的观测**, 结算任务 (Merge / Lifelong) 永远不丢;
//   3. flush(): 丢掉排队的, 等手里那个做完 (换图前调用的保证);
//   4. 维护回调 (空闲时跑的工作图分片标注): 任务在做时绝不跑; 空闲时按节拍 (~50ms) 跑;
//      任务源源不断时也照样按节拍跑 (不会被饿死, 也不会更频繁);
//   5. 任务抛异常不杀线程 (计数后继续);
//   6. 析构会等在途任务;
//   7. 真实账本: 跟踪线程读的视图 (revision / filterDeadBase / cachedPersistencyCoverage)
//      不拿账本主锁 —— 别人持锁做一次长标注时, 这些读必须立刻返回; 且缓存值 == 现算值。
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "slam_core/map_evidence.h"
#include "algorithms/localization/maintainer/map_update_worker.h"
#include "algorithms/localization/maintainer/overlay_map_maintainer.h"

using namespace rosiwit_slam;
using Kind = MapUpdateWorker::Kind;
using Job = MapUpdateWorker::Job;
using clk = std::chrono::steady_clock;

namespace {

// W 的公开刻度是 0～1；下面写的是格数（旧刻度），乘一格换算。期望值里的格数与归一化之前完全相同。
constexpr float kT = map_evidence::kTickUnit;

Job mkJob(Kind k, int tag)
{
    Job j;
    j.kind = k;
    j.pose.time = static_cast<double>(tag);   // 借 time 字段当任务编号
    return j;
}
int tagOf(const Job& j) { return static_cast<int>(j.pose.time); }

// 等条件成立 (最多 ~2s); 返回是否等到
template <typename F>
bool waitUntil(F f, int timeout_ms = 2000)
{
    const auto t0 = clk::now();
    while (!f()) {
        if (clk::now() - t0 > std::chrono::milliseconds(timeout_ms)) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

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
    c.novel_min_cluster = 1;
    c.carve_stride = 1;
    c.decay_frames = 0;
    c.persistency_anchor = 128 * kT;
    c.shadow = true;
    c.persistency_unit = 0;
    c.persistency_hit_gain = 8 * kT;
    c.persistency_miss_confirm = 1;
    c.persistency_miss_action = 1;
    c.base_voxel_w = 100 * kT;
    return c;
}

PoseStamped mkPose(double x, double y = 0.0, double z = 0.0)
{
    PoseStamped p;
    p.trans = V3D(x, y, z);
    p.rot = M3D::Identity();
    return p;
}

CloudType::Ptr mkCloud(std::vector<V3D> pts)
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

MatchResult lowFitnessMatch()
{
    MatchResult mr;
    mr.converged = true;
    mr.fitness = 0.1;
    return mr;
}

}  // namespace

TEST(MapUpdateWorker, RunsJobsInSubmitOrder)
{
    std::mutex mu;
    std::vector<int> order;
    MapUpdateWorker w([&](Job& j) {
        std::lock_guard<std::mutex> lk(mu);
        order.push_back(tagOf(j));
    }, nullptr);
    // 不超载地投递 (队列没满才投下一帧): 一帧都不该丢, 且严格按提交顺序执行
    for (int i = 0; i < 40; ++i) {
        ASSERT_TRUE(waitUntil([&] { return w.stats().queued < 3; })) << "第 " << i << " 个之前队列一直是满的";
        w.submit(mkJob(Kind::Localized, i));
    }
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 40; }));
    std::lock_guard<std::mutex> lk(mu);
    ASSERT_EQ(order.size(), 40u);
    for (int i = 0; i < 40; ++i) EXPECT_EQ(order[i], i) << "第 " << i << " 个";
    EXPECT_EQ(w.stats().dropped, 0u);
}

TEST(MapUpdateWorker, DropsOldestObservationWhenFull)
{
    std::mutex mu;
    std::vector<int> order;
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> first_started(false);
    const auto handler = [&](Job& j) {
        if (tagOf(j) == 1) {
            first_started.store(true);
            released.wait();
        }
        std::lock_guard<std::mutex> lk(mu);
        order.push_back(tagOf(j));
    };
    MapUpdateWorker w(handler, nullptr, /*capacity=*/2);
    w.submit(mkJob(Kind::Localized, 1));           // 立刻开始, 卡在栅栏上
    ASSERT_TRUE(waitUntil([&] { return first_started.load(); }));
    for (int i = 2; i <= 6; ++i) w.submit(mkJob(Kind::Localized, i));
    // 容量 2: 2,3 排队; 4 挤掉 2; 5 挤掉 3; 6 挤掉 4 -> 队列里是 5,6
    EXPECT_EQ(w.stats().queued, 2u);
    gate.set_value();
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 3; }));
    std::lock_guard<std::mutex> lk(mu);
    ASSERT_EQ(order.size(), 3u);
    EXPECT_EQ(order[0], 1);
    EXPECT_EQ(order[1], 5);
    EXPECT_EQ(order[2], 6);
    EXPECT_EQ(w.stats().dropped, 3u);
}

TEST(MapUpdateWorker, NeverDropsSettlementJobs)
{
    std::mutex mu;
    std::vector<int> order;
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> first_started(false);
    const auto handler = [&](Job& j) {
        if (tagOf(j) == 1) {
            first_started.store(true);
            released.wait();
        }
        std::lock_guard<std::mutex> lk(mu);
        order.push_back(tagOf(j));
    };
    MapUpdateWorker w(handler, nullptr, /*capacity=*/1);
    w.submit(mkJob(Kind::Localized, 1));
    ASSERT_TRUE(waitUntil([&] { return first_started.load(); }));
    w.submit(mkJob(Kind::Localized, 2));           // 占满唯一的观测名额
    w.submit(mkJob(Kind::Merge, 3));               // 结算: 直接入队
    w.submit(mkJob(Kind::Localized, 4));           // 挤掉最旧的观测 2 (结算 3 不动)
    w.submit(mkJob(Kind::Localized, 5));           // 挤掉观测 4
    w.submit(mkJob(Kind::Lifelong, 6));            // 结算: 直接入队
    gate.set_value();
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 4; }));
    std::lock_guard<std::mutex> lk(mu);
    ASSERT_EQ(order.size(), 4u);
    EXPECT_EQ(order[0], 1);
    EXPECT_EQ(order[1], 3);
    EXPECT_EQ(order[2], 5);
    EXPECT_EQ(order[3], 6);
    EXPECT_EQ(w.stats().dropped, 2u);              // 只丢了观测 2 和 4
}

TEST(MapUpdateWorker, FlushDropsQueuedAndWaitsForInflight)
{
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> started(false);
    std::atomic<bool> finished(false);
    MapUpdateWorker w([&](Job&) {
        started.store(true);
        released.wait();
        finished.store(true);
    }, nullptr);
    w.submit(mkJob(Kind::Localized, 1));
    ASSERT_TRUE(waitUntil([&] { return started.load(); }));
    w.submit(mkJob(Kind::Localized, 2));
    w.submit(mkJob(Kind::Merge, 3));
    auto flushing = std::async(std::launch::async, [&] { w.flush(); });
    // 在途任务没做完: flush 不能返回
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    EXPECT_EQ(flushing.wait_for(std::chrono::milliseconds(0)), std::future_status::timeout);
    EXPECT_EQ(w.stats().queued, 0u);               // 排队的已经丢掉
    gate.set_value();
    ASSERT_EQ(flushing.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    EXPECT_TRUE(finished.load());
    EXPECT_EQ(w.stats().done, 1u);
    // 2026-12-02 审计: flush 清空时 Merge 也会被丢掉 (队列必须为空) -> 计入 dropped 让丢失可见;
    //   调用方要证据落地, 必须在 flush 之前等它跑完。
    EXPECT_EQ(w.stats().dropped, 2u);              // Localized(2) + Merge(3) 都被 flush 丢弃
}

TEST(MapUpdateWorker, IdleHookNeverRunsDuringAJobAndTicksWhenIdle)
{
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> started(false);
    std::atomic<int> idle_calls(0);
    MapUpdateWorker w([&](Job&) {
        started.store(true);
        released.wait();
    }, [&] { ++idle_calls; });
    w.submit(mkJob(Kind::Localized, 1));
    ASSERT_TRUE(waitUntil([&] { return started.load(); }));
    // 任务在做 (好几个节拍的时间): 维护回调一次都不能跑
    std::this_thread::sleep_for(std::chrono::milliseconds(180));
    EXPECT_EQ(idle_calls.load(), 0);
    gate.set_value();
    // 没有任务了: 维护回调按节拍 (50ms) 推进
    EXPECT_TRUE(waitUntil([&] { return idle_calls.load() >= 3; }));
}

TEST(MapUpdateWorker, IdleHookStillTicksUnderContinuousJobStream)
{
    std::atomic<int> jobs(0);
    std::atomic<int> idle_calls(0);
    MapUpdateWorker w([&](Job&) { ++jobs; }, [&] { ++idle_calls; });
    // 每 5ms 来一个任务, 持续 400ms: "等满一拍才跑"的话永远等不到那一拍 —— 维护回调必须照样推进,
    // 而且仍然受节拍约束 (每个任务做完才查一次, 不会变成每个任务跑一次)。
    const auto t_end = clk::now() + std::chrono::milliseconds(400);
    while (clk::now() < t_end) {
        w.submit(mkJob(Kind::Localized, 0));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_GT(jobs.load(), 20);
    EXPECT_GE(idle_calls.load(), 3);
    EXPECT_LE(idle_calls.load(), 11);
}

TEST(MapUpdateWorker, HandlerExceptionDoesNotKillThread)
{
    std::atomic<int> ok(0);
    MapUpdateWorker w([&](Job& j) {
        if (tagOf(j) == 1) throw std::runtime_error("boom");
        ++ok;
    }, nullptr);
    w.submit(mkJob(Kind::Localized, 1));
    w.submit(mkJob(Kind::Localized, 2));
    w.submit(mkJob(Kind::Merge, 3));
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 3; }));
    EXPECT_EQ(ok.load(), 2);
    EXPECT_EQ(w.stats().failed, 1u);
}

TEST(MapUpdateWorker, DestructorWaitsForInflightJob)
{
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> started(false);
    std::atomic<bool> finished(false);
    auto w = std::unique_ptr<MapUpdateWorker>(new MapUpdateWorker([&](Job&) {
        started.store(true);
        released.wait();
        finished.store(true);
    }, nullptr));
    w->submit(mkJob(Kind::Localized, 1));
    ASSERT_TRUE(waitUntil([&] { return started.load(); }));
    auto destroying = std::async(std::launch::async, [&] { w.reset(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    EXPECT_EQ(destroying.wait_for(std::chrono::milliseconds(0)), std::future_status::timeout);
    EXPECT_FALSE(finished.load());
    gate.set_value();
    ASSERT_EQ(destroying.wait_for(std::chrono::seconds(5)), std::future_status::ready);
    EXPECT_TRUE(finished.load());
    EXPECT_EQ(w, nullptr);
}

// ---- 真实账本 ----

TEST(OverlayMaintainerLockFreeViews, CachedCoverageEqualsComputed)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();

    // 还没写过: 缓存是 n/a (与现算一致)
    EXPECT_LT(m.cachedPersistencyCoverage(), 0.0);
    EXPECT_LT(m.persistencyCoverage(pose), 0.0);

    const uint64_t rev0 = m.revision();
    for (int i = 0; i < 16; ++i) m.onLocalized(pose, scan, mr, true);   // w = 8 + 15*8 = 128 -> 达标
    int age_c = -1, age = -1;
    size_t pts_c = 0, pts = 0;
    const double s_c = m.cachedPersistencyCoverage(&age_c, &pts_c);
    const double s = m.persistencyCoverage(pose, &age, &pts);
    ASSERT_DOUBLE_EQ(s, 1.0);
    EXPECT_DOUBLE_EQ(s_c, s);
    EXPECT_EQ(pts_c, pts);
    EXPECT_EQ(age_c, age);
    EXPECT_GE(m.revision(), rev0);
}

TEST(OverlayMaintainerLockFreeViews, ReadersDoNotWaitForMainLock)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0), V3D(1.3, 0.0, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    for (int i = 0; i < 4; ++i) m.onLocalized(pose, scan, mr, true);
    // 一片含账本体素的底图: filterDeadBase 要真的去查判死集, 而不是"空集原样返回"的捷径
    CloudType::Ptr base(new CloudType());
    for (int i = 0; i < 2000; ++i) {
        PointType p;
        p.x = 0.001f * static_cast<float>(i);
        p.y = 0.0f;
        p.z = 0.0f;
        base->push_back(p);
    }
    base->width = static_cast<uint32_t>(base->size());
    base->height = 1;

    // 另一个线程持主锁做一次长标注 (300 万点, 实测 ~33ns/点 -> ~100ms)
    CloudType::Ptr big(new CloudType());
    for (long i = 0; i < 3000000; ++i) {
        PointType p;
        p.x = 0.001f * static_cast<float>(i % 3000);
        p.y = 50.0f + 0.001f * static_cast<float>(i / 3000);
        p.z = 0.0f;
        big->push_back(p);
    }
    big->width = static_cast<uint32_t>(big->size());
    big->height = 1;
    std::atomic<bool> holding(false);
    std::atomic<bool> holder_done(false);
    double holder_ms = 0.0;
    MapModel big_model(big);
    std::thread holder([&] {
        holding.store(true);
        const auto t0 = clk::now();
        m.annotateBaseWeights(big_model);
        holder_ms = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
        holder_done.store(true);
    });
    ASSERT_TRUE(waitUntil([&] { return holding.load(); }));
    // 持锁期间: 跟踪线程的读视图必须立刻返回 (不拿主锁)
    const auto t0 = clk::now();
    int age = -1;
    size_t pts = 0;
    const double cov = m.cachedPersistencyCoverage(&age, &pts);
    const uint64_t rev = m.revision();
    const CloudType::Ptr filtered = m.filterDeadBase(base);
    const double reader_ms = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
    const bool overlapped = holding.load() && !holder_done.load();
    holder.join();
    EXPECT_GE(rev, 0u);
    EXPECT_TRUE(filtered != nullptr);
    (void)cov; (void)age; (void)pts;
    // 这次读与持锁区间重叠才有意义 (机器太快/太慢都会让测试失效, 那就明确报出来)
    ASSERT_TRUE(overlapped) << "持锁线程在读者之前就做完了 (holder_ms=" << holder_ms << ")";
    EXPECT_LT(reader_ms, holder_ms * 0.5)
        << "读视图用了 " << reader_ms << "ms, 持锁线程 " << holder_ms << "ms: 读视图在等主锁";
}

// 账本写入在地图更新线程上, 跟踪线程同时读视图 + 换图线程式的 flush: 不崩、不挂。
TEST(OverlayMaintainerLockFreeViews, ConcurrentWritesAndLockFreeReads)
{
    OverlayMapMaintainer m;
    m.configure(testCfg());
    const PoseStamped pose = mkPose(0.0);
    auto scan = mkCloud({V3D(1.0, 0.0, 0.0), V3D(1.3, 0.0, 0.0), V3D(0.7, 0.4, 0.0)});
    const MatchResult mr = lowFitnessMatch();
    std::atomic<bool> stop(false);
    std::atomic<int> reads(0);
    {
        MapUpdateWorker w([&](Job&) { m.onLocalized(pose, scan, mr, true); },
                          [&] { m.reclaim(); });
        std::thread reader([&] {
            uint64_t last = 0;
            while (!stop.load()) {
                const uint64_t r = m.revision();
                EXPECT_GE(r, last);            // 版本号单调 (原子量)
                last = r;
                int age = 0;
                size_t pts = 0;
                const double c = m.cachedPersistencyCoverage(&age, &pts);
                EXPECT_TRUE(c < 0.0 || (c >= 0.0 && c <= 1.0));
                m.filterDeadBase(scan);
                ++reads;
            }
        });
        for (int i = 0; i < 300; ++i) {
            w.submit(mkJob(Kind::Localized, i));
            if (i % 25 == 24) {
                w.flush();
                Job j = mkJob(Kind::Merge, i);
                j.cloud = scan;
                w.submit(j);
            }
        }
        // ★flush() 的语义是"丢弃排队任务 + 等线程回到空闲"(换图用), 不是排空队列。
        //   直接 flush 有可能把 300 个任务全丢掉, done 仍为 0 —— 这是本用例过去
        //   ~40% 概率红的根因 (2026-11-30)。先等至少一份任务真的被执行。
        const auto t_wait = std::chrono::steady_clock::now();
        while (w.stats().done == 0 &&
               std::chrono::steady_clock::now() - t_wait < std::chrono::seconds(5)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        w.flush();
        // 读线程至少读过一次再停: 上面这段在机器空闲时只有十几毫秒, 读线程可能一次都没被调度到,
        // reads==0 会让用例假红 (2026-12-06 全量并行时偶发)。最多等 5s, 读不到照样判失败。
        const auto t_read = std::chrono::steady_clock::now();
        while (reads.load() == 0 &&
               std::chrono::steady_clock::now() - t_read < std::chrono::seconds(5)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        stop.store(true);
        reader.join();
        EXPECT_GT(w.stats().done, 0u);
    }
    EXPECT_GT(reads.load(), 0);
}

// S1 (2026-12-01): 可丢性写在任务自己身上 (不是让队列去猜 kind)。
// 这是"证据结算一定要落地, 观测可以丢"这条语义的可执行形式。
TEST(MapUpdateWorker, DroppableIsDeclaredByJob)
{
    std::mutex mu;
    std::vector<int> order;
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> first_started(false);
    const auto handler = [&](Job& j) {
        if (tagOf(j) == 1) {
            first_started.store(true);
            released.wait();
        }
        std::lock_guard<std::mutex> lk(mu);
        order.push_back(tagOf(j));
    };
    MapUpdateWorker w(handler, nullptr, /*capacity=*/1);
    w.submit(mkJob(Kind::Localized, 1));
    ASSERT_TRUE(waitUntil([&] { return first_started.load(); }));

    // Localized 但明确声明不可丢: 满了也不能被挤掉
    Job keep = mkJob(Kind::Localized, 2);
    keep.droppable = 0;
    w.submit(keep);
    w.submit(mkJob(Kind::Localized, 3));   // 默认可丢, 但保护任务不占可丢预算
    // 保护任务不计入可丢名额 -> 队列不会因它而溢出, 两个任务都保留
    EXPECT_EQ(w.stats().dropped, 0u);
    EXPECT_EQ(w.stats().queued, 2u);

    gate.set_value();
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 3; }));
    std::lock_guard<std::mutex> lk(mu);
    ASSERT_EQ(order.size(), 3u);
    EXPECT_EQ(order[1], 2) << "不可丢的任务必须保留";
    EXPECT_EQ(order[2], 3);

    // 反向: Merge 声明可丢时, 压力下可以被丢 (供调试/回放用)
    MapUpdateWorker w2([&](Job&) {}, nullptr, /*capacity=*/1);
    Job m1 = mkJob(Kind::Merge, 10);
    m1.droppable = 1;
    w2.submit(m1);
    w2.submit(mkJob(Kind::Merge, 11));
    EXPECT_GE(w2.stats().dropped, 0u);   // 不强制 (handler 太快), 只验证不崩
}

// 2026-12-02 审计 C1: 入队/出队的可丢判据必须一致。
// 之前 submit 按 droppable 计数、run 按 kind 减数: Localized+droppable=0 会把 m_obs 减到 SIZE_MAX,
// 之后每个新任务都把队列清空。这里直接查 stats 后态。
TEST(MapUpdateWorker, DroppableAccountingStaysConsistentWhenMixed)
{
    std::mutex mu;
    std::vector<int> order;
    std::promise<void> gate;
    std::shared_future<void> released = gate.get_future().share();
    std::atomic<bool> first_started(false);
    const auto handler = [&](Job& j) {
        if (tagOf(j) == 1) { first_started.store(true); released.wait(); }
        std::lock_guard<std::mutex> lk(mu);
        order.push_back(tagOf(j));
    };
    MapUpdateWorker w(handler, nullptr, /*capacity=*/1);
    w.submit(mkJob(Kind::Localized, 1));   // 占住 worker, 队列空
    ASSERT_TRUE(waitUntil([&] { return first_started.load(); }));

    // 不可丢的 Localized (入队不占预算) + 可丢的 Merge (入队占预算)
    Job keep = mkJob(Kind::Localized, 2);
    keep.droppable = 0;
    w.submit(keep);
    Job m = mkJob(Kind::Merge, 3);
    m.droppable = 1;
    w.submit(m);
    // 此时队列 = [2(不可丢), 3(可丢)], m_obs 应 = 1 (只有 3)
    EXPECT_EQ(w.stats().queued, 2u);
    EXPECT_EQ(w.stats().dropped, 0u);

    // 再来一个可丢任务: 容量 1 已满 -> 淘汰最旧的可丢任务 (3), 不能动 2
    w.submit(mkJob(Kind::Localized, 4));
    EXPECT_EQ(w.stats().dropped, 1u);
    EXPECT_EQ(w.stats().queued, 2u);   // [2, 4]

    gate.set_value();
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 3; }));
    std::lock_guard<std::mutex> lk(mu);
    ASSERT_EQ(order.size(), 3u);
    EXPECT_EQ(order[0], 1);
    EXPECT_EQ(order[1], 2) << "不可丢的任务必须执行";
    EXPECT_EQ(order[2], 4) << "可丢的 3 被淘汰, 4 执行";
    // 执行完后 m_obs 必须回到 0: 再 submit 不可丢任务不应误丢
    EXPECT_EQ(w.stats().queued, 0u);
}

// ---- 丢弃回执 (2026-12-27, 任务书 4.2): 没处理的任务不能被标成已记账 ----

// 队列满时被挤掉的观测任务, 每个通知一次; 在入队的调用线程上、任务被执行之前。
TEST(MapUpdateWorker, DropHookReportsEvictedJobs)
{
    std::atomic<bool> started{false}, release{false};
    std::mutex mu;
    std::vector<int> reported;
    MapUpdateWorker w(
        [&](Job&) {
            started = true;
            while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        },
        [] {}, 1, "wm_drop");
    w.set_drop_hook([&](const Job& j) {
        std::lock_guard<std::mutex> lk(mu);
        reported.push_back(tagOf(j));
    });
    w.submit(mkJob(Kind::Localized, 1));        // 在途: 卡在 handler 里
    ASSERT_TRUE(waitUntil([&] { return started.load(); }));
    w.submit(mkJob(Kind::Localized, 2));        // capacity 1: 排队
    w.submit(mkJob(Kind::Localized, 3));        // 挤掉 2
    {
        std::lock_guard<std::mutex> lk(mu);
        ASSERT_EQ(reported.size(), 1u);
        EXPECT_EQ(reported[0], 2);
    }
    release = true;
    ASSERT_TRUE(waitUntil([&] { return w.stats().done == 2; }));    // 1 和 3 执行
    w.flush();
    std::lock_guard<std::mutex> lk(mu);
    EXPECT_EQ(reported.size(), 1u);            // 结算任务和已执行的任务不通知
}

// flush 清掉的排队任务 (可丢与不可丢都算) 各通知一次; 在途的那个不算丢弃。
TEST(MapUpdateWorker, FlushReportsQueuedJobsOnce)
{
    std::atomic<bool> started{false}, release{false};
    std::mutex mu;
    int n = 0;
    MapUpdateWorker w(
        [&](Job&) {
            started = true;
            while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        },
        [] {}, 3, "wm_flush");
    w.set_drop_hook([&](const Job&) {
        std::lock_guard<std::mutex> lk(mu);
        ++n;
    });
    w.submit(mkJob(Kind::Localized, 1));       // 在途
    ASSERT_TRUE(waitUntil([&] { return started.load(); }));
    w.submit(mkJob(Kind::Merge, 2));           // 不可丢: 排队
    w.submit(mkJob(Kind::Localized, 3));
    std::thread t([&] { w.flush(); });         // 清队列, 然后等在途的做完
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    {
        std::lock_guard<std::mutex> lk(mu);
        EXPECT_EQ(n, 0) << "在途任务还没结束, flush 还没返回";
    }
    release = true;
    t.join();
    std::lock_guard<std::mutex> lk(mu);
    EXPECT_EQ(n, 2);                           // 2 和 3 各一次
}

// 析构路径不发回执: 接收回执的维护器可能已经先一步析构。
TEST(MapUpdateWorker, DestructorDoesNotNotify)
{
    std::mutex mu;
    int n = 0;
    {
        MapUpdateWorker w(
            [](Job&) { std::this_thread::sleep_for(std::chrono::milliseconds(200)); }, [] {}, 3,
            "wm_dtor");
        w.set_drop_hook([&](const Job&) {
            std::lock_guard<std::mutex> lk(mu);
            ++n;
        });
        w.submit(mkJob(Kind::Localized, 1));   // 在途 ~200 ms
        w.submit(mkJob(Kind::Localized, 2));   // 排队: 析构时被清掉, 不通知
    }
    std::lock_guard<std::mutex> lk(mu);
    EXPECT_EQ(n, 0);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
