// 后台线程的优先级 (2026-12-05)
//
// 背景 (14004361): 整机 8 核过载时, 栅格重建 / 后端优化 / 发布这些后台线程与跑
// 激光-惯性里程计的跟踪线程平权。跟踪线程被拖到每秒只处理 28 个 IMU, 输入队列打满,
// 里程计发散。约定: 后台线程创建时必须降优先级 (nice 调高), 并在 OS 里有名字
// (设备上按线程看 CPU 时认得出谁是谁)。这里从 /proc 读回真实的线程名和 nice。
#include <gtest/gtest.h>

#include <memory>
#include <thread>

#include "slam_core/slam_pipeline.h"
#include "algorithms/pcd_map_manager/pcd_map_manager.h"
#include "rosiwit_common/thread.hpp"
#include "thread_probe.h"

using namespace rosiwit_slam;

namespace {

PointType mkPt(float x, float y, float z) {
    PointType p;
    p.x = x; p.y = y; p.z = z;
    return p;
}

}  // namespace

// 栅格工作线程: 最重的一档 (扩展建图每秒对整张旧图做射线/联合)
TEST(ThreadPriority, GridWorkerIsNamedAndRunsAtHeavyBackgroundPriority) {
    PcdMapManager mgr;
    ASSERT_TRUE(mgr.init("nonexistent.yaml"));
    KeyFrame kf;
    kf.cloud.reset(new CloudType());
    for (float y = -3.0f; y <= 3.0f; y += 0.05f) kf.cloud->push_back(mkPt(2.0f, y, 0.6f));
    kf.pose.trans = V3D::Zero();
    ASSERT_TRUE(mgr.addSubMap(kf));
    ASSERT_TRUE(mgr.requestRealtimeGrid(0.05));
    std::shared_ptr<const GridInfo> snap;
    for (int i = 0; i < 2000 && !snap; ++i) {
        mgr.pollRealtimeGrid(snap);
        if (!snap) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_NE(snap, nullptr);                        // 干完一轮: 线程一定已经启动

    const auto info = thread_probe::waitForNice("slam_grid", rosiwit_common::kNiceHeavyBackground);
    EXPECT_TRUE(info.found) << "没有名为 slam_grid 的线程";
    EXPECT_EQ(info.nice, rosiwit_common::kNiceHeavyBackground);
}

// 后端两条线程 (关键帧入图/优化, 回环检测): 后台一档
TEST(ThreadPriority, BackendThreadsRunAtBackgroundPriority) {
    auto worker = std::make_shared<BackendWorker>(nullptr, nullptr, nullptr, nullptr);
    worker->start();
    const auto main_info = thread_probe::waitForNice("slam_be", rosiwit_common::kNiceBackground);
    const auto loop_info = thread_probe::waitForNice("slam_be_loop", rosiwit_common::kNiceBackground);
    worker->stopAsync();

    EXPECT_TRUE(main_info.found) << "没有名为 slam_be 的线程";
    EXPECT_TRUE(loop_info.found) << "没有名为 slam_be_loop 的线程";
    EXPECT_EQ(main_info.nice, rosiwit_common::kNiceBackground);
    EXPECT_EQ(loop_info.nice, rosiwit_common::kNiceBackground);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
