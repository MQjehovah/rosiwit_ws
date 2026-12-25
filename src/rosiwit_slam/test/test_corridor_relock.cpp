// test/test_corridor_relock.cpp
// 长走廊沿轴重锁: 几何口径、任务生命周期与栅格键 (2026-12-25 L01/L02/L03/L09).
#include <gtest/gtest.h>

#include <cmath>

#include "algorithms/localization/corridor_relock.h"

using namespace rosiwit_slam;

namespace {

PoseStamped makePose(double x, double y, double yaw_deg = 0.0) {
    PoseStamped p;
    p.time = 0.0;
    p.trans = Eigen::Vector3d(x, y, 0.0);
    p.rot = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ())
                .toRotationMatrix();
    return p;
}

}  // namespace

TEST(CorridorRelock, CellKeyHandlesNegativeIndicesWithoutUB) {
    const int64_t k00 = corridorRelockCellKey(0, 0);
    const int64_t kneg = corridorRelockCellKey(-1, -1);
    const int64_t kpp = corridorRelockCellKey(1, 1);
    const int64_t kmix = corridorRelockCellKey(-1, 1);
    EXPECT_NE(k00, kneg);
    EXPECT_NE(k00, kpp);
    EXPECT_NE(kneg, kmix);
    // 与 uint32 组合的参考值一致 (不是依赖 UB 的有符号左移).
    const int64_t ref = (static_cast<uint64_t>(static_cast<uint32_t>(-1)) << 32) |
                        static_cast<uint32_t>(-1);
    EXPECT_EQ(kneg, ref);
}

TEST(CorridorRelock, GeometryIsInvariantToMapOrigin) {
    const Eigen::Vector3d weak(1.0, 0.0, 0.0);
    for (double x : {0.0, 350.0, -350.0}) {
        const PoseStamped guess = makePose(x, 0.0, 0.0);
        PoseStamped refined = makePose(x + 0.5, 0.0, 1.0);
        const CorridorRelockGeometry g =
            decomposeCorridorRelock(guess, refined, weak);
        ASSERT_TRUE(g.valid);
        EXPECT_NEAR(g.along, 0.5, 1e-9);
        EXPECT_NEAR(g.lateral, 0.0, 1e-9);
        EXPECT_NEAR(g.vertical, 0.0, 1e-9);
        EXPECT_NEAR(g.yaw_deg, 1.0, 1e-9);
        EXPECT_NEAR(g.tilt_deg, 0.0, 1e-9);
        EXPECT_TRUE(corridorRelockGeometryOk(g, CorridorRelockConfig{}));
    }
}

TEST(CorridorRelock, GeometryRejectsLateralVerticalAndTilt) {
    const Eigen::Vector3d weak(1.0, 0.0, 0.0);
    const PoseStamped guess = makePose(0.0, 0.0);
    CorridorRelockConfig cfg;

    PoseStamped lateral = makePose(0.5, 2.0);
    auto g = decomposeCorridorRelock(guess, lateral, weak);
    EXPECT_GT(g.lateral, 1.0);
    EXPECT_FALSE(corridorRelockGeometryOk(g, cfg));

    PoseStamped vertical = makePose(0.5, 0.0);
    vertical.trans.z() = 1.0;
    g = decomposeCorridorRelock(guess, vertical, weak);
    EXPECT_GT(g.vertical, 0.5);
    EXPECT_FALSE(corridorRelockGeometryOk(g, cfg));

    PoseStamped tilt = makePose(0.5, 0.0);
    tilt.rot = (Eigen::AngleAxisd(20.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
    g = decomposeCorridorRelock(guess, tilt, weak);
    EXPECT_GT(g.tilt_deg, 10.0);
    EXPECT_FALSE(corridorRelockGeometryOk(g, cfg));
}

TEST(CorridorRelock, SubmitDueResetsPerCorridorSegment) {
    CorridorRelockConfig cfg;
    cfg.period_s = 3.0;
    cfg.min_travel_m = 2.0;
    const double now = 100.0;
    // 新段首次: 没有上一段提交时间/里程.
    EXPECT_TRUE(corridorRelockSubmitDue(now, 3.0, -1.0e9, 0.0, cfg));
    // 同段内: 频率限制仍生效.
    EXPECT_FALSE(corridorRelockSubmitDue(now, 3.0, now, 3.0, cfg));
    // 普通退出后旧里程被清: 下一段 3m 可提交.
    EXPECT_TRUE(corridorRelockSubmitDue(now + 4.0, 3.0, -1.0e9, 0.0, cfg));
}

TEST(CorridorRelock, ResultCurrentChecksEpochPoseVersionAndAge) {
    CorridorRelockResult r;
    r.ok = true;
    r.peak_ok = true;
    r.generation = 7;
    r.corridor_epoch = 3;
    r.pose_version = 5;
    r.stamp = 10.0;
    EXPECT_TRUE(corridorRelockResultCurrent(r, 3, 5, 7, 11.0, 2.0));
    EXPECT_FALSE(corridorRelockResultCurrent(r, 4, 5, 7, 11.0, 2.0))
        << "退出走廊后旧段结果必须失效";
    EXPECT_FALSE(corridorRelockResultCurrent(r, 3, 6, 7, 11.0, 2.0))
        << "人工设位/其它重锚后旧位姿参考必须失效";
    EXPECT_FALSE(corridorRelockResultCurrent(r, 3, 5, 8, 11.0, 2.0))
        << "换图后旧结果必须失效";
    EXPECT_FALSE(corridorRelockResultCurrent(r, 3, 5, 7, 13.0, 2.0))
        << "超时结果必须失效";
}

TEST(CorridorRelock, CancelDropsPendingAndResult) {
    CorridorRelockWorker w(nullptr, ScanMatcherConfig{}, CorridorRelockConfig{});
    w.start();
    CorridorRelockJob job;
    job.scan.reset(new CloudType());
    job.target.reset(new CloudType());
    PointType p{};
    p.x = 1.0f;
    p.y = 0.0f;
    p.z = 0.0f;
    job.scan->push_back(p);
    job.target->push_back(p);
    job.guess = makePose(0.0, 0.0);
    EXPECT_TRUE(w.submit(job));
    w.cancel();
    CorridorRelockResult r;
    EXPECT_FALSE(w.take(r));
    w.stop();
}
