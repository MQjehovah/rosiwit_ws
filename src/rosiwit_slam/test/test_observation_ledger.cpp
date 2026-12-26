// test/test_observation_ledger.cpp
//
// 观测台账的契约（任务书 4.2；持久工作图设计 6.2；W05）：
//   每帧扫描有唯一身份；同一观测只记一次（已入队、已聚合、已提交的再投都是重复）；
//   队列丢弃要有回执，被丢弃且采集时受信的观测最多补交一次；采集时没有通过准入的不能补交；
//   记录有界，用水位表示“比它早的观测都已处理完”。
#include <gtest/gtest.h>

#include <cstdint>
#include <thread>
#include <vector>

#include "algorithms/localization/maintainer/observation_ledger.h"

using namespace rosiwit_slam::obs_ledger;
using rosiwit_slam::view_voting::UnitKey;
using rosiwit_slam::view_voting::VoteUnit;

namespace {
ObservationRef ref(uint32_t seq, bool trusted = true, uint64_t gen = 1) {
    ObservationRef o;
    o.id.map_generation = gen;
    o.id.session_id = 1;
    o.id.sensor_id = 0;
    o.id.scan_seq = seq;
    o.stamp = 100.0 + 0.1 * seq;
    o.unit = UnitKey{VoteUnit::View, 1};
    o.trusted = trusted;
    return o;
}
ObservationLedger ready() {
    ObservationLedger l;
    l.reset(1, 1);
    return l;
}
}

TEST(ObservationLedger, FirstTrustedSubmitIsAcceptedAndResubmitIsDuplicate) {
    auto l = ready();
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    EXPECT_EQ(l.state(ref(1).id), ObsState::Enqueued);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
}

TEST(ObservationLedger, CountedObservationsAreNeverCountedTwice) {
    auto l = ready();
    l.submit(ref(1));
    l.noteAggregated(ref(1).id);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
    l.noteCommitted(ref(1).id);
    EXPECT_EQ(l.state(ref(1).id), ObsState::Committed);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
}

TEST(ObservationLedger, DroppedTrustedObservationCanBeResubmittedOnce) {
    auto l = ready();
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    l.noteDropped(ref(1).id);
    EXPECT_EQ(l.state(ref(1).id), ObsState::VoidDropped);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
}

TEST(ObservationLedger, UntrustedObservationIsNeverAdmitted) {
    auto l = ready();
    EXPECT_EQ(l.submit(ref(1, false)), SubmitResult::VoidUntrusted);
    EXPECT_EQ(l.submit(ref(2, false)), SubmitResult::VoidUntrusted);
    l.noteDropped(ref(3).id);
    EXPECT_EQ(l.submit(ref(3, false)), SubmitResult::VoidUntrusted);
    EXPECT_EQ(l.submit(ref(3)), SubmitResult::Accepted);     // 没有记录、受信、在水位内
}

TEST(ObservationLedger, LateObservationBeyondWatermarkIsVoid) {
    auto l = ready();
    for (uint32_t s = 1; s <= 5000; ++s) {
        EXPECT_EQ(l.submit(ref(s)), SubmitResult::Accepted) << "seq=" << s;
        l.noteCommitted(ref(s).id);
    }
    EXPECT_LE(l.size(), ObservationLedger::kMaxRecords);
    EXPECT_GT(l.watermark(), 0u);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::VoidBeyondWatermark);     // 记录已被清掉, 且在水位之下
}

TEST(ObservationLedger, StaleGenerationIsVoid) {
    auto l = ready();
    l.reset(2, 1);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::VoidStaleGeneration);
    EXPECT_EQ(l.submit(ref(1, true, 2)), SubmitResult::Accepted);
}

TEST(ObservationLedger, ResetForgetsHistory) {
    auto l = ready();
    l.submit(ref(1));
    l.noteCommitted(ref(1).id);
    l.reset(1, 1);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    EXPECT_EQ(l.watermark(), 0u);
}

TEST(ObservationLedger, DroppedNoticeFromAnotherThreadIsSafe) {
    auto l = ready();
    std::thread t([&l] {
        for (uint32_t s = 100000; s < 102000; ++s) l.noteDropped(ref(s).id);
    });
    for (uint32_t s = 1; s <= 2000; ++s) {
        l.submit(ref(s));
        l.noteCommitted(ref(s).id);
    }
    t.join();
    EXPECT_LE(l.size(), ObservationLedger::kMaxRecords);
}

// 已处理水位: 在途的观测把它压在自己的序号之前; 全部提交后追到最新序号。
TEST(ObservationLedger, SettledWatermarkWaitsForInFlightObservations) {
    auto l = ready();
    EXPECT_EQ(l.settledWatermark(), 0u);
    for (uint32_t s = 1; s <= 3; ++s) EXPECT_EQ(l.submit(ref(s)), SubmitResult::Accepted);
    EXPECT_EQ(l.settledWatermark(), 0u);          // 1 还在途
    l.noteCommitted(ref(1).id);
    l.noteCommitted(ref(2).id);
    EXPECT_EQ(l.settledWatermark(), 2u);          // 3 还在途
    l.noteCommitted(ref(3).id);
    EXPECT_EQ(l.settledWatermark(), 3u);
}

// 被丢弃的观测可以数出来: 一个单位的序号区间里有它, 证据就不完整。
TEST(ObservationLedger, CountDroppedInRange) {
    auto l = ready();
    l.submit(ref(5));
    l.noteDropped(ref(5).id);
    l.submit(ref(6));
    l.noteDropped(ref(7).id);                     // 从未入队的观测也会留下丢弃记录
    EXPECT_EQ(l.countDropped(4, 8), 2u);
    EXPECT_EQ(l.countDropped(6, 6), 0u);
    l.submit(ref(5));                             // 受信的补交一次: 不再算被丢弃
    EXPECT_EQ(l.countDropped(4, 8), 1u);
}

// catkin_add_gtest (melodic) 不链 gtest_main: 自带 main, 与其它在 catkin 下登记的核心测试一致。
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
