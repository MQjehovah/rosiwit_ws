// test/test_voxel_trace.cpp
//
// 指定体素逐项追踪的契约（任务书 7.3；2026-12-27，W / V 升级的回放工具）：
// 默认关着时什么都不打；一行带全部字段；每次观测有界（最多 64 条，超出只记一条 truncated）；最多 16 个体素。
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "algorithms/localization/maintainer/voxel_trace.h"

using namespace rosiwit_slam::voxel_trace;

TEST(VoxelTrace, DisabledByDefaultRecordsNothing) {
    VoxelTrace t;
    std::vector<std::string> lines;
    t.setSink([&](const std::string& s) { lines.push_back(s); });
    Event e;
    e.kind = "hit";
    e.vk = 7;
    e.w_before = 0.5f;
    e.w_after = 0.6f;
    t.record(e);
    EXPECT_FALSE(t.enabled());
    EXPECT_FALSE(t.watching(7));
    EXPECT_TRUE(lines.empty());
}

TEST(VoxelTrace, FormatCarriesEveryField) {
    Event e;
    e.kind = "voxel";
    e.vk = 42;
    e.sid = 3;
    e.unit = 11;
    e.visit = 5;
    e.block_x = 2;
    e.block_y = -1;
    e.map_gen = 1;
    e.session = 2;
    e.sensor = 3;
    e.scan_seq = 4;
    e.stamp = 12.5;
    e.trusted = true;
    e.label = "FREE";
    e.lateral = 0.03f;
    e.along = 2.5f;
    e.ticks = -6;
    e.w_before = 0.5f;
    e.w_after = 0.25f;
    e.v_before = 0.25f;
    e.v_after = 0.25f;
    e.state_before = 0x20;
    e.state_after = 0x30;
    e.promoted_before = true;
    e.promoted_after = false;
    e.rev_before = 9;
    e.rev_after = 10;
    e.save_before = 20;
    e.save_after = 21;
    e.reason = "dead_after";
    const std::string s = VoxelTrace::format(e);
    const char* frags[] = {"[trace] kind=voxel", "vk=42", "sid=3", "unit=11", "visit=5", "block=2,-1",
                           "obs=1/2/3/4@12.500", "trusted=1", "label=FREE", "d=0.030", "s=2.500", "ticks=-6",
                           "w=0.5000->0.2500", "v=0.2500->0.2500", "state=0x20->0x30", "promoted=1->0",
                           "rev=9->10", "save=20->21", "reason=dead_after"};
    for (const char* frag : frags) EXPECT_NE(s.find(frag), std::string::npos) << frag << " not in: " << s;
    // 没有的字段打成 - (投影距离)
    Event h;
    h.kind = "hit";
    h.vk = 1;
    h.label = "HIT";
    h.ticks = 8;
    h.w_before = 0.5f;
    h.w_after = 0.6f;
    const std::string hs = VoxelTrace::format(h);
    EXPECT_NE(hs.find("d=-"), std::string::npos);
    EXPECT_NE(hs.find("s=-"), std::string::npos);
    EXPECT_EQ(hs.find("visit="), std::string::npos) << "非观测行不带访问号";
}

TEST(VoxelTrace, RejectedEventHasReasonAndIdentity) {
    Event e;
    e.kind = "rejected";
    e.map_gen = 1;
    e.session = 1;
    e.sensor = 0;
    e.scan_seq = 9;
    e.stamp = 3.0;
    e.trusted = false;
    e.reason = "duplicate";
    const std::string s = VoxelTrace::format(e);
    EXPECT_NE(s.find("kind=rejected"), std::string::npos);
    EXPECT_NE(s.find("obs=1/1/0/9@3.000 trusted=0"), std::string::npos);
    EXPECT_NE(s.find("reason=duplicate"), std::string::npos);
}

TEST(VoxelTrace, BoundedPerObservation) {
    VoxelTrace t;
    std::vector<std::string> lines;
    t.setSink([&](const std::string& s) { lines.push_back(s); });
    t.setKeys({1, 2, 2, 3});
    ASSERT_EQ(t.keys().size(), 3u) << "重复的体素只算一个";
    EXPECT_TRUE(t.watching(3));
    EXPECT_FALSE(t.watching(4));
    t.beginObservation();
    Event e;
    e.kind = "evidence";
    e.vk = 1;
    for (int i = 0; i < 100; ++i) t.record(e);
    EXPECT_EQ(lines.size(), static_cast<size_t>(VoxelTrace::kMaxLinesPerObs) + 1u) << "64 条 + 一条 truncated";
    EXPECT_NE(lines.back().find("truncated"), std::string::npos);
    EXPECT_EQ(t.truncated(), 100 - VoxelTrace::kMaxLinesPerObs);
    t.beginObservation();                        // 新的一次观测: 预算重新起算
    t.record(e);
    EXPECT_EQ(lines.size(), static_cast<size_t>(VoxelTrace::kMaxLinesPerObs) + 2u);
    EXPECT_EQ(t.lines(), 1);
    EXPECT_EQ(t.truncated(), 0);
}

TEST(VoxelTrace, AtMostSixteenVoxels) {
    VoxelTrace t;
    std::vector<int64_t> keys;
    for (int64_t i = 1; i <= 20; ++i) keys.push_back(i);
    t.setKeys(keys);
    EXPECT_EQ(t.keys().size(), static_cast<size_t>(VoxelTrace::kMaxVoxels));
    EXPECT_TRUE(t.watching(16));
    EXPECT_FALSE(t.watching(17));
    t.setKeys({});
    EXPECT_FALSE(t.enabled());
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
