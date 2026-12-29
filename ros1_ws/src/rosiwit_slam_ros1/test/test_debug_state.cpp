// /slam/debug/state 顶层文档的组装 (接口层提供的部分 + 核心给的整块)
//
// 2026-12-06: 取代 /slam/debug/loc_stats。带格式的 JSON, 人可读; 结构见
// docs/superpowers/specs/2026-12-06-slam-debug-state-design.md。
#include <gtest/gtest.h>

#include <string>

#include "debug_state.h"
#include "engine/debug_json_cache.h"
#include "slam_core/debug_json.h"

using namespace rosiwit_slam_ros1;
using rosiwit_slam::reindentJson;

namespace {

void expectContains(const std::string& js, const std::string& needle) {
    EXPECT_NE(js.find(needle), std::string::npos) << "缺: " << needle << "\n实际输出:\n" << js;
}

DebugStateInputs minimal() {
    DebugStateInputs in;
    in.stamp = 1796487345.596;
    in.mode = "localization";
    in.core_json = R"({"localization":{"status":"LOCALIZED"},"mapping":{}})";
    return in;
}

}  // namespace

TEST(DebugState, MinimalDocumentIsExact) {
    const std::string js = buildDebugStateJson(minimal());
    EXPECT_EQ(js,
        "{\n"
        "  \"stamp\": 1796487345.596,\n"
        "  \"mode\": \"localization\",\n"
        "  \"map\": \"\",\n"
        "  \"features\": {\n"
        "    \"elevator_2d\": \"none\",\n"
        "    \"absolute\": false,\n"
        "    \"visual_odom\": false\n"
        "  },\n"
        "  \"localization\": {\n"
        "    \"status\": \"LOCALIZED\"\n"
        "  },\n"
        "  \"mapping\": {}\n"
        "}");
}

TEST(DebugState, CoreMembersAreSplicedAtTheRightIndentation) {
    DebugStateInputs in = minimal();
    in.core_json =
        "{\n"
        "  \"localization\": {\n"
        "    \"status\": \"INIT\",\n"
        "    \"switches\": {\n"
        "      \"self_update\": true\n"
        "    }\n"
        "  },\n"
        "  \"mapping\": {\n"
        "    \"keyframes\": 3\n"
        "  }\n"
        "}";
    const std::string js = buildDebugStateJson(in);
    expectContains(js, "\"localization\": {\n    \"status\": \"INIT\",\n    \"switches\": {\n      \"self_update\": true\n    }\n  },\n  \"mapping\": {\n    \"keyframes\": 3\n  }\n}");
    std::string re;
    EXPECT_TRUE(reindentJson(js, 0, false, re)) << js;      // 整体仍是合法 JSON
}

TEST(DebugState, TrackingSectionIsIncludedWhenKnown) {
    DebugStateInputs in = minimal();
    in.have_tracking = true;
    in.tracking_capacity = 512;
    in.tracking.dropped = 12;
    in.tracking.pending = 512;
    in.tracking.peak = 512;
    in.tracking.wait_ms_max = 610.5;
    in.tracking.wait_ms_sum = 802.26;
    in.tracking.busy_ms_max = 18.0;
    in.tracking.busy_ms_sum = 220.0;
    in.tracking.cpu_ms = 95.5;
    in.tracking.imu = 28;
    in.tracking.lidar = 1;
    in.tracking_overloaded = true;
    const std::string js = buildDebugStateJson(in);
    expectContains(js, "\"tracking\": {\n    \"overloaded\": true,\n    \"dropped_frames\": 12,\n    \"backlog\": 512,\n    \"backlog_capacity\": 512,\n    \"backlog_peak\": 512,\n    \"core_lock_wait_ms\": 802.26,\n    \"core_lock_wait_ms_max\": 610.5,\n    \"busy_ms\": 220,\n    \"busy_ms_max\": 18,\n    \"cpu_ms\": 95.5,\n    \"imu_processed\": 28,\n    \"lidar_processed\": 1\n  },");
}

TEST(DebugState, TrackingSectionIsOmittedWhenUnknown) {
    const std::string js = buildDebugStateJson(minimal());
    EXPECT_EQ(js.find("\"tracking\""), std::string::npos) << js;
}

TEST(DebugState, FeaturesAndMapAreReported) {
    DebugStateInputs in = minimal();
    in.map = "1122 \"终版\"";
    in.elevator_2d = "amcl";
    in.absolute = true;
    in.visual_odom = true;
    const std::string js = buildDebugStateJson(in);
    expectContains(js, "\"map\": \"1122 \\\"终版\\\"\"");
    expectContains(js, "\"elevator_2d\": \"amcl\"");
    expectContains(js, "\"absolute\": true");
    expectContains(js, "\"visual_odom\": true");
}

TEST(DebugState, ConfigSectionTellsWhatIsInEffect) {
    DebugStateInputs in = minimal();
    in.factory_config = "/opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml";
    in.site_config_location = "/opt/xzrobot/config/rosiwit_slam";
    in.site.state = SiteConfigReport::State::Applied;
    in.site.path = "/opt/xzrobot/config/rosiwit_slam/config.json";
    in.site.applied = 15;
    in.site.unknownKeys = {"localization.matchr"};
    in.site.rejected = {"localization.corridor.enabled: expected bool, got scalar '1' (factory value kept)"};
    in.site.ignored = {"/opt/xzrobot/config/rosiwit_slam/config.yml"};
    in.effective_config = "/dev/shm/rosiwit_slam/config.effective.5576.yaml";
    const std::string js = buildDebugStateJson(in);
    expectContains(js,
        "\"config\": {\n"
        "    \"factory_defaults\": \"/opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml\",\n"
        "    \"site_config_location\": \"/opt/xzrobot/config/rosiwit_slam\",\n"
        "    \"site_state\": \"applied\",\n"
        "    \"site_file\": \"/opt/xzrobot/config/rosiwit_slam/config.json\",\n"
        "    \"overrides_applied\": 15,\n"
        "    \"unknown_keys\": [\n"
        "      \"localization.matchr\"\n"
        "    ],\n"
        "    \"rejected_keys\": [\n"
        "      \"localization.corridor.enabled: expected bool, got scalar '1' (factory value kept)\"\n"
        "    ],\n"
        "    \"ignored_files\": [\n"
        "      \"/opt/xzrobot/config/rosiwit_slam/config.yml\"\n"
        "    ],\n"
        "    \"effective_config\": \"/dev/shm/rosiwit_slam/config.effective.5576.yaml\"\n"
        "  },");
}

TEST(DebugState, InvalidSiteConfigIsVisible) {
    DebugStateInputs in = minimal();
    in.site.state = SiteConfigReport::State::Invalid;
    in.site.path = "/opt/xzrobot/config/rosiwit_slam/config.json";
    in.site.error = "yaml-cpp: bad tag";
    const std::string js = buildDebugStateJson(in);
    expectContains(js, "\"site_state\": \"invalid\"");
    expectContains(js, "\"error\": \"yaml-cpp: bad tag\"");
    EXPECT_EQ(js.find("unknown_keys"), std::string::npos) << js;   // 没有的列表不占地方
}

TEST(DebugState, BrokenCoreJsonDoesNotBreakTheDocument) {
    DebugStateInputs in = minimal();
    in.core_json = "{not json";
    const std::string js = buildDebugStateJson(in);
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;      // 顶层仍然合法
    expectContains(js, "\"core_error\": \"unparseable stats from core\"");
}

TEST(DebugState, EmptyCoreJsonStillGivesAValidDocument) {
    DebugStateInputs in = minimal();
    in.core_json = "";
    const std::string js = buildDebugStateJson(in);
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;
    EXPECT_EQ(js.find("core_error"), std::string::npos) << js;
}

TEST(DebugState, ModeCanBeEmpty) {
    DebugStateInputs in = minimal();
    in.mode = "";
    const std::string js = buildDebugStateJson(in);
    expectContains(js, "\"mode\": \"\"");
}

TEST(DebugState, BusyCoreKeepsLastLocalizationSnapshot) {
    std::string cache;
    const std::string fresh = R"({"localization":{"status":"LOCALIZED"},"mapping":{}})";
    EXPECT_EQ(keepLastCoreDebugJson(cache, fresh), fresh);

    DebugStateInputs in = minimal();
    in.core_json = keepLastCoreDebugJson(cache, "");   // try_to_lock 失败
    const std::string js = buildDebugStateJson(in);
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;
    expectContains(js, "\"localization\": {\n    \"status\": \"LOCALIZED\"\n  }");
    EXPECT_EQ(js.find("core_error"), std::string::npos) << js;
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
