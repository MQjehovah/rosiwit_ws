// LocalizationPipeline::debugStatsJson() 的人可读 JSON (/slam/debug/state 的 localization 段)
//
// 2026-12-06: 原来是一行手拼的压缩 JSON (键名缩写 fit/tratio/canchor、布尔 0/1、状态是数字)。
// 这里用真实流水线检查: 输出合法、带格式、键名是全称、开关报的是**实际生效**的配置。
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "algorithms/localization/localization_pipeline.h"
#include "slam_core/debug_json.h"
#include "slam_core/slam_pipeline.h"

using namespace rosiwit_slam;

namespace {

std::string makeTempDir() {
    const std::string base = "/tmp/loc_debug_state_XXXXXX";
    std::vector<char> buf(base.begin(), base.end());
    buf.push_back('\0');
    const char* d = ::mkdtemp(buf.data());
    return d ? std::string(d) : std::string("/tmp");
}

void expectContains(const std::string& js, const std::string& needle) {
    EXPECT_NE(js.find(needle), std::string::npos) << "缺: " << needle << "\n实际输出:\n" << js;
}

}  // namespace

TEST(LocalizationDebugState, DefaultPipelineReportsReadableState) {
    LocalizationPipeline lp;
    const std::string js = lp.debugStatsJson();
    std::cout << "[debug state] default pipeline:\n" << js << std::endl;

    // 合法的 JSON, 且是带格式的 (不是一行)
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;
    EXPECT_GT(std::count(js.begin(), js.end(), '\n'), 20) << js;

    // 状态用单词, 布尔用 true/false, 键名是全称
    expectContains(js, "\"status\": \"INIT\"");
    expectContains(js, "\"pose\": {");
    expectContains(js, "\"yaw_deg\": 0");
    expectContains(js, "\"corridor\": {");
    expectContains(js, "\"state\": \"Normal\"");
    expectContains(js, "\"in_long_corridor\": false");
    expectContains(js, "\"match\": {");
    expectContains(js, "\"fitness_base\": null");           // <0 = 还没算出来 -> null, 不是负数
    expectContains(js, "\"static_support\": null");         // <0 = 配准器未填
    expectContains(js, "\"target_source\": \"working_map\"");
    expectContains(js, "\"anchor\": {");
    expectContains(js, "\"map_update\": {");
    expectContains(js, "\"map_version\": {");
    expectContains(js, "\"memory\": {");

    // 开关: 默认构造的流水线
    expectContains(js, "\"switches\": {");
    expectContains(js, "\"session_submap\": true");         // session_map.enabled 默认开
    expectContains(js, "\"submap_bridge_active\": false");
    expectContains(js, "\"self_update\": false");           // 没配地图维护器
    expectContains(js, "\"map_maintainer\": \"none\"");
    expectContains(js, "\"corridor_relock\": true");          // CorridorRelockConfig 默认开
    expectContains(js, "\"dynamic_removal\": false");
    expectContains(js, "\"body_fixed_guard\": \"off\"");
    expectContains(js, "\"body_fixed_block_write\": false");
    expectContains(js, "\"pose_fusion\": \"direct\"");
    expectContains(js, "\"relocalizer\": \"none\"");

    // 旧缩写键不复存在
    EXPECT_EQ(js.find("\"on_submap\""), std::string::npos) << js;
    EXPECT_EQ(js.find("\"tratio\""), std::string::npos) << js;
    EXPECT_EQ(js.find("\"canchor\""), std::string::npos) << js;
}

TEST(LocalizationDebugState, SwitchesReflectEffectiveConfig) {
    const std::string dir = makeTempDir();
    const std::string cfg = dir + "/cfg.yaml";
    {
        std::ofstream f(cfg);
        f << "localization:\n"
             "  odom_mode: fuse\n"
             "  motion_quality:\n"
             "    body_fixed_guard: apply\n"
             "  pipeline:\n"
             "    relocalizer: none\n"
             "    motion_prior: constant_velocity\n"
             "    local_map: radius_submap\n"
             "    matcher: pp_icp\n"
             "    monitor: threshold\n"
             "    map_maintainer: overlay\n"
             "    pose_fusion: direct\n"
             "  matcher:\n"
             "    voxel_resolution: 0.2\n"
             "    max_iterations: 50\n"
             "    corr_dist_init: 1.5\n"
             "    corr_dist_min: 0.5\n"
             "    degeneracy_gate: false\n"
             "  accept:\n"
             "    mode: 0\n"
             "    min_coverage: 0.4\n"
             "  monitor:\n"
             "    credible_fitness: 0.6\n"
             "    lost_fitness: 0.4\n"
             "    lost_patience: 30\n"
             "  maintainer:\n"
             "    voxel: 0.3\n"
             "    base_voxel_w: 128\n"
             "    shadow: false\n"
             "  session_map:\n"
             "    enabled: false\n"
             "  corridor:\n"
             "    enabled: true\n"
             "    relock_enabled: true\n"
             "  absolute:\n"
             "    enabled: true\n";
    }
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    const std::string js = lp.debugStatsJson();
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;

    expectContains(js, "\"session_submap\": false");
    expectContains(js, "\"body_fixed_guard\": \"apply\"");
    expectContains(js, "\"self_update\": true");             // 配了 overlay 维护器且不是影子模式
    expectContains(js, "\"self_update_shadow\": false");
    expectContains(js, "\"map_maintainer\": \"overlay\"");
    expectContains(js, "\"corridor_relock\": true");
    expectContains(js, "\"absolute\": true");
    expectContains(js, "\"pose_fusion\": \"direct\"");

    std::remove(cfg.c_str());
    ::rmdir(dir.c_str());
}

TEST(LocalizationDebugState, ShadowMaintainerIsNotSelfUpdate) {
    // 影子模式: 维护器在跑但只统计不落盘 -> self_update 必须是 false, 由 self_update_shadow 说明原因
    const std::string dir = makeTempDir();
    const std::string cfg = dir + "/cfg.yaml";
    {
        std::ofstream f(cfg);
        f << "localization:\n"
             "  pipeline:\n"
             "    relocalizer: none\n"
             "    motion_prior: constant_velocity\n"
             "    local_map: radius_submap\n"
             "    matcher: pp_icp\n"
             "    monitor: threshold\n"
             "    map_maintainer: overlay\n"
             "  matcher:\n"
             "    voxel_resolution: 0.2\n"
             "  accept:\n"
             "    mode: 0\n"
             "  maintainer:\n"
             "    shadow: true\n";
    }
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    const std::string js = lp.debugStatsJson();
    expectContains(js, "\"self_update\": false");
    expectContains(js, "\"self_update_shadow\": true");
    expectContains(js, "\"map_maintainer\": \"overlay\"");
    std::remove(cfg.c_str());
    ::rmdir(dir.c_str());
}

// ---------------- SlamPipeline: 核心给接口层的整块状态 ----------------

TEST(DebugState, PipelineBeforeInitStillReportsBothSections) {
    SlamPipeline p;
    const std::string js = p.debugStatsJson();
    std::cout << "[debug state] pipeline before init:\n" << js << std::endl;
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;        // 不再是空串, 且是合法 JSON
    expectContains(js, "\"localization\": {}");                // 还没有定位模块
    expectContains(js, "\"mapping\": {");
    expectContains(js, "\"keyframes\": 0");
    expectContains(js, "\"extend_session\": false");
    expectContains(js, "\"diverged\": false");
}

TEST(DebugState, InitializedPipelineEmbedsLocalizationWithCorrectIndentation) {
    SlamPipeline p;
    ASSERT_TRUE(p.init(std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml"));
    const std::string js = p.debugStatsJson();
    std::string re;
    ASSERT_TRUE(reindentJson(js, 0, false, re)) << js;
    // localization 段并进来后缩进必须严丝合缝: 它的成员在第 2 层 (4 个空格)
    expectContains(js, "\"localization\": {\n    \"status\": \"INIT\"");
    expectContains(js, "\n    \"switches\": {\n      \"session_submap\":");
    expectContains(js, "\n    \"memory\": {");
    expectContains(js, "\"mapping\": {");
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
