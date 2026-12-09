// test/test_extrinsic_config_location.cpp
//
// 安装外参只从 global.extrinsics 读 (2026-12-09)。不做"先读新位置、没有再读旧位置"的回退:
// 旧位置一律不读 ——
//   雷达->IMU 外参: 根节点 r_il / t_il
//   base_link <- lidar 安装旋转: 根节点 bbs_mount_r / mount_r_base_lidar, localization.global.bbs_mount_r
// 外参一般从 TF 读取 (ROS1 层解析后运行时注入), 这里的配置值是没有 TF 时用的。
#include <gtest/gtest.h>

#include <cctype>
#include <fstream>
#include <string>

#include "algorithms/gicp_localization/gicp_localization.h"
#include "algorithms/localization/localization_pipeline.h"

using rosiwit_slam::LocalizationPipeline;

namespace {

// 定位管线的最小配置 (夹具写法同 test_absolute_anchor.cpp); head 放在外参之前。
std::string writeCfg(const std::string& name, const std::string& head) {
    const std::string path = std::string("/tmp/") + name;
    std::ofstream f(path);
    f << head <<
         "localization:\n"
         "  pipeline:\n"
         "    relocalizer: none\n"
         "    motion_prior: constant_velocity\n"
         "    local_map: radius_submap\n"
         "    matcher: pp_icp\n"
         "    monitor: threshold\n"
         "    map_maintainer: none\n"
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
         "    lost_patience: 30\n";
    return path;
}

const char* kGlobalExtrinsics =
    "global:\n"
    "  extrinsics:\n"
    "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
    "    imu_lidar_translation: [0.5, 0.25, 0.125]\n"
    "    bbs_mount_r: [0, 1, 0, -1, 0, 0, 0, 0, 1]\n";

// 旧位置: 根节点 (ROS1 早期在这里注入), 以及 localization.global 下的安装旋转
const char* kLegacyLocations =
    "r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
    "t_il: [9.0, 8.0, 7.0]\n"
    "bbs_mount_r: [0, 1, 0, -1, 0, 0, 0, 0, 1]\n";

const char* kExtrinsicLine = "lidar->imu extrinsic t=[0.5 0.25 0.125]";

// Eigen 的流输出会按列对齐补空格 (t=[  0.5  0.25 0.125]), 比较前去掉全部空白
std::string squash(const std::string& s) {
    std::string out;
    for (const char c : s)
        if (!std::isspace(static_cast<unsigned char>(c))) out.push_back(c);
    return out;
}

bool printed(const std::string& out, const char* needle) {
    return squash(out).find(squash(needle)) != std::string::npos;
}

}  // namespace

TEST(ExtrinsicConfigLocation, LocalizationPipelineReadsGlobalExtrinsics) {
    LocalizationPipeline lp;
    testing::internal::CaptureStdout();
    const bool ok = lp.init(writeCfg("rosiwit_test_extloc_pipe_new.yaml", kGlobalExtrinsics));
    const std::string out = testing::internal::GetCapturedStdout();
    ASSERT_TRUE(ok);
    EXPECT_TRUE(printed(out, kExtrinsicLine)) << out;
    // base_link <- lidar 安装旋转同样来自 global.extrinsics.bbs_mount_r
    EXPECT_TRUE(printed(out, "imu up_body from yaml 'bbs_mount_r'")) << out;
}

TEST(ExtrinsicConfigLocation, LocalizationPipelineDoesNotReadLegacyLocations) {
    LocalizationPipeline lp;
    testing::internal::CaptureStdout();
    const bool ok = lp.init(writeCfg("rosiwit_test_extloc_pipe_legacy.yaml", kLegacyLocations));
    const std::string out = testing::internal::GetCapturedStdout();
    ASSERT_TRUE(ok);
    EXPECT_EQ(out.find("lidar->imu extrinsic"), std::string::npos) << out;
    EXPECT_EQ(out.find("imu up_body from yaml"), std::string::npos) << out;
}

TEST(ExtrinsicConfigLocation, GicpLocalizationReadsGlobalExtrinsics) {
    rosiwit_slam::GicpLocalization loc;
    testing::internal::CaptureStdout();
    const bool ok = loc.init(writeCfg("rosiwit_test_extloc_gicp_new.yaml", kGlobalExtrinsics));
    const std::string out = testing::internal::GetCapturedStdout();
    ASSERT_TRUE(ok);
    EXPECT_TRUE(printed(out, kExtrinsicLine)) << out;
}

TEST(ExtrinsicConfigLocation, GicpLocalizationDoesNotReadLegacyRootKeys) {
    rosiwit_slam::GicpLocalization loc;
    testing::internal::CaptureStdout();
    const bool ok = loc.init(writeCfg("rosiwit_test_extloc_gicp_legacy.yaml", kLegacyLocations));
    const std::string out = testing::internal::GetCapturedStdout();
    ASSERT_TRUE(ok);
    EXPECT_EQ(out.find("lidar->imu extrinsic"), std::string::npos) << out;
}

// catkin_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main)
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
