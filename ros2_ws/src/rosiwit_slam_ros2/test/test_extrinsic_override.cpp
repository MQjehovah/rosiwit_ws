// test/test_extrinsic_override.cpp
//
// ROS2 层给核心写外参 override YAML (extrinsic_override.hpp)。契约 (2026-12-09, 与 ROS1 一致):
//   - 安装外参在配置里只有一个位置 global.extrinsics: TF 解析出的 imu<-lidar / base<-lidar 写在这里
//   - 基底里任何位置的外参键一律删掉 (根节点 r_il/t_il/esti_il/bbs_mount_r, mapping.frontend 下同名键,
//     global.extrinsics 下的旧值), 没有新旧位置回退
//   - init_z 不是外参, 仍写根节点 (核心从根节点读)
//   - 其余内容 (含注释) 原样保留
#include <gtest/gtest.h>

#include <fstream>
#include <map>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

#include "ros_interface/extrinsic_override.hpp"

namespace rosiwit_slam_ros2 {
namespace {

ExtrinsicInjection sampleInjection() {
    ExtrinsicInjection inj;
    // imu<-lidar: 绕 z 转 90 度, 平移 (0.1, 0.2, 0.3)
    const double rot[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
    for (int i = 0; i < 9; ++i) inj.imu_lidar_rot[i] = rot[i];
    inj.imu_lidar_trans[0] = 0.1;
    inj.imu_lidar_trans[1] = 0.2;
    inj.imu_lidar_trans[2] = 0.3;
    // base<-lidar: 绕 z 转 -90 度
    const double b[9] = {0, 1, 0, -1, 0, 0, 0, 0, 1};
    inj.has_base_lidar_rot = true;
    for (int i = 0; i < 9; ++i) inj.base_lidar_rot[i] = b[i];
    inj.init_z = 0.5;
    return inj;
}

// 一份典型的基底: global 段没有 extrinsics, mapping.frontend 里还留着旧位置的外参
const char* kBase = R"(# rosiwit_slam config
global:
  startup_mode: mapping   # 启动模式
  modules:
    frontend: fast_lio2_frontend
mapping:
  frontend:
    scan_voxel: 0.3
    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]
    imu_lidar_translation: [9.0, 8.0, 7.0]
    estimate_imu_lidar_extrinsic: true
    acc_noise: 0.01
localization:
  pipeline:
    matcher: pp_icp
)";

void expectInjected(const YAML::Node& n, const ExtrinsicInjection& inj) {
    ASSERT_TRUE(n["global"]["extrinsics"]) << YAML::Dump(n);
    const YAML::Node ext = n["global"]["extrinsics"];
    const YAML::Node rot = ext["imu_lidar_rotation"];
    ASSERT_EQ(rot.size(), 9u);
    for (int i = 0; i < 9; ++i) EXPECT_DOUBLE_EQ(rot[i].as<double>(), inj.imu_lidar_rot[i]) << "rot[" << i << "]";
    const YAML::Node tr = ext["imu_lidar_translation"];
    ASSERT_EQ(tr.size(), 3u);
    for (int i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(tr[i].as<double>(), inj.imu_lidar_trans[i]) << "t[" << i << "]";
    EXPECT_FALSE(ext["estimate_imu_lidar_extrinsic"].as<bool>());
    EXPECT_DOUBLE_EQ(n["init_z"].as<double>(), inj.init_z);
}

int count(const std::string& text, const std::string& needle) {
    int n = 0;
    for (size_t p = text.find(needle); p != std::string::npos; p = text.find(needle, p + 1)) ++n;
    return n;
}

std::string fileText(const std::string& path) {
    std::ifstream f(path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

void flatten(const YAML::Node& n, const std::string& prefix, std::map<std::string, std::string>* out) {
    if (n.IsMap()) {
        for (const auto& kv : n) flatten(kv.second, prefix + kv.first.as<std::string>() + ".", out);
    } else if (n.IsSequence() && !n[0].IsMap() && n[0].IsScalar()) {
        (*out)[prefix] = YAML::Dump(n);
    } else if (n.IsSequence()) {
        for (size_t i = 0; i < n.size(); ++i) flatten(n[i], prefix + "[" + std::to_string(i) + "].", out);
    } else {
        (*out)[prefix] = YAML::Dump(n);
    }
}

TEST(ExtrinsicOverride, InjectsUnderGlobalExtrinsics) {
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(kBase, inj);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["global"]["extrinsics"]) << out;
    expectInjected(n, inj);
    const YAML::Node b = n["global"]["extrinsics"]["bbs_mount_r"];
    ASSERT_EQ(b.size(), 9u);
    for (int i = 0; i < 9; ++i) EXPECT_DOUBLE_EQ(b[i].as<double>(), inj.base_lidar_rot[i]) << "bbs[" << i << "]";
}

// 旧位置一个都不留: 根节点、mapping.frontend 下都没有外参键
TEST(ExtrinsicOverride, LegacyLocationsAreRemoved) {
    const std::string out = makeExtrinsicOverrideYaml(kBase, sampleInjection());
    const YAML::Node n = YAML::Load(out);
    EXPECT_FALSE(n["r_il"]);
    EXPECT_FALSE(n["t_il"]);
    EXPECT_FALSE(n["esti_il"]);
    EXPECT_FALSE(n["bbs_mount_r"]);
    EXPECT_FALSE(n["mapping"]["frontend"]["imu_lidar_rotation"]);
    EXPECT_FALSE(n["mapping"]["frontend"]["imu_lidar_translation"]);
    EXPECT_FALSE(n["mapping"]["frontend"]["estimate_imu_lidar_extrinsic"]);
    // 每个外参键在整份输出里只出现一次
    for (const char* key : {"imu_lidar_rotation:", "imu_lidar_translation:", "estimate_imu_lidar_extrinsic:",
                            "bbs_mount_r:", "init_z:"}) {
        EXPECT_EQ(count(out, key), 1) << key << "\n" << out;
    }
    for (const char* key : {"r_il:", "t_il:", "esti_il:"}) {
        EXPECT_EQ(count(out, key), 0) << key << "\n" << out;
    }
}

// 根节点带着旧外参 (ROS2 以前就写在这里) 的基底: 全部删掉, 换成新位置的值
TEST(ExtrinsicOverride, ReplacesLegacyRootKeys) {
    const std::string base = std::string(
        "r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "t_il: [9.0, 8.0, 7.0]\n"
        "esti_il: true\n"
        "bbs_mount_r: [1, 2, 3, 4, 5, 6, 7, 8, 9]\n"
        "init_z: 9.0\n") + kBase;
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    const YAML::Node b = n["global"]["extrinsics"]["bbs_mount_r"];
    ASSERT_EQ(b.size(), 9u);
    for (int i = 0; i < 9; ++i) EXPECT_DOUBLE_EQ(b[i].as<double>(), inj.base_lidar_rot[i]);
}

// 基底的 global 段里已经有 extrinsics (出厂配置现在的样子): 旧值被替换, 不产生第二个 extrinsics 块
TEST(ExtrinsicOverride, ReplacesExistingExtrinsicsBlock) {
    const std::string base =
        "global:\n"
        "  startup_mode: mapping\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
        "    imu_lidar_translation: [5.0, 5.0, 5.0]\n"
        "    estimate_imu_lidar_extrinsic: false\n"
        "  map:\n"
        "    voxel_resolution: 0.3\n"
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n";
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    EXPECT_EQ(count(out, "extrinsics:"), 1) << out;
    // 同一段里其它键不受影响
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "mapping");
    EXPECT_DOUBLE_EQ(n["global"]["map"]["voxel_resolution"].as<double>(), 0.3);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
}

// 基底没有顶层 global 段: 新建一个, 只装 extrinsics
TEST(ExtrinsicOverride, CreatesGlobalSectionWhenBaseHasNone) {
    const std::string base = "mapping:\n  frontend:\n    scan_voxel: 0.3\n";
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
}

// "global:" 行尾带注释 / 顶层注释行夹在中间: global 段照样认得, 不会另起第二个 global
TEST(ExtrinsicOverride, GlobalLineWithTrailingCommentIsRecognized) {
    const std::string base =
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n"
        "# ---- 顶层注释 ----\n"
        "global:   # 顶层\n"
        "  startup_mode: mapping\n"
        "# 夹在 global 段中间的顶层注释\n"
        "  map:\n"
        "    voxel_resolution: 0.3\n";
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    EXPECT_EQ(count(out, "global:"), 1) << out;
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "mapping");
    EXPECT_DOUBLE_EQ(n["global"]["map"]["voxel_resolution"].as<double>(), 0.3);
}

// 基底用 4 空格缩进: extrinsics 及其值按 global 子项的缩进插入, 原有子项仍留在 global 下
TEST(ExtrinsicOverride, IndentationFollowsTheGlobalChildren) {
    const std::string base =
        "global:\n"
        "    startup_mode: mapping\n"
        "    map:\n"
        "        voxel_resolution: 0.3\n"
        "mapping:\n"
        "    frontend:\n"
        "        scan_voxel: 0.3\n";
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "mapping") << out;
    EXPECT_DOUBLE_EQ(n["global"]["map"]["voxel_resolution"].as<double>(), 0.3) << out;
    // 原有子项没有被挤到 extrinsics 下面
    EXPECT_FALSE(n["global"]["extrinsics"]["startup_mode"]) << out;
    EXPECT_FALSE(n["global"]["extrinsics"]["map"]) << out;
}

// global 下更深一层碰巧也有个 extrinsics 键 (global.input.extrinsics): 目标仍是 global 的直接子项
TEST(ExtrinsicOverride, DeeperExtrinsicsKeyIsNotTheTarget) {
    const std::string base =
        "global:\n"
        "  startup_mode: mapping\n"
        "  input:\n"
        "    extrinsics:\n"
        "      note: keep\n"
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n";
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    EXPECT_EQ(n["global"]["input"]["extrinsics"]["note"].as<std::string>(), "keep") << out;
    EXPECT_FALSE(n["global"]["input"]["extrinsics"]["imu_lidar_rotation"]) << out;
}

// base<-lidar 没解析到 (TF 里没有): 不写 bbs_mount_r, 核心用配置里自己的值
TEST(ExtrinsicOverride, NoBbsKeyWhenBaseLidarUnavailable) {
    ExtrinsicInjection inj = sampleInjection();
    inj.has_base_lidar_rot = false;
    const std::string out = makeExtrinsicOverrideYaml(kBase, inj);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, inj);
    EXPECT_FALSE(n["global"]["extrinsics"]["bbs_mount_r"]);
    EXPECT_EQ(count(out, "bbs_mount_r:"), 0);
}

// 基底是 CRLF 换行 (Windows 检出) 时, 插入的行跟随基底的换行风格
TEST(ExtrinsicOverride, CrlfBaseKeepsCrlfLineEndings) {
    std::string base;
    for (char c : std::string(kBase)) {
        if (c == '\n') base += "\r\n"; else base += c;
    }
    const ExtrinsicInjection inj = sampleInjection();
    const std::string out = makeExtrinsicOverrideYaml(base, inj);
    ASSERT_FALSE(out.empty());
    for (size_t p = out.find('\n'); p != std::string::npos; p = out.find('\n', p + 1)) {
        ASSERT_GT(p, 0u) << out;
        EXPECT_EQ(out[p - 1], '\r') << "bare LF at " << p << "\n" << out;
    }
    expectInjected(YAML::Load(out), inj);
}

// 注释原样保留
TEST(ExtrinsicOverride, CommentsAreKept) {
    const std::string out = makeExtrinsicOverrideYaml(kBase, sampleInjection());
    EXPECT_NE(out.find("# rosiwit_slam config"), std::string::npos) << out;
    EXPECT_NE(out.find("startup_mode: mapping   # 启动模式"), std::string::npos) << out;
}

// 出厂配置 (真实文件): 除了外参键, 每一个叶子都原样保留
TEST(ExtrinsicOverride, RealConfigsLoseOnlyTheExtrinsicKeys) {
    const std::string dir = std::string(ROSIWIT_SLAM_ROS2_CONFIG_DIR) + "/";
    const char* files[] = {"default.yaml", "livox.yaml", "simulator.yaml", "simulator_localization.yaml", "vanjee722.yaml"};
    const ExtrinsicInjection inj = sampleInjection();
    for (const char* f : files) {
        const std::string base = fileText(dir + f);
        ASSERT_FALSE(base.empty()) << f;
        std::map<std::string, std::string> before, after;
        flatten(YAML::Load(base), "", &before);
        const std::string out = makeExtrinsicOverrideYaml(base, inj);
        const YAML::Node n = YAML::Load(out);
        flatten(n, "", &after);
        SCOPED_TRACE(f);
        expectInjected(n, inj);
        for (const auto& kv : before) {
            const std::string& k = kv.first;
            const bool extrinsic_key = k.find("imu_lidar_rotation.") != std::string::npos ||
                                       k.find("imu_lidar_translation.") != std::string::npos ||
                                       k.find("estimate_imu_lidar_extrinsic.") != std::string::npos ||
                                       k == "r_il." || k == "t_il." || k == "esti_il." ||
                                       k == "bbs_mount_r." ||
                                       // init_z 的行在基底里任何位置都会被删 (ROS2 注入的既有行为),
                                       // 再以注入值写在根节点
                                       k.size() >= 7 && k.compare(k.size() - 7, 7, "init_z.") == 0;
            if (extrinsic_key) continue;
            ASSERT_EQ(after.count(k), 1u) << "leaf lost: " << k;
            EXPECT_EQ(after[k], kv.second) << "leaf changed: " << k;
        }
    }
}

}  // namespace
}  // namespace rosiwit_slam_ros2

// ament_add_gtest 只链 GTEST_LIBRARIES (不含 gtest_main)
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
