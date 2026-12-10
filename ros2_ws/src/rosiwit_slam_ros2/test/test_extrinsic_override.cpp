// test/test_extrinsic_override.cpp
//
// ROS2 层给核心写 override YAML (extrinsic_override.hpp)。契约:
//   - 安装外参在配置里只有一个位置 global.extrinsics: TF 解析出的 imu<-lidar / base<-lidar 写在这里
//   - 基底里任何位置的外参键一律删掉 (根节点 r_il/t_il/esti_il/bbs_mount_r, mapping.frontend 下同名键,
//     global.extrinsics 下的旧值), 没有新旧位置回退
//   - 建图传感器离地高度 (2026-12-10): TF base_footprint <- IMU 的 z 写进 mapping.frontend.planar.sensor_height
//     (injectSensorHeight), 只动这一个叶子。核心的状态原点是 IMU body, lock_zrp 把它锁在 z + sensor_height。
//   - init_z 已废弃 (2026-12-10, 被 mapping.frontend.planar.sensor_height 取代): 注入函数不写也不删
//   - 其余内容 (含注释) 原样保留
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

#include "ros_interface/core_override_check.hpp"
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
                            "bbs_mount_r:"}) {
        EXPECT_EQ(count(out, key), 1) << key << "\n" << out;
    }
    for (const char* key : {"r_il:", "t_il:", "esti_il:"}) {
        EXPECT_EQ(count(out, key), 0) << key << "\n" << out;
    }
}

// init_z 已废弃 (被 mapping.frontend.planar.sensor_height 取代): 外参注入不再往根节点写它
TEST(ExtrinsicOverride, NoRootInitZIsWritten) {
    const std::string out = makeExtrinsicOverrideYaml(kBase, sampleInjection());
    EXPECT_EQ(count(out, "init_z:"), 0) << out;
    const YAML::Node n = YAML::Load(out);
    EXPECT_FALSE(n["init_z"]);
    EXPECT_FALSE(n["mapping"]["frontend"]["planar"]);   // 高度由 injectSensorHeight 负责, 这里不碰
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
    // init_z 不是外参键: 基底里的原样留着 (核心读到会打废弃告警), 不删也不改写
    EXPECT_DOUBLE_EQ(n["init_z"].as<double>(), 9.0);
    EXPECT_EQ(count(out, "init_z:"), 1) << out;
}

// ---- 建图传感器离地高度: mapping.frontend.planar.sensor_height (2026-12-10) ----

// 只有可信范围里的高度才注入 (TF 写反 / 帧名对错 / URDF 画错时不保持 yaml 值, 不把坏值写进配置)。
// 下限 0.05 m: 更小的正值是 URDF 画错 (比如把雷达画在底盘上), 注入后会绕过核心 "z + sensor_height <= 0 按处理"
// 的保护, 把车体锁在 ~0; 上限 5 m: 清洁机器人的传感器不会更高, 超出说明 TF 接错了帧。
TEST(ExtrinsicOverride, SensorHeightGuardRejectsUnusableValues) {
    EXPECT_TRUE(usableSensorHeight(1.044));
    EXPECT_TRUE(usableSensorHeight(0.05));
    EXPECT_FALSE(usableSensorHeight(0.049));
    EXPECT_FALSE(usableSensorHeight(0.02));
    EXPECT_FALSE(usableSensorHeight(0.0));
    EXPECT_FALSE(usableSensorHeight(-0.3));
    EXPECT_FALSE(usableSensorHeight(5.0));
    EXPECT_FALSE(usableSensorHeight(std::nan("")));
    EXPECT_FALSE(usableSensorHeight(std::numeric_limits<double>::infinity()));
}

std::string writeTemp(const std::string& name, const std::string& text) {
    const std::string path = std::string("/tmp/") + name;
    std::ofstream f(path);
    f << text;
    return path;
}

// ---- 写出的 override 能不能交给核心 (coreOverrideIsUsable): 节点写完必查, 不行就不用这个文件 ----

TEST(CoreOverrideCheck, AcceptsAFileThatHasEverythingRequested) {
    const std::string p = writeTemp("coc_ok.yaml",
        injectSensorHeight(makeExtrinsicOverrideYaml(kBase, sampleInjection()), 1.044));
    std::string why = "stale";
    EXPECT_TRUE(coreOverrideIsUsable(p, true, 1.044, &why)) << why;
    EXPECT_TRUE(why.empty());
    // 什么都没要求 = 只要求能解析 (不要求高度: 指针版本传 nullptr)
    std::string why_none;
    EXPECT_TRUE(coreOverrideIsUsable(p, false, static_cast<const double*>(nullptr), &why_none)) << why_none;
}

TEST(CoreOverrideCheck, RejectsMissingExtrinsicsWithANamedReason) {
    // 只有高度、没有外参的 override: 要外参时拒绝, 且原因里指明是哪个键
    const std::string p = writeTemp("coc_noext.yaml", injectSensorHeight(kBase, 1.044));
    std::string why;
    EXPECT_FALSE(coreOverrideIsUsable(p, true, 1.044, &why));
    EXPECT_NE(why.find("global.extrinsics.imu_lidar_rotation"), std::string::npos) << why;
    // 不要求外参时它可用 (高度在)
    EXPECT_TRUE(coreOverrideIsUsable(p, false, 1.044, nullptr));
}

TEST(CoreOverrideCheck, RejectsMissingOrWrongHeightWithANamedReason) {
    const std::string p = writeTemp("coc_noheight.yaml", makeExtrinsicOverrideYaml(kBase, sampleInjection()));
    std::string why;
    EXPECT_FALSE(coreOverrideIsUsable(p, true, 1.044, &why));
    EXPECT_NE(why.find("mapping.frontend.planar.sensor_height"), std::string::npos) << why;
    EXPECT_EQ(why.find("parse"), std::string::npos) << why;   // 是"缺键", 不是"解析失败"
    // 值不对也不行
    const std::string q = writeTemp("coc_wrongval.yaml",
        injectSensorHeight(makeExtrinsicOverrideYaml(kBase, sampleInjection()), 0.968));
    EXPECT_FALSE(coreOverrideIsUsable(q, true, 1.044, &why));
    EXPECT_NE(why.find("sensor_height"), std::string::npos) << why;
}

TEST(CoreOverrideCheck, RejectsAFileThatDoesNotParse) {
    const std::string p = writeTemp("coc_bad.yaml", "global: [not, closed\n");
    std::string why;
    EXPECT_FALSE(coreOverrideIsUsable(p, false, static_cast<const double*>(nullptr), &why));
    EXPECT_NE(why.find("parse"), std::string::npos) << why;
}

// 文本注入处理不了的基底 (带引号的键 / 冒号前有空格 / BOM / 文档标记): 结果可能是重复键或非法 YAML。
// 纯函数本身不保证这几种情况; 这里钉住的是安全网 —— 写出的文件**绝不会**在高度不对的情况下被放行。
TEST(CoreOverrideCheck, AdversarialBasesAreNeverAcceptedWithTheWrongHeight) {
    const std::string bases[] = {
        "\"mapping\": {frontend: {planar: {mode: none}}}\n",
        "mapping :\n  frontend:\n    planar:\n      mode: none\n",
        std::string("\xEF\xBB\xBF") + "mapping:\n  frontend:\n    planar:\n      mode: none\n",
        "--- mapping:\n  frontend:\n    planar:\n      mode: none\n",
    };
    for (size_t i = 0; i < 4; ++i) {
        SCOPED_TRACE(bases[i]);
        const std::string out = injectSensorHeight(bases[i], 1.044);
        const std::string p = writeTemp("coc_adv.yaml", out);
        std::string why;
        const bool usable = coreOverrideIsUsable(p, false, 1.044, &why);
        if (usable) {
            // 放行 = 解析得了而且 mapping.frontend.planar.sensor_height 确实是注入值
            SUCCEED();
        } else {
            EXPECT_FALSE(why.empty());
        }
        // 反过来: 用"文件里实际读到的值"核对, 不依赖校验函数
        try {
            const YAML::Node n = YAML::Load(out);
            if (n["mapping"] && n["mapping"]["frontend"] && n["mapping"]["frontend"]["planar"] &&
                n["mapping"]["frontend"]["planar"]["sensor_height"]) {
                EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044) << out;
            } else {
                EXPECT_FALSE(usable) << "accepted without the height:\n" << out;
            }
        } catch (const std::exception&) {
            EXPECT_FALSE(usable) << "accepted an unparseable file:\n" << out;
        }
    }
}

double leafDouble(const std::string& yaml_text, const char* key) {
    const YAML::Node n = YAML::Load(yaml_text);
    return n["mapping"]["frontend"]["planar"][key].as<double>();
}

// 基底没有 mapping.frontend.planar: 建块并写入, 其余叶子一个不变
TEST(ExtrinsicOverride, SensorHeightCreatesMissingPlanarBlock) {
    const std::string out = injectSensorHeight(kBase, 1.044);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]) << out;
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    std::map<std::string, std::string> before, after;
    flatten(YAML::Load(kBase), "", &before);
    flatten(n, "", &after);
    after.erase("mapping.frontend.planar.sensor_height.");
    EXPECT_EQ(after, before) << out;
    EXPECT_EQ(count(out, "sensor_height:"), 1) << out;
    // 注入的行注明来源
    EXPECT_NE(out.find("from TF"), std::string::npos) << out;
}

// 已有 planar 块 (含旧值和别的键): 只换 sensor_height, mode / z 不动, 且只出现一次
TEST(ExtrinsicOverride, SensorHeightReplacesExistingValue) {
    const std::string base =
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n"
        "    planar:\n"
        "      mode: lock_zrp\n"
        "      z: 0.0\n"
        "      sensor_height: 0.0   # 旧值和它的注释\n"
        "global:\n"
        "  startup_mode: mapping\n";
    const std::string out = injectSensorHeight(base, 1.044);
    const YAML::Node n = YAML::Load(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_EQ(n["mapping"]["frontend"]["planar"]["mode"].as<std::string>(), "lock_zrp");
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["z"].as<double>(), 0.0);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "mapping");
    EXPECT_EQ(count(out, "sensor_height:"), 1) << out;
    EXPECT_EQ(out.find("旧值和它的注释"), std::string::npos) << out;
    std::map<std::string, std::string> before, after;
    flatten(YAML::Load(base), "", &before);
    flatten(n, "", &after);
    before["mapping.frontend.planar.sensor_height."] = after["mapping.frontend.planar.sensor_height."];
    EXPECT_EQ(after, before) << out;
}

// planar: 行尾带注释、下面先是注释行: 新行插在 planar 块里 (子项缩进), 不跑到别的键下面
TEST(ExtrinsicOverride, SensorHeightInsertedAfterCommentedPlanarLine) {
    const std::string base =
        "mapping:\n"
        "  frontend:\n"
        "    planar:   # 地面/姿态约束\n"
        "    # 下面这些是 planar 的说明\n"
        "      mode: none\n"
        "    scan_voxel: 0.3\n"
        "localization:\n"
        "  planar:\n"
        "    mode: lock_zrp\n"
        "    sensor_height: 0.7\n";
    const std::string out = injectSensorHeight(base, 0.968);
    const YAML::Node n = YAML::Load(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.968);
    EXPECT_EQ(n["mapping"]["frontend"]["planar"]["mode"].as<std::string>(), "none");
    EXPECT_FALSE(n["mapping"]["frontend"]["planar"]["scan_voxel"]);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
    // 定位侧的同名键 (两边分别配置) 不碰
    EXPECT_DOUBLE_EQ(n["localization"]["planar"]["sensor_height"].as<double>(), 0.7);
    EXPECT_EQ(count(out, "sensor_height:"), 2) << out;
}

// mapping.frontend 下没有 planar: 在 frontend 块里补出 planar + sensor_height, frontend 其它键不动
TEST(ExtrinsicOverride, SensorHeightCreatesPlanarUnderPopulatedFrontend) {
    const std::string base =
        "mapping:\n"
        "  odom_mode: none\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n"
        "    planar_mode_note: x\n"
        "  backend:\n"
        "    foo: 1\n";
    const std::string out = injectSensorHeight(base, 1.044);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]) << out;
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
    EXPECT_EQ(n["mapping"]["frontend"]["planar_mode_note"].as<std::string>(), "x");   // 只是前缀像, 不是 planar
    EXPECT_EQ(n["mapping"]["odom_mode"].as<std::string>(), "none");
    EXPECT_FALSE(n["mapping"]["backend"]["planar"]);
    EXPECT_DOUBLE_EQ(n["mapping"]["backend"]["foo"].as<double>(), 1.0);
}

// 有 mapping: 没有 frontend:: 两级一起补出
TEST(ExtrinsicOverride, SensorHeightCreatesMissingFrontendBlock) {
    const std::string base =
        "global:\n"
        "  startup_mode: idle\n"
        "mapping:\n"
        "  odom_mode: none\n"
        "  backend:\n"
        "    foo: 1\n";
    const std::string out = injectSensorHeight(base, 0.968);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]) << out;
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.968);
    EXPECT_EQ(n["mapping"]["odom_mode"].as<std::string>(), "none");
    EXPECT_DOUBLE_EQ(n["mapping"]["backend"]["foo"].as<double>(), 1.0);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "idle");
}

// 连 mapping: 段都没有: 末尾补出; 基底最后一行没有换行符也行
TEST(ExtrinsicOverride, SensorHeightCreatesMissingMappingBlock) {
    const std::string out = injectSensorHeight("global:\n  startup_mode: idle", 0.968);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]) << out;
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.968);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "idle");
    EXPECT_EQ(count(out, "mapping:"), 1) << out;
}

// 同一个意思的键在别处 (global.input.planar / 根节点 / 定位侧) 不算: 目标只在 mapping.frontend.planar
TEST(ExtrinsicOverride, SensorHeightOnlyTargetsMappingFrontendPlanar) {
    const std::string base =
        "sensor_height: 3.0\n"
        "global:\n"
        "  input:\n"
        "    planar:\n"
        "      sensor_height: 2.0\n"
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n"
        "localization:\n"
        "  planar:\n"
        "    sensor_height: 0.7\n";
    const std::string out = injectSensorHeight(base, 1.044);
    const YAML::Node n = YAML::Load(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_DOUBLE_EQ(n["sensor_height"].as<double>(), 3.0);
    EXPECT_DOUBLE_EQ(n["global"]["input"]["planar"]["sensor_height"].as<double>(), 2.0);
    EXPECT_DOUBLE_EQ(n["localization"]["planar"]["sensor_height"].as<double>(), 0.7);
}

// 基底用 4 空格缩进: 补出的层级跟随基底的缩进宽度
TEST(ExtrinsicOverride, SensorHeightFollowsFourSpaceIndentation) {
    const std::string base =
        "mapping:\n"
        "    frontend:\n"
        "        scan_voxel: 0.3\n"
        "localization:\n"
        "    planar:\n"
        "        mode: lock_zrp\n";
    const std::string out = injectSensorHeight(base, 1.044);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]) << out;
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_EQ(n["localization"]["planar"]["mode"].as<std::string>(), "lock_zrp");
    EXPECT_NE(out.find("\n        planar:\n            sensor_height: 1.044"), std::string::npos) << out;
}

// CRLF 基底: 插入的行跟随基底的换行风格 (不混出半截行)
TEST(ExtrinsicOverride, SensorHeightCrlfBaseKeepsCrlf) {
    std::string base;
    for (char c : std::string(kBase)) {
        if (c == '\n') base += "\r\n"; else base += c;
    }
    const std::string out = injectSensorHeight(base, 1.044);
    for (size_t p = out.find('\n'); p != std::string::npos; p = out.find('\n', p + 1)) {
        ASSERT_GT(p, 0u) << out;
        EXPECT_EQ(out[p - 1], '\r') << "bare LF at " << p << "\n" << out;
    }
    EXPECT_DOUBLE_EQ(leafDouble(out, "sensor_height"), 1.044);
}

// 行内写法 (flow style) 的 mapping/frontend/planar: 文本处理插不进去, 原样返回, 不造出重复键
TEST(ExtrinsicOverride, SensorHeightLeavesFlowStyleKeysAlone) {
    for (const char* base :
         {"mapping: {frontend: {scan_voxel: 0.3}}\n",
          "mapping:\n  frontend: {scan_voxel: 0.3}\n",
          "mapping:\n  frontend:\n    planar: {mode: none}\n"}) {
        const std::string out = injectSensorHeight(base, 1.044);
        EXPECT_EQ(out, base) << base;
    }
}

// 5 份真实配置: 注入后除目标键外逐叶子不变, 且结果可解析
TEST(ExtrinsicOverride, SensorHeightRealConfigsKeepOtherLeaves) {
    const std::string dir = std::string(ROSIWIT_SLAM_ROS2_CONFIG_DIR) + "/";
    const char* files[] = {"default.yaml", "livox.yaml", "simulator.yaml", "simulator_localization.yaml", "vanjee722.yaml"};
    for (const char* f : files) {
        const std::string base = fileText(dir + f);
        ASSERT_FALSE(base.empty()) << f;
        std::map<std::string, std::string> before, after;
        flatten(YAML::Load(base), "", &before);
        const std::string out = injectSensorHeight(base, 1.044);
        const YAML::Node n = YAML::Load(out);
        SCOPED_TRACE(f);
        ASSERT_TRUE(n["mapping"]["frontend"]["planar"]) << out;
        EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
        flatten(n, "", &after);
        // 目标键是唯一允许变的叶子 (出厂配置里原本有没有这个键都一样)
        const std::string key = "mapping.frontend.planar.sensor_height.";
        const bool base_had_key = before.count(key) != 0;
        after.erase(key);
        before.erase(key);
        EXPECT_EQ(after, before) << out;
        // 再注入一次 (换一个值): 结果仍只有这一个叶子不同
        const std::string again = injectSensorHeight(out, 0.968);
        std::map<std::string, std::string> third;
        flatten(YAML::Load(again), "", &third);
        third.erase(key);
        EXPECT_EQ(third, before) << again;
        EXPECT_DOUBLE_EQ(leafDouble(again, "sensor_height"), 0.968);
        // 基底里已有该键 -> 整行替换, 不多出一行; 没有 -> 恰好多出一行 (别处的同名键不动)
        EXPECT_EQ(count(again, "sensor_height:"), count(base, "sensor_height:") + (base_had_key ? 0 : 1)) << again;
    }
}

// 外参与高度可以先后施加: 互不影响
TEST(ExtrinsicOverride, ExtrinsicsAndSensorHeightCompose) {
    std::string out = makeExtrinsicOverrideYaml(kBase, sampleInjection());
    out = injectSensorHeight(out, 1.044);
    const YAML::Node n = YAML::Load(out);
    expectInjected(n, sampleInjection());
    EXPECT_DOUBLE_EQ(leafDouble(out, "sensor_height"), 1.044);
    EXPECT_FALSE(n["init_z"]);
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
                                       k == "bbs_mount_r.";
            if (extrinsic_key) continue;
            ASSERT_EQ(after.count(k), 1u) << "leaf lost: " << k;
            EXPECT_EQ(after[k], kv.second) << "leaf changed: " << k;
        }
    }
}

// ---------------- 出厂配置的键名契约 (2026-12-10) ----------------
// 同一个意思的键, 建图和定位两边用同一个名字 (设计: 2026-12-10-config-naming-align-design.md 的"配置"一节)。
//   * 5 份 yaml 里不再有建图侧的旧键 (核心已不读, 留着只会误导);
//   * 每份都有 mapping.frontend.planar.{mode, z, sensor_height}, mode 是合法枚举值, 取值按设计文档的配置表;
//   * 配了 localization.planar.mode 的, 出厂默认与建图取同一个值 (两边分别配置, 现场可以各自改)。
TEST(ExtrinsicOverride, RealConfigsUseAlignedMappingPlanarKeys) {
    struct Expect { const char* file; const char* mode; };
    const Expect table[] = {
        {"default.yaml", "ground_plane"},                // 过坡机型。本文件选的是 fast_livo2_frontend, 这些键对 LIVO 不生效 (只对齐名称)
        {"livox.yaml", "none"},                          // 手持采图仪: 前端不锁, 保存时由 map_manager.ground_posegraph_enable 落地
        {"simulator.yaml", "none"},                      // 保持原有建图行为
        {"simulator_localization.yaml", "ground_plane"}, // 仿真有坡, 与定位一致
        {"vanjee722.yaml", "none"},                      // 保持原有建图行为
    };
    const std::string dir = std::string(ROSIWIT_SLAM_ROS2_CONFIG_DIR) + "/";
    for (const Expect& e : table) {
        const YAML::Node n = YAML::LoadFile(dir + e.file);
        SCOPED_TRACE(e.file);
        std::map<std::string, std::string> leaves;
        flatten(n, "", &leaves);
        ASSERT_FALSE(leaves.empty());
        for (const auto& kv : leaves) {
            for (const char* legacy : {"init_z", "ground_follow_z", "planar_lock_enable", "planar_lock_z",
                                       "planar_lock_roll_pitch", "imu_init_samples", "imu_init_num",
                                       "wheel_min_span", "wheel_max_span"}) {
                EXPECT_EQ(kv.first.find(legacy), std::string::npos) << "旧键仍在出厂配置里: " << kv.first;
            }
        }
        EXPECT_TRUE(n["mapping"]["frontend"]["imu_calib_samples"]) << "缺 mapping.frontend.imu_calib_samples";
        const YAML::Node planar = n["mapping"]["frontend"]["planar"];
        ASSERT_TRUE(planar) << "缺 mapping.frontend.planar";
        ASSERT_TRUE(planar.IsMap());
        EXPECT_EQ(planar.size(), 3u) << "只有 mode / z / sensor_height 三个键 (定位侧的 lock_roll_pitch 等不搬过来)";
        ASSERT_TRUE(planar["mode"]);
        EXPECT_EQ(planar["mode"].as<std::string>(), e.mode);
        ASSERT_TRUE(planar["z"]);
        ASSERT_TRUE(planar["sensor_height"]);
        EXPECT_DOUBLE_EQ(planar["z"].as<double>(), 0.0);
        EXPECT_DOUBLE_EQ(planar["sensor_height"].as<double>(), 0.0);
        // 配了定位 planar.mode 的: 出厂默认与建图取同一个值
        if (n["localization"] && n["localization"]["planar"] && n["localization"]["planar"]["mode"]) {
            EXPECT_EQ(n["localization"]["planar"]["mode"].as<std::string>(), e.mode);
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
