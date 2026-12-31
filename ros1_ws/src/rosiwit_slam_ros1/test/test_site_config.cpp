// 现场配置覆盖 (机器自带的配置叠在出厂默认上) 的单元测试
//
// 背景 (2026-12-06): default.yaml 是出厂默认, 随版本覆盖; 现场调参 (14004361 有 16 处) 以前只能
// 直接改安装目录里的 default.yaml, 每次升级都要人工做三方合并, 合错就丢调参。
// 改成: 机器自己的配置放 /opt/xzrobot/configs/rosiwit_slam/config.yaml, 启动时叠在默认上。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <dirent.h>
#include <fstream>
#include <algorithm>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "engine/sensor_height.h"
#include "engine/site_config.h"

using namespace rosiwit_slam_ros1;

namespace {

std::string makeTempDir() {
    const std::string base = "/tmp/site_config_test_XXXXXX";
    std::vector<char> buf(base.begin(), base.end());
    buf.push_back('\0');
    const char* d = ::mkdtemp(buf.data());
    return d ? std::string(d) : std::string("/tmp");
}

void writeFile(const std::string& path, const std::string& text) {
    std::ofstream f(path, std::ios::trunc);
    f << text;
}

struct Fixture {
    std::string dir;
    std::string factory;
    Fixture() : dir(makeTempDir()), factory(dir + "/default.yaml") {
        writeFile(factory,
            "global:\n"
            "  debug_publish: true\n"
            "  input:\n"
            "    imu_topic: \"/imu\"\n"
            "    acc_scale: 1.0\n"
            "localization:\n"
            "  matcher:\n"
            "    inlier_dist: 0.3\n"
            "    max_iterations: 50\n"
            "    mode: strict\n"
            "  corridor:\n"
            "    enabled: true\n"
            "  elevator:\n"
            "    mode: amcl\n"
            "  frames: [a, b]\n"
            "  r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n");
    }
    ~Fixture() {
        std::remove(factory.c_str());
        ::rmdir(dir.c_str());
    }
};

struct Loaded {
    YAML::Node node;
    SiteConfigReport report;
    bool ok = false;
};

Loaded load(const Fixture& fx, const std::string& site) {
    Loaded l;
    l.ok = loadEffectiveConfig(fx.factory, site, l.node, l.report);
    return l;
}

}  // namespace

TEST(SiteConfig, DefaultLocationPointsToExternalConfigPath) {
    EXPECT_STREQ(kDefaultSiteConfigPath, "/opt/xzrobot/configs/rosiwit_slam/config.yaml");
}

TEST(SiteConfig, FactoryDefaultDeclaresExternalConfigPath) {
    const std::string factory = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    const YAML::Node fac = YAML::LoadFile(factory);
    ASSERT_TRUE(fac["global"] && fac["global"]["external_config"]);
    EXPECT_EQ(fac["global"]["external_config"].as<std::string>(),
              "/opt/xzrobot/configs/rosiwit_slam/config.yaml");
    EXPECT_EQ(externalConfigPathFromFactory(factory, "fallback"),
              "/opt/xzrobot/configs/rosiwit_slam/config.yaml");
}

TEST(SiteConfig, KeyframeCloudRetentionIsIndependentOfMatching) {
    const std::string factory = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    const YAML::Node defaults = YAML::LoadFile(factory)["localization"]["local_map"];
    EXPECT_FALSE(defaults["keep_keyframe_clouds"].as<bool>());
    EXPECT_FALSE(defaults["use_map_keyframes"].as<bool>());

    Fixture fx;
    const std::string site = fx.dir + "/config.yaml";
    for (bool keep : {false, true}) {
        for (bool use : {false, true}) {
            std::ostringstream yaml;
            yaml << std::boolalpha << "localization:\n  local_map:\n"
                 << "    keep_keyframe_clouds: " << keep << "\n"
                 << "    use_map_keyframes: " << use << "\n";
            writeFile(site, yaml.str());
            YAML::Node merged;
            SiteConfigReport report;
            ASSERT_TRUE(loadEffectiveConfig(factory, site, merged, report));
            EXPECT_TRUE(report.rejected.empty());
            EXPECT_TRUE(report.unknownKeys.empty());
            const YAML::Node local = merged["localization"]["local_map"];
            EXPECT_EQ(local["keep_keyframe_clouds"].as<bool>(), keep);
            EXPECT_EQ(local["use_map_keyframes"].as<bool>(), use);
        }
    }
    std::remove(site.c_str());
}

TEST(SiteConfig, FactoryExternalConfigKeyOverridesDefaultLocation) {
    Fixture fx;
    writeFile(fx.factory,
        "global:\n"
        "  external_config: \"/custom/external.yaml\"\n"
        "  debug_publish: true\n");
    EXPECT_EQ(externalConfigPathFromFactory(fx.factory, "fallback"), "/custom/external.yaml");
}

TEST(SiteConfig, FactoryExternalConfigMissingKeyUsesFallback) {
    Fixture fx;
    EXPECT_EQ(externalConfigPathFromFactory(fx.factory, "fallback"), "fallback");
}

TEST(SiteConfig, FactoryExternalConfigEmptyKeyDisablesSiteConfig) {
    Fixture fx;
    writeFile(fx.factory, "global:\n  external_config: \"\"\n");
    EXPECT_EQ(externalConfigPathFromFactory(fx.factory, "fallback"), "");
}

TEST(SiteConfig, FactoryExternalConfigInvalidYamlUsesFallback) {
    Fixture fx;
    writeFile(fx.factory, "global: [not a map\n");
    EXPECT_EQ(externalConfigPathFromFactory(fx.factory, "fallback"), "fallback");
}

TEST(SiteConfig, NoSiteFileUsesFactoryDefaults) {
    Fixture fx;
    const Loaded l = load(fx, fx.dir + "/nope");            // 不存在的路径
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::None);
    EXPECT_TRUE(l.report.path.empty());
    EXPECT_EQ(l.report.applied, 0);
    ASSERT_TRUE(l.node["localization"]["matcher"]);
    EXPECT_DOUBLE_EQ(l.node["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);
}

TEST(SiteConfig, EmptyPathMeansNoSiteConfig) {
    Fixture fx;
    const Loaded l = load(fx, "");
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::None);
    EXPECT_TRUE(l.node["global"]);
}

TEST(SiteConfig, JsonOverrideIsApplied) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json,
        "{\n"
        "  \"localization\": {\n"
        "    \"matcher\": { \"inlier_dist\": 0.4 },\n"
        "    \"corridor\": { \"enabled\": false },\n"
        "    \"elevator\": { \"mode\": \"none\" }\n"
        "  }\n"
        "}\n");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Applied);
    EXPECT_EQ(l.report.path, json);
    EXPECT_EQ(l.report.applied, 3);
    EXPECT_TRUE(l.report.unknownKeys.empty());
    EXPECT_TRUE(l.report.rejected.empty());
    // 覆盖的键
    EXPECT_DOUBLE_EQ(l.node["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_FALSE(l.node["localization"]["corridor"]["enabled"].as<bool>());
    EXPECT_EQ(l.node["localization"]["elevator"]["mode"].as<std::string>(), "none");
    // 没提的兄弟键保持出厂值 (深合并, 不是整段替换)
    EXPECT_EQ(l.node["localization"]["matcher"]["max_iterations"].as<int>(), 50);
    EXPECT_EQ(l.node["localization"]["matcher"]["mode"].as<std::string>(), "strict");
    EXPECT_TRUE(l.node["global"]["debug_publish"].as<bool>());
}

TEST(SiteConfig, YamlOverrideIsApplied) {
    Fixture fx;
    const std::string yaml = fx.dir + "/config.yaml";
    writeFile(yaml,
        "localization:\n"
        "  matcher:\n"
        "    inlier_dist: 0.45\n"
        "  corridor:\n"
        "    enabled: false\n");
    const Loaded l = load(fx, yaml);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Applied);
    EXPECT_EQ(l.report.applied, 2);
    EXPECT_DOUBLE_EQ(l.node["localization"]["matcher"]["inlier_dist"].as<double>(), 0.45);
    EXPECT_FALSE(l.node["localization"]["corridor"]["enabled"].as<bool>());
}

TEST(SiteConfig, DirectorySearchPrefersYamlAndReportsIgnored) {
    Fixture fx;
    writeFile(fx.dir + "/config.json", "{\"localization\": {\"corridor\": {\"enabled\": false}}}");
    writeFile(fx.dir + "/config.yml", "localization:\n  corridor:\n    enabled: false\n");
    writeFile(fx.dir + "/config.yaml", "localization:\n  corridor:\n    enabled: true\n");
    std::vector<std::string> ignored;
    const std::string found = findSiteConfigFile(fx.dir, &ignored);
    EXPECT_EQ(found, fx.dir + "/config.yaml");
    ASSERT_EQ(ignored.size(), 2u);
    EXPECT_EQ(ignored[0], fx.dir + "/config.yml");
    EXPECT_EQ(ignored[1], fx.dir + "/config.json");
    std::remove((fx.dir + "/config.json").c_str());
    std::remove((fx.dir + "/config.yml").c_str());
    std::remove((fx.dir + "/config.yaml").c_str());
}

TEST(SiteConfig, DirectoryWithoutConfigGivesEmpty) {
    Fixture fx;
    writeFile(fx.dir + "/other.json", "{}");
    EXPECT_TRUE(findSiteConfigFile(fx.dir).empty());
    std::remove((fx.dir + "/other.json").c_str());
}

TEST(SiteConfig, SequenceIsReplacedWholesale) {
    Fixture fx;
    const std::string yaml = fx.dir + "/config.yaml";
    writeFile(yaml, "localization:\n  frames: [x]\n");
    const Loaded l = load(fx, yaml);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.applied, 1);
    const YAML::Node frames = l.node["localization"]["frames"];
    ASSERT_EQ(frames.size(), 1u);                           // 不是追加成 [a, b, x]
    EXPECT_EQ(frames[0].as<std::string>(), "x");
}

TEST(SiteConfig, DoubleMatrixKeepsPrecisionThroughOverride) {
    Fixture fx;
    const std::string yaml = fx.dir + "/config.yaml";
    writeFile(yaml, "localization:\n  r_il: [0.0, 0.123456789, 0.987654321, 0, 1, 0, 0, 0, 1]\n");
    const Loaded l = load(fx, yaml);
    ASSERT_TRUE(l.ok);
    EXPECT_NEAR(l.node["localization"]["r_il"][1].as<double>(), 0.123456789, 1e-12);
    EXPECT_NEAR(l.node["localization"]["r_il"][2].as<double>(), 0.987654321, 1e-12);
}

TEST(SiteConfig, UnknownKeyIsRecordedAndStillSet) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{\"localization\": {\"matchr\": {\"inlier_dist\": 0.4}}}");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    ASSERT_EQ(l.report.unknownKeys.size(), 1u);
    // 报第一个对不上的层级 (整组拼错时就是组名), 而不是它下面的每个叶子
    EXPECT_EQ(l.report.unknownKeys[0], "localization.matchr");
    EXPECT_DOUBLE_EQ(l.node["localization"]["matchr"]["inlier_dist"].as<double>(), 0.4);
}

TEST(SiteConfig, NonNumericStringForDoubleIsRejected) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{\"localization\": {\"matcher\": {\"inlier_dist\": \"wide\"}}}");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Applied);
    EXPECT_EQ(l.report.applied, 0);
    ASSERT_EQ(l.report.rejected.size(), 1u);
    EXPECT_NE(l.report.rejected[0].find("localization.matcher.inlier_dist"), std::string::npos)
        << l.report.rejected[0];
    EXPECT_DOUBLE_EQ(l.node["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);   // 出厂值保留
}

TEST(SiteConfig, TypeCompatibilityFollowsTheReaders) {
    // yaml-cpp 不区分带引号和不带引号的标量: 读取方对 "0.4" 和 0.4 都按 double 读。
    // 所以 "类型相容" 的口径是**按读取方的转换规则能读成出厂值的类型**, 而不是看有没有引号。
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json,
        "{\n"
        "  \"localization\": {\n"
        "    \"matcher\": { \"inlier_dist\": \"0.4\", \"mode\": 7 },\n"   // double 位给了 "0.4"; string 位给了 7
        "    \"corridor\": { \"enabled\": 1 }\n"                        // bool 位给了数字: 读取方读不了 -> 拒绝\n"
        "  }\n"
        "}\n");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.applied, 2);
    ASSERT_EQ(l.report.rejected.size(), 1u);
    EXPECT_DOUBLE_EQ(l.node["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_EQ(l.node["localization"]["matcher"]["mode"].as<std::string>(), "7");
    EXPECT_TRUE(l.node["localization"]["corridor"]["enabled"].as<bool>());
}

TEST(SiteConfig, TypeMismatchesAreRejected) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json,
        "{\n"
        "  \"global\": { \"debug_publish\": 1 },\n"           // bool 的位置给了数字
        "  \"localization\": {\n"
        "    \"matcher\": { \"max_iterations\": 50.5 },\n"    // int 给了小数
        "    \"corridor\": { \"enabled\": null },\n"          // null 没有意义
        "    \"elevator\": \"amcl\",\n"                      // 这是对象, 给了标量
        "    \"frames\": 3\n"                                // 这是数组, 给了标量\n"
        "  }\n"
        "}\n");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.applied, 0);
    EXPECT_EQ(l.report.rejected.size(), 5u) << l.report.rejected.size();
    EXPECT_TRUE(l.node["global"]["debug_publish"].as<bool>());
    EXPECT_EQ(l.node["localization"]["matcher"]["max_iterations"].as<int>(), 50);
    EXPECT_EQ(l.node["localization"]["matcher"]["mode"].as<std::string>(), "strict");
    EXPECT_TRUE(l.node["localization"]["corridor"]["enabled"].as<bool>());
    EXPECT_EQ(l.node["localization"]["elevator"]["mode"].as<std::string>(), "amcl");
    EXPECT_EQ(l.node["localization"]["frames"].size(), 2u);
}

TEST(SiteConfig, IntIsAcceptedWhereFactoryHasDouble) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{\"global\": {\"input\": {\"acc_scale\": 9}}}");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.applied, 1);
    EXPECT_DOUBLE_EQ(l.node["global"]["input"]["acc_scale"].as<double>(), 9.0);
}

TEST(SiteConfig, DoubleForIntIsRejected) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{\"localization\": {\"matcher\": {\"max_iterations\": 50.0}}}");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.applied, 0);
    EXPECT_EQ(l.report.rejected.size(), 1u);
    EXPECT_EQ(l.node["localization"]["matcher"]["max_iterations"].as<int>(), 50);
}

TEST(SiteConfig, InvalidSiteFileFallsBackToFactoryDefaults) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{\"localization\": {\"matcher\": {\"inlier_dist\": 0.4");   // 没写完
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);                                      // 调用方照常启动
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Invalid);
    EXPECT_FALSE(l.report.error.empty());
    EXPECT_EQ(l.report.path, json);
    ASSERT_TRUE(l.node["localization"]["matcher"]);
    EXPECT_DOUBLE_EQ(l.node["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);
}

TEST(SiteConfig, RootMustBeAnObject) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "[1, 2, 3]");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Invalid);
    EXPECT_NE(l.report.error.find("object"), std::string::npos) << l.report.error;
}

TEST(SiteConfig, EmptyObjectIsHarmless) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{}");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Applied);
    EXPECT_EQ(l.report.applied, 0);
    EXPECT_TRUE(l.node["global"]);
}

TEST(SiteConfig, MissingFactoryFileFails) {
    SiteConfigReport report;
    YAML::Node merged;
    EXPECT_FALSE(loadEffectiveConfig("/nonexistent/default.yaml", "", merged, report));
}

TEST(SiteConfig, FactoryFileIsNeverModified) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json, "{\"localization\": {\"matcher\": {\"inlier_dist\": 0.4}}}");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    const YAML::Node fresh = YAML::LoadFile(fx.factory);
    EXPECT_DOUBLE_EQ(fresh["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);
}

TEST(SiteConfig, WrittenYamlReadsBackTheSame) {
    Fixture fx;
    const std::string json = fx.dir + "/config.json";
    writeFile(json,
        "{\n"
        "  \"global\": { \"debug_publish\": false },\n"
        "  \"localization\": {\n"
        "    \"matcher\": { \"inlier_dist\": 0.4, \"mode\": \"a: b #c\" },\n"
        "    \"frames\": [x, \"y\", 3, 0.5, true],\n"
        "    \"r_il\": [0.0, 0.123456789, 1e-7, 0, 1, 0, 0, 0, 1],\n"
        "    \"note\": \"line1\\nline2 \\\"q\\\"\"\n"
        "  }\n"
        "}\n");
    const Loaded l = load(fx, json);
    ASSERT_TRUE(l.ok);
    // 叶子值: debug_publish, matcher.inlier_dist, matcher.mode, frames(整个数组), r_il(整个数组), note(新键)
    ASSERT_EQ(l.report.applied, 6);
    ASSERT_EQ(l.report.unknownKeys.size(), 1u);
    EXPECT_EQ(l.report.unknownKeys[0], "localization.note");
    const std::string out = fx.dir + "/effective.yaml";
    std::string error;
    ASSERT_TRUE(writeConfigYaml(l.node, out, error)) << error;
    const YAML::Node back = YAML::LoadFile(out);
    EXPECT_FALSE(back["global"]["debug_publish"].as<bool>());
    EXPECT_DOUBLE_EQ(back["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_EQ(back["localization"]["matcher"]["mode"].as<std::string>(), "a: b #c");
    ASSERT_EQ(back["localization"]["frames"].size(), 5u);
    EXPECT_EQ(back["localization"]["frames"][1].as<std::string>(), "y");
    EXPECT_EQ(back["localization"]["frames"][3].as<double>(), 0.5);
    EXPECT_TRUE(back["localization"]["frames"][4].as<bool>());
    EXPECT_NEAR(back["localization"]["r_il"][1].as<double>(), 0.123456789, 1e-12);
    EXPECT_NEAR(back["localization"]["r_il"][2].as<double>(), 1e-7, 1e-15);
    // 出厂默认的 double 写回去仍然能按 double 读
    EXPECT_DOUBLE_EQ(back["global"]["input"]["acc_scale"].as<double>(), 1.0);
    EXPECT_DOUBLE_EQ(back["localization"]["r_il"][4].as<double>(), 1.0);
    EXPECT_EQ(back["localization"]["note"].as<std::string>(), "line1\nline2 \"q\"");
    std::remove(out.c_str());
}

TEST(SiteConfig, WriteFailureIsReported) {
    Fixture fx;
    std::string error;
    EXPECT_FALSE(writeConfigYaml(YAML::Load("a: 1"), "/nonexistent/dir/x.yaml", error));
    EXPECT_FALSE(error.empty());
}

namespace {

// 叶子的规范化文本: 按读取方会得到的类型来比。
//   带引号的字符串 (yaml-cpp 给它打 "!" 标记) -> "s:" + 原文; 其它标量先试整数、再试双精度, 都不是才算字符串。
//   这样出厂默认里的 1.0 与生效文件里的 1 等价 (读取方 as<double>() 结果相同), 而 "1" (字符串) 与 1 (整数) 不等价。
std::string leafText(const YAML::Node& n) {
    if (n.IsNull()) return "null";
    if (!n.IsScalar()) return "?";                            // 不应到这里 (序列/映射已展开)
    if (n.Tag() != "!") {
        int i = 0;
        if (YAML::convert<int>::decode(n, i)) return "i:" + std::to_string(i);
        double d = 0.0;
        if (YAML::convert<double>::decode(n, d)) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "d:%.17g", d);
            return buf;
        }
    }
    return "s:" + n.Scalar();
}

// 把一棵 YAML 树摊平成 "路径 -> 叶子的规范化文本"。顺序不参与比较 (读取方不关心键的顺序)。
void flatten(const YAML::Node& n, const std::string& pre, std::map<std::string, std::string>& out) {
    if (n.IsMap()) {
        for (const auto& it : n) flatten(it.second, pre + it.first.as<std::string>() + ".", out);
    } else if (n.IsSequence()) {
        for (size_t i = 0; i < n.size(); ++i) flatten(n[i], pre + std::to_string(i) + ".", out);
    } else {
        out[pre.substr(0, pre.size() - 1)] = leafText(n);
    }
}

}  // namespace

TEST(SiteConfig, EffectiveFileReadsExactlyLikeFactoryPlusSite) {
    // 有现场配置时, 设备上**每一个**配置值都要经过"重新生成 YAML"这一步 (yaml-cpp 再输出一遍)。
    // 这里对整份真实的出厂默认做核对: 读生效文件得到的每一个叶子值, 必须和
    // "直接读出厂默认, 再叠上同样的覆盖" 完全一样。哪怕只差一个值, 都等于悄悄改了出厂默认。
    const std::string factory = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    const YAML::Node fac = YAML::LoadFile(factory);
    const std::string dir = makeTempDir();

    // 覆盖五种类型; 取值都和出厂默认不同 (否则这条用例等于没测)。出厂值已对照 default.yaml 核实。
    const std::string site = dir + "/config.json";
    writeFile(site,
        "{\n"
        "  \"global\": { \"extrinsics\": { \"imu_lidar_translation\": [0.1, 0.2, 0.3] }, "
        "  \"input\": { \"acc_scale\": 9 } },\n"                  // 整数 (出厂 1.0)
        "  \"localization\": {\n"
        "    \"matcher\": { \"inlier_dist\": 0.4 },\n"                          // 双精度 (出厂 0.3)
        "    \"corridor\": { \"enabled\": false },\n"                           // 布尔 (出厂 true)
        "    \"elevator\": { \"provider\": \"none\" }\n"                        // 字符串 (出厂 ndt)
        "  }\n"
        "}\n");
    ASSERT_DOUBLE_EQ(fac["global"]["input"]["acc_scale"].as<double>(), 1.0);
    ASSERT_DOUBLE_EQ(fac["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);
    ASSERT_TRUE(fac["localization"]["corridor"]["enabled"].as<bool>());
    ASSERT_EQ(fac["localization"]["elevator"]["provider"].as<std::string>(), "ndt");
    ASSERT_EQ(fac["global"]["extrinsics"]["imu_lidar_translation"].size(), 3u);                         // 出厂 [0.0, 0.0, 0.0], 与覆盖 [0.1, 0.2, 0.3] 不同
    ASSERT_DOUBLE_EQ(fac["global"]["extrinsics"]["imu_lidar_translation"][2].as<double>(), 0.0);

    YAML::Node merged;
    SiteConfigReport report;
    ASSERT_TRUE(loadEffectiveConfig(factory, site, merged, report));
    ASSERT_EQ(report.applied, 5);
    ASSERT_TRUE(report.rejected.empty()) << (report.rejected.empty() ? std::string() : report.rejected[0]);
    ASSERT_TRUE(report.unknownKeys.empty())
        << (report.unknownKeys.empty() ? std::string() : report.unknownKeys[0]);
    const std::string out = dir + "/effective.yaml";
    std::string error;
    ASSERT_TRUE(writeConfigYaml(merged, out, error)) << error;

    YAML::Node expected = fac;                                  // 出厂默认 + 同样的 5 个覆盖
    expected["global"]["extrinsics"]["imu_lidar_translation"] = YAML::Load("[0.1, 0.2, 0.3]");
    expected["global"]["input"]["acc_scale"] = 9;
    expected["localization"]["matcher"]["inlier_dist"] = 0.4;
    expected["localization"]["corridor"]["enabled"] = false;
    expected["localization"]["elevator"]["provider"] = "none";

    std::map<std::string, std::string> got, want;
    flatten(YAML::LoadFile(out), "", got);
    flatten(expected, "", want);
    ASSERT_FALSE(want.empty());
    std::vector<std::string> diffs;
    for (const auto& kv : want) {
        const auto it = got.find(kv.first);
        if (it == got.end()) diffs.push_back("missing in effective file: " + kv.first);
        else if (it->second != kv.second) diffs.push_back(kv.first + ": expected " + kv.second + ", got " + it->second);
    }
    for (const auto& kv : got) {
        if (!want.count(kv.first)) diffs.push_back("extra in effective file: " + kv.first + " = " + kv.second);
    }
    for (size_t i = 0; i < diffs.size() && i < 20; ++i) ADD_FAILURE() << diffs[i];
    EXPECT_TRUE(diffs.empty()) << diffs.size() << " of " << want.size() << " leaves differ";
    std::remove(out.c_str());
    std::remove(site.c_str());
    ::rmdir(dir.c_str());
}

TEST(SiteConfig, RealFactoryAndRealSiteConfigApplyCleanly) {
    // 出厂默认 = 仓库里的 default.yaml; 现场配置 = 14004361 的那份 (2026-12-06 由"设备现装 vs 出厂默认"比对生成)。
    // 以后有人改了出厂默认里的键名/类型, 这里会以 unknown / rejected 的形式报出来 —— 那意味着现场配置会静默失效。
    static const char* kSite14004361 =
        "{\n"
        "  \"localization\": {\n"
        "    \"accept\": { \"mode\": 1 },\n"
        "    \"corridor\": { \"relock_enabled\": false },\n"
        "    \"experimental\": {\n"
        "      \"corridor_landmark\": {\n"
        "        \"enabled\": true, \"max_offset_m\": 6.0, \"search_radius_m\": 8.0, \"shadow\": false\n"
        "      }\n"
        "    },\n"
        "    \"fusion\": { \"trans_update_mode\": 1 },\n"
        "    \"local_map\": { \"max_keyframes\": 96 },\n"
        "    \"maintainer\": { \"max_rmse\": 0.25, \"write_min_fitness\": 0.75 },\n"
        "    \"matcher\": { \"inlier_dist\": 0.4, \"match_z_min\": -10.0 },\n"
        "    \"session_map\": { \"enabled\": false, \"max_keyframes\": 96 },\n"
        "    \"submap\": { \"enabled\": false }\n"
        "  }\n"
        "}\n";
    const std::string dir = makeTempDir();
    const std::string site = dir + "/config.json";
    writeFile(site, kSite14004361);
    SiteConfigReport report;
    YAML::Node merged;
    const std::string factory = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    ASSERT_TRUE(loadEffectiveConfig(factory, site, merged, report));
    EXPECT_EQ(report.state, SiteConfigReport::State::Applied);
    // submap.enabled and session_map.enabled address the same switch.
    EXPECT_EQ(report.applied, 14);
    EXPECT_TRUE(report.unknownKeys.empty())
        << (report.unknownKeys.empty() ? std::string() : report.unknownKeys[0]);
    EXPECT_TRUE(report.rejected.empty())
        << (report.rejected.empty() ? std::string() : report.rejected[0]);
    ASSERT_TRUE(merged["localization"]["matcher"]);
    EXPECT_DOUBLE_EQ(merged["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_EQ(merged["localization"]["matcher"]["match_z_min"].as<double>(), -10.0);
    EXPECT_FALSE(merged["localization"]["session_map"]["enabled"].as<bool>());
    EXPECT_FALSE(merged["localization"]["submap"]);
    EXPECT_EQ(merged["localization"]["accept"]["mode"].as<int>(), 1);
    EXPECT_TRUE(merged["localization"]["corridor"]["reflector_landmark"]["enabled"].as<bool>());
    EXPECT_FALSE(merged["localization"]["experimental"] &&
                 merged["localization"]["experimental"]["corridor_landmark"]);
    // 写成 YAML (核心读的那份) 再读回来, 覆盖值不变、没提到的键仍是出厂值
    const std::string out = dir + "/effective.yaml";
    std::string error;
    ASSERT_TRUE(writeConfigYaml(merged, out, error)) << error;
    const YAML::Node back = YAML::LoadFile(out);
    const YAML::Node fac = YAML::LoadFile(factory);
    EXPECT_DOUBLE_EQ(back["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_DOUBLE_EQ(back["localization"]["matcher"]["voxel_resolution"].as<double>(),
                     fac["localization"]["matcher"]["voxel_resolution"].as<double>());
    EXPECT_EQ(back["global"]["input"]["imu_topic"].as<std::string>(),
              fac["global"]["input"]["imu_topic"].as<std::string>());
    std::remove(out.c_str());
    std::remove(site.c_str());
    ::rmdir(dir.c_str());
}

// 出厂默认里 /scan_f_map 的高度带在 global.output 下 (2026-12-09 从顶层移入; 旧位置不再读)。
// 配置随版本走, 不做新旧位置兼容; 现场覆盖的路径也随之是 global.output.scan_f_map.*。
TEST(SiteConfig, FactoryScanFBandLivesUnderGlobalOutput) {
    const YAML::Node fac = YAML::LoadFile(std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml");
    ASSERT_TRUE(fac["global"] && fac["global"]["output"] && fac["global"]["output"]["scan_f_map"])
        << "global.output.scan_f_map missing";
    EXPECT_DOUBLE_EQ(fac["global"]["output"]["scan_f_map"]["z_min"].as<double>(), 0.15);
    EXPECT_DOUBLE_EQ(fac["global"]["output"]["scan_f_map"]["z_max"].as<double>(), 2.5);
    EXPECT_FALSE(fac["scan_f_map"]) << "top-level scan_f_map must be gone";
    EXPECT_FALSE(fac["global"]["scan_f_map"])
        << "global.scan_f_map must be gone (the key lives in global.output.scan_f_map)";
}

// 2026-12-28: 出厂默认关闭 AMCL 线、开启 NDT 线 (电梯 provider=ndt, 3D 点云压扁).
TEST(SiteConfig, FactoryDefaultUsesNdtForElevatorWithAmclOff) {
    const YAML::Node n = YAML::LoadFile(std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml");
    const YAML::Node loc = n["localization"];
    ASSERT_TRUE(loc && loc["amcl"] && loc["ndt"] && loc["elevator"]);
    EXPECT_FALSE(loc["amcl"]["enabled"].as<bool>());
    EXPECT_TRUE(loc["ndt"]["enabled"].as<bool>());
    EXPECT_EQ(loc["ndt"]["source"].as<std::string>(), "3d_projection");
    EXPECT_EQ(loc["elevator"]["provider"].as<std::string>(), "ndt");
    EXPECT_FALSE(loc["corridor"]["use_2d_assist"].as<bool>());
}

TEST(SiteConfig, FactoryGroupsAndLegacySiteOverrides) {
    const std::string factory = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    const auto f = YAML::LoadFile(factory);
    ASSERT_EQ(f.size(), 4u);
    for (const char* section : {"global", "localization", "mapping", "diagnostics"})
        ASSERT_TRUE(f[section].IsMap());
    EXPECT_FALSE(f["global"]["vision"]["enabled"].as<bool>());
    const auto loc = f["localization"];
    EXPECT_FALSE(loc["submap"]);
    EXPECT_FALSE(loc["motion_prior"]["use_odom"]);
    EXPECT_FALSE(loc["matcher"]["use_huber"]);
    EXPECT_EQ(loc["session_map"]["anchor_patience"].as<int>(), 5);
    EXPECT_EQ(loc["maintainer"]["working_map_save_min"].as<int>(), 60);
    EXPECT_DOUBLE_EQ(loc["motion"]["odom_vel_min_span"].as<double>(), 0.08);
    Fixture fx;
    const auto site = fx.dir + "/config.yaml";
    writeFile(site, R"(
vision: {enabled: true, vo_topic: /old}
global:
  vision: {vo_topic: /new}
localization:
  submap: {enabled: false, anchor_patience: 7}
  maintainer: {override_base: true, persistency_miss_confirm: 4}
  session_map: {enabled: true}
  pipeline: {working_map_save_min: 12, session_flush_anchor_s: 45, working_grid: true}
  motion_prior: {odom_vel_min_span: 0.12}
  fusion: {gravity: bad}
  matcher: {target_voxel: 0.45}
mapping:
  grid: {realtime_resolution: 0.08, realtime_close_radius: bad}
)");
    SiteConfigReport report;
    YAML::Node merged;
    ASSERT_TRUE(loadEffectiveConfig(factory, site, merged, report));
    ASSERT_EQ(report.state, SiteConfigReport::State::Applied) << report.error;
    EXPECT_TRUE(report.unknownKeys.empty());
    EXPECT_EQ(report.rejected.size(), 2u);
    const auto m = merged["localization"];
    EXPECT_TRUE(merged["global"]["vision"]["enabled"].as<bool>());
    EXPECT_EQ(merged["global"]["vision"]["vo_topic"].as<std::string>(), "/new");
    EXPECT_TRUE(m["session_map"]["enabled"].as<bool>());
    EXPECT_EQ(m["session_map"]["anchor_patience"].as<int>(), 7);
    EXPECT_EQ(m["session_map"]["session_flush_anchor_s"].as<int>(), 45);
    EXPECT_EQ(m["maintainer"]["working_map_save_min"].as<int>(), 12);
    EXPECT_TRUE(m["maintainer"]["working_grid"].as<bool>());
    EXPECT_FALSE(m["maintainer"]["override_base"]);
    EXPECT_FALSE(m["maintainer"]["persistency_miss_confirm"]);
    EXPECT_DOUBLE_EQ(m["motion_prior"]["odom_vel_min_span"].as<double>(), 0.12);
    EXPECT_FALSE(m["fusion"]["gravity"]);
    EXPECT_DOUBLE_EQ(m["motion"]["gravity"].as<double>(), 9.81);
    EXPECT_DOUBLE_EQ(m["matcher"]["target_voxel"].as<double>(), 0.45);
    EXPECT_DOUBLE_EQ(merged["mapping"]["grid"]["realtime_resolution"].as<double>(), 0.08);
    EXPECT_FALSE(merged["mapping"]["grid"]["realtime_close_radius"]);
    std::remove(site.c_str());
}

// ---------------- 落盘: 决定核心/接口层读哪个文件 ----------------

TEST(SiteConfig, NoSiteConfigMeansFactoryPathAndNothingWritten) {
    Fixture fx;
    const std::string outDir = fx.dir + "/out";
    SiteConfigReport report;
    std::string error = "stale";
    const std::string eff = materializeEffectiveConfig(fx.factory, "", outDir, report, error);
    EXPECT_EQ(eff, fx.factory);
    EXPECT_EQ(report.state, SiteConfigReport::State::None);
    EXPECT_TRUE(error.empty());
    struct stat st;
    EXPECT_NE(::stat(outDir.c_str(), &st), 0);              // 连目录都不用建
}

TEST(SiteConfig, MergedConfigIsWrittenAndReturned) {
    Fixture fx;
    writeFile(fx.dir + "/config.json", "{\"localization\": {\"matcher\": {\"inlier_dist\": 0.4}}}");
    const std::string outDir = fx.dir + "/out";
    SiteConfigReport report;
    std::string error;
    const std::string eff = materializeEffectiveConfig(fx.factory, fx.dir, outDir, report, error) ;
    ASSERT_TRUE(error.empty()) << error;
    EXPECT_EQ(report.state, SiteConfigReport::State::Applied);
    EXPECT_EQ(report.applied, 1);
    EXPECT_NE(eff, fx.factory);
    EXPECT_EQ(eff.find(outDir + "/config.effective."), 0u) << eff;
    // 核心读到的文件: 覆盖生效, 其余是出厂值
    const YAML::Node n = YAML::LoadFile(eff);
    EXPECT_DOUBLE_EQ(n["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_EQ(n["localization"]["matcher"]["max_iterations"].as<int>(), 50);
    EXPECT_EQ(n["localization"]["elevator"]["mode"].as<std::string>(), "amcl");
    std::remove(eff.c_str());
    ::rmdir(outDir.c_str());
    std::remove((fx.dir + "/config.json").c_str());
}

TEST(SiteConfig, EmptyOverlayIsNotWritten) {
    // 现场文件是空的 {}: 没有任何覆盖, 不必生成文件, 直接读出厂默认
    Fixture fx;
    writeFile(fx.dir + "/config.json", "{}");
    const std::string outDir = fx.dir + "/out";
    SiteConfigReport report;
    std::string error;
    const std::string eff = materializeEffectiveConfig(fx.factory, fx.dir, outDir, report, error);
    EXPECT_EQ(eff, fx.factory);
    EXPECT_EQ(report.applied, 0);
    std::remove((fx.dir + "/config.json").c_str());
}

TEST(SiteConfig, InvalidSiteFileKeepsFactoryPathAndWritesNothing) {
    Fixture fx;
    writeFile(fx.dir + "/config.json", "{not json");
    const std::string outDir = fx.dir + "/out";
    SiteConfigReport report;
    std::string error;
    const std::string eff = materializeEffectiveConfig(fx.factory, fx.dir, outDir, report, error);
    EXPECT_EQ(eff, fx.factory);
    EXPECT_EQ(report.state, SiteConfigReport::State::Invalid);
    EXPECT_FALSE(report.error.empty());
    struct stat st;
    EXPECT_NE(::stat(outDir.c_str(), &st), 0);
    std::remove((fx.dir + "/config.json").c_str());
}

TEST(SiteConfig, UnwritableOutputDirFallsBackToTmp) {
    Fixture fx;
    writeFile(fx.dir + "/config.json", "{\"localization\": {\"matcher\": {\"inlier_dist\": 0.4}}}");
    SiteConfigReport report;
    std::string error;
    const std::string eff = materializeEffectiveConfig(fx.factory, fx.dir, "/nonexistent/nope", report, error);
    ASSERT_TRUE(error.empty()) << error;
    EXPECT_EQ(eff.find("/tmp/rosiwit_slam/config.effective."), 0u) << eff;
    EXPECT_TRUE(YAML::LoadFile(eff)["localization"]["matcher"]);
    std::remove(eff.c_str());
    std::remove((fx.dir + "/config.json").c_str());
}

// ---------------- 建图传感器离地高度: mapping.frontend.planar.sensor_height (2026-12-10) ----------------
// 高度是安装外参的一部分 (TF base_footprint <- 传感器 的 z), 随机型变, 不写在 yaml 里: ROS1 层按 TF 推导后
// 写进核心要读的那份配置, 优先于 yaml 里的值; 只有在没有 TF 时 (离线包) 才用配置值。
// 文档: docs/superpowers/specs/2026-12-10-config-naming-align-design.md

// 生效配置的落盘位置: <dir>/config.effective.<pid>.yaml, 目录不存在就建
TEST(SiteConfig, EffectiveConfigPathNamesTheFileInTheGivenDir) {
    const std::string dir = makeTempDir() + "/out";
    std::string error = "stale";
    const std::string p = site_config_detail::effectiveConfigPath(dir, error);
    EXPECT_TRUE(error.empty()) << error;
    EXPECT_EQ(p.find(dir + "/config.effective."), 0u) << p;
    EXPECT_NE(p.find("." + std::to_string(static_cast<int>(::getpid())) + ".yaml"), std::string::npos) << p;
    struct stat st;
    EXPECT_EQ(::stat(dir.c_str(), &st), 0);
    ::rmdir(dir.c_str());
    ::rmdir(dir.substr(0, dir.size() - 4).c_str());
}

// 写进核心要读的配置: 只多/改这一个叶子; 基底文件 (出厂默认 / 现场配置) 原样不动
TEST(SiteConfig, SensorHeightIsInjectedIntoEffectiveConfig) {
    Fixture fx;
    const std::string base = fx.dir + "/base.yaml";
    writeFile(base,
        "global:\n"
        "  startup_mode: mapping\n"
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n"
        "    planar:\n"
        "      mode: lock_zrp\n"
        "      z: 0.0\n"
        "      sensor_height: 0.0\n");
    std::string error = "stale";
    const std::string out = materializeConfigWithSensorHeight(base, 1.044, fx.dir + "/out", error);
    EXPECT_TRUE(error.empty()) << error;
    EXPECT_NE(out, base);
    EXPECT_EQ(out.find(fx.dir + "/out/config.effective."), 0u) << out;
    const YAML::Node n = YAML::LoadFile(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_EQ(n["mapping"]["frontend"]["planar"]["mode"].as<std::string>(), "lock_zrp");
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["z"].as<double>(), 0.0);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "mapping");
    const YAML::Node b = YAML::LoadFile(base);
    EXPECT_DOUBLE_EQ(b["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.0);
    std::remove(out.c_str());
    ::rmdir((fx.dir + "/out").c_str());
}

// 基底里没有 mapping.frontend.planar: 补出来; 定位侧的同名块 (两边分别配置) 和其它叶子不动
TEST(SiteConfig, RuntimeImuLidarOverrideUsesRowMajorAndPreservesFactory) {
    Fixture fx;
    const Eigen::Matrix3d r = Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Vector3d t(.1, .2, -.04);
    std::string error;
    for (double height : {0., .96}) {
        const auto out = materializeConfigWithSensorHeight(fx.factory, height, fx.dir, error, &r, &t);
        ASSERT_TRUE(error.empty()) << error;
        ASSERT_NE(out, fx.factory);
        const auto config = YAML::LoadFile(out);
        const auto ext = config["global"]["extrinsics"];
        for (int i = 0; i < 9; ++i)
            EXPECT_NEAR(ext["imu_lidar_rotation"][i].as<double>(), r(i / 3,i % 3), 1e-9);
        for (int i = 0; i < 3; ++i)
            EXPECT_NEAR(ext["imu_lidar_translation"][i].as<double>(), t(i), 1e-9);
        if (height > 0.) EXPECT_DOUBLE_EQ(config["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), height);
        else EXPECT_FALSE(config["mapping"]);
        std::remove(out.c_str());
    }
    const auto factory = YAML::LoadFile(fx.factory);
    EXPECT_FALSE(factory["global"]["extrinsics"]);
}

TEST(SiteConfig, SensorHeightInjectionCreatesMissingPlanarBlock) {
    Fixture fx;   // 夹具的出厂默认里没有 mapping 段
    std::string error;
    const std::string out = materializeConfigWithSensorHeight(fx.factory, 0.968, fx.dir, error);
    ASSERT_TRUE(error.empty()) << error;
    const YAML::Node n = YAML::LoadFile(out);
    ASSERT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.968);
    EXPECT_FALSE(n["mapping"]["frontend"]["planar"]["mode"]);
    EXPECT_FALSE(n["localization"]["planar"]);
    EXPECT_DOUBLE_EQ(n["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);
    EXPECT_EQ(n["global"]["input"]["imu_topic"].as<std::string>(), "/imu");
    std::remove(out.c_str());
}

// 真实的出厂默认: 重新生成 YAML 后, 除目标键外逐叶子不变 (与 EffectiveFileReadsExactlyLikeFactoryPlusSite 同一个口径)
TEST(SiteConfig, SensorHeightInjectionKeepsEveryOtherLeafOfTheFactoryConfig) {
    const std::string factory = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    const std::string dir = makeTempDir();
    std::string error;
    const std::string out = materializeConfigWithSensorHeight(factory, 1.044, dir, error);
    ASSERT_TRUE(error.empty()) << error;
    const std::string key = "mapping.frontend.planar.sensor_height";
    std::map<std::string, std::string> before, after;
    flatten(YAML::LoadFile(factory), "", before);
    flatten(YAML::LoadFile(out), "", after);
    ASSERT_TRUE(after.count(key)) << "target leaf missing";
    EXPECT_DOUBLE_EQ(YAML::LoadFile(out)["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    // 目标键的值本来就该变: 从两边的比较里剔除, 其余逐叶子比
    after.erase(key);
    before.erase(key);
    std::vector<std::string> diffs;
    for (const auto& kv : before) {
        const auto it = after.find(kv.first);
        if (it == after.end()) diffs.push_back("missing: " + kv.first);
        else if (it->second != kv.second) diffs.push_back(kv.first + ": expected " + kv.second + ", got " + it->second);
    }
    for (const auto& kv : after) {
        if (!before.count(kv.first)) diffs.push_back("extra: " + kv.first + " = " + kv.second);
    }
    for (size_t i = 0; i < diffs.size() && i < 20; ++i) ADD_FAILURE() << diffs[i];
    EXPECT_TRUE(diffs.empty()) << diffs.size() << " leaves differ";
    std::remove(out.c_str());
    ::rmdir(dir.c_str());
}

// 基底就是生效配置文件 (出厂 + 现场叠加后生成的那份): 原地覆盖成新内容, 现场覆盖还在
TEST(SiteConfig, SensorHeightInjectionOverwritesTheEffectiveFileInPlace) {
    Fixture fx;
    writeFile(fx.dir + "/config.json", "{\"localization\": {\"matcher\": {\"inlier_dist\": 0.4}}}");
    SiteConfigReport report;
    std::string error;
    const std::string eff = materializeEffectiveConfig(fx.factory, fx.dir, fx.dir, report, error);
    ASSERT_TRUE(error.empty()) << error;
    ASSERT_NE(eff, fx.factory);
    // 注入函数写的正是这同一个文件 (同目录、同文件名)
    std::string path_error;
    EXPECT_EQ(site_config_detail::effectiveConfigPath(fx.dir, path_error), eff) << path_error;
    const std::string out = materializeConfigWithSensorHeight(eff, 1.044, fx.dir, error);
    ASSERT_TRUE(error.empty()) << error;
    EXPECT_EQ(out, eff);
    const YAML::Node n = YAML::LoadFile(eff);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_DOUBLE_EQ(n["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_EQ(n["localization"]["matcher"]["max_iterations"].as<int>(), 50);
    // 目录里没有多出别的文件 (临时文件已改名成生效文件)
    std::vector<std::string> entries;
    if (DIR* d = ::opendir(fx.dir.c_str())) {
        while (struct dirent* e = ::readdir(d)) {
            const std::string name = e->d_name;
            if (name != "." && name != "..") entries.push_back(name);
        }
        ::closedir(d);
    }
    std::sort(entries.begin(), entries.end());
    std::vector<std::string> expected = {"config.json", "default.yaml", eff.substr(fx.dir.size() + 1)};
    std::sort(expected.begin(), expected.end());
    EXPECT_EQ(entries, expected);
    std::remove(eff.c_str());
    std::remove((fx.dir + "/config.json").c_str());
}

// 高度不可用 (TF 写反 / 帧名对错 / URDF 给 0 / 离谱值 / 小得不真实): 不注入, 原样返回基底路径, 不写任何文件
TEST(SiteConfig, UnusableSensorHeightIsNotInjected) {
    Fixture fx;
    const double bad[] = {0.0, -1.0, 0.02, 0.049, 5.0, 50.0, std::nan(""),
                          std::numeric_limits<double>::infinity()};
    for (double h : bad) {
        std::string error;
        EXPECT_EQ(materializeConfigWithSensorHeight(fx.factory, h, fx.dir, error), fx.factory) << h;
        EXPECT_FALSE(error.empty()) << h;
    }
    // 下限本身可用
    std::string error;
    const std::string ok = materializeConfigWithSensorHeight(fx.factory, kMinSensorHeight, fx.dir, error);
    ASSERT_TRUE(error.empty()) << error;
    EXPECT_NE(ok, fx.factory);
    std::remove(ok.c_str());
    // 基底读不了: 同样原样返回, 原因在 error 里
    const std::string missing = fx.dir + "/nope.yaml";
    EXPECT_EQ(materializeConfigWithSensorHeight(missing, 1.044, fx.dir, error), missing);
    EXPECT_FALSE(error.empty()) << error;
    // 不可用的那几次没有写下任何文件 (上面的 ok 是下限那一次写的, 已删)
    struct stat st;
    EXPECT_NE(::stat((fx.dir + "/out").c_str(), &st), 0);
}

// 基底写坏了 (mapping / frontend / planar 不是映射): 不注入, 不把坏配置改得更坏, 更不能抛异常到节点构造函数里
TEST(SiteConfig, SensorHeightInjectionRefusesAMalformedBase) {
    const char* bad[] = {
        "mapping: none\n",
        "mapping:\n  frontend: fast_lio2_frontend\n",
        "mapping:\n  frontend:\n    planar: lock_zrp\n",
        "- a\n- b\n",
        "just a scalar\n",
    };
    for (const char* text : bad) {
        Fixture fx;
        const std::string base = fx.dir + "/base.yaml";
        writeFile(base, text);
        std::string error;
        EXPECT_EQ(materializeConfigWithSensorHeight(base, 1.044, fx.dir, error), base) << text;
        EXPECT_FALSE(error.empty()) << text << "\n" << error;
        // 基底文件一个字节都没动
        std::ifstream f(base);
        std::stringstream ss;
        ss << f.rdbuf();
        EXPECT_EQ(ss.str(), text);
    }
}

TEST(SiteConfig, UnwritableDirFallsBackToTmpForSensorHeight) {
    Fixture fx;
    std::string error;
    const std::string out = materializeConfigWithSensorHeight(fx.factory, 1.044, "/nonexistent/nope", error);
    ASSERT_TRUE(error.empty()) << error;
    EXPECT_EQ(out.find(std::string(kSiteConfigFallbackDir) + "/config.effective."), 0u) << out;
    ASSERT_DOUBLE_EQ(YAML::LoadFile(out)["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    std::remove(out.c_str());
}

// 生效目录存在但不可写 (比如被别的用户先建了): 退回 /tmp, 而不是写失败后让核心读没有高度的配置
TEST(SiteConfig, ReadOnlyOutputDirFallsBackToTmp) {
    if (::geteuid() == 0) return;   // root 对 0555 的目录也写得进去, 这条用例在 root 下没有意义
    const std::string dir = makeTempDir() + "/ro";
    ASSERT_EQ(::mkdir(dir.c_str(), 0755), 0);
    ASSERT_EQ(::chmod(dir.c_str(), 0555), 0);
    std::string error;
    const std::string p = site_config_detail::effectiveConfigPath(dir, error);
    EXPECT_TRUE(error.empty()) << error;
    EXPECT_EQ(p.find(std::string(kSiteConfigFallbackDir) + "/config.effective."), 0u) << p;
    ::chmod(dir.c_str(), 0755);
    ::rmdir(dir.c_str());
    ::rmdir(dir.substr(0, dir.size() - 3).c_str());
}

// 临时路径被占着 (写不了): 原样返回基底并说明原因, 已有的生效文件原样不动 (不会被清空或写坏)
TEST(SiteConfig, SensorHeightInjectionFailsCleanlyWhenTempPathIsBlocked) {
    Fixture fx;
    const std::string out_dir = fx.dir + "/out";
    std::string error;
    const std::string p = site_config_detail::effectiveConfigPath(out_dir, error);
    ASSERT_TRUE(error.empty()) << error;
    const std::string first = materializeConfigWithSensorHeight(fx.factory, 1.044, out_dir, error);
    ASSERT_EQ(first, p) << error;                   // 已有的生效文件
    ASSERT_EQ(::mkdir((p + ".tmp").c_str(), 0755), 0);   // 用一个目录占住临时路径
    const std::string second = materializeConfigWithSensorHeight(fx.factory, 0.968, out_dir, error);
    EXPECT_EQ(second, fx.factory) << second;
    EXPECT_FALSE(error.empty()) << error;
    const YAML::Node n = YAML::LoadFile(p);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    struct stat st;
    if (::stat((p + ".tmp").c_str(), &st) == 0 && S_ISDIR(st.st_mode)) ::rmdir((p + ".tmp").c_str());
    std::remove(p.c_str());
    ::rmdir(out_dir.c_str());
}

// ---------------- 离地高度的推导规则 (engine/sensor_height.h, 无 ROS) ----------------
TEST(SensorHeight, GuardAcceptsOnlyPlausibleValues) {
    EXPECT_FALSE(usableSensorHeight(0.0));
    EXPECT_FALSE(usableSensorHeight(-0.3));
    EXPECT_FALSE(usableSensorHeight(0.049));      // 小得不真实: URDF 画错 (比如把雷达画在底盘上)
    EXPECT_TRUE(usableSensorHeight(0.05));
    EXPECT_TRUE(usableSensorHeight(0.968));
    EXPECT_TRUE(usableSensorHeight(1.044));
    EXPECT_FALSE(usableSensorHeight(5.0));
    EXPECT_FALSE(usableSensorHeight(std::nan("")));
    EXPECT_FALSE(usableSensorHeight(std::numeric_limits<double>::infinity()));
}

// 核心的状态原点是 IMU body: 高度 = footprint <- IMU 的 z。外参是单位阵 (IMU 与雷达同轴) 时就是雷达的高度
TEST(SensorHeight, IdentityExtrinsicGivesTheLidarHeight) {
    EXPECT_DOUBLE_EQ(sensorHeightAboveFootprint(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.512, 0.0, 1.044),
                                                Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()), 1.044);
}

// IMU 不在雷达原点: 先在雷达系里换算 (imu <- lidar)^-1, 再转到 footprint 系 —— 雷达的安装旋转要带上
TEST(SensorHeight, ImuOffsetIsComposedThroughTheLidarFrame) {
    const Eigen::Vector3d t_foot_lidar(0.5, 0.0, 1.0);           // 雷达原点离地 1.0 m
    // 两个坐标系姿态一致 (没有旋转), T(imu <- lidar) 平移 (0, 0, -0.3): 雷达原点在 IMU 系下方 0.3 m -> IMU 比雷达高 0.3 m
    EXPECT_DOUBLE_EQ(sensorHeightAboveFootprint(Eigen::Matrix3d::Identity(), t_foot_lidar,
                                                Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.0, -0.3)), 1.3);
    // 雷达绕 x 翻 90° (雷达系的 +y 朝上); T(imu <- lidar) 平移 (0, 0.2, 0): 雷达原点在 IMU 系 +y 0.2 m 处
    // -> IMU 在雷达系 -y 0.2 m 处 -> 雷达系的 -y 是 footprint 系向下 -> IMU 比雷达低 0.2 m
    const Eigen::Matrix3d R_foot_lidar = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix();
    EXPECT_DOUBLE_EQ(sensorHeightAboveFootprint(R_foot_lidar, t_foot_lidar, Eigen::Matrix3d::Identity(),
                                                Eigen::Vector3d(0.0, 0.2, 0.0)), 0.8);
}

// ---------------- 出厂配置的键名契约 (2026-12-10) ----------------
// 同一个意思的键, 建图和定位两边用同一个名字 (设计: 2026-12-10-config-naming-align-design.md)。
//   * 出厂 yaml 里不再有建图侧的旧键 (核心已不读, 留着只会误导);
//   * mapping.frontend.planar.mode 是合法枚举值;
//   * 出厂默认下建图模式与定位模式取同一个值 (localization.planar.mode)。
TEST(SiteConfig, FactoryConfigsUseAlignedMappingPlanarKeys) {
    for (const char* f : {"default.yaml", "simulation.yaml"}) {
        const YAML::Node n = YAML::LoadFile(std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/" + f);
        SCOPED_TRACE(f);
        std::map<std::string, std::string> leaves;
        flatten(n, "", leaves);
        ASSERT_FALSE(leaves.empty());
        for (const auto& kv : leaves) {
            for (const char* legacy : {"init_z", "ground_follow_z", "planar_lock_enable", "planar_lock_z",
                                       "planar_lock_roll_pitch", "imu_init_samples", "imu_init_num",
                                       "wheel_min_span", "wheel_max_span"}) {
                EXPECT_EQ(kv.first.find(legacy), std::string::npos) << "旧键仍在出厂配置里: " << kv.first;
            }
        }
        // 改名后的三个键在 (以前是 imu_init_samples / wheel_min_span / wheel_max_span)
        EXPECT_TRUE(n["mapping"]["frontend"]["imu_calib_samples"]) << "缺 mapping.frontend.imu_calib_samples";
        const YAML::Node planar = n["mapping"]["frontend"]["planar"];
        ASSERT_TRUE(planar) << "缺 mapping.frontend.planar";
        ASSERT_TRUE(planar.IsMap());
        ASSERT_TRUE(planar["mode"]);
        const std::string mm = planar["mode"].as<std::string>();
        EXPECT_TRUE(mm == "none" || mm == "lock_zrp" || mm == "ground_plane") << mm;
        EXPECT_TRUE(planar["z"]);
        EXPECT_TRUE(planar["sensor_height"]);
        EXPECT_DOUBLE_EQ(planar["z"].as<double>(), 0.0);
        // 出厂默认: 建图模式 == 定位模式 (两边分别配置, 值可以不同; 出厂取同一个)
        const YAML::Node lmode = n["localization"]["planar"]["mode"];
        ASSERT_TRUE(lmode) << "缺 localization.planar.mode";
        EXPECT_EQ(mm, lmode.as<std::string>());
        // 定位侧的块原样在 (它的键名本来就是对齐的目标, 一个都不该被这次改动碰到)
        EXPECT_TRUE(n["localization"]["planar"]["z"]);
        EXPECT_TRUE(n["localization"]["planar"]["sensor_height"]);
    }
}

// ---- W 的单位 (2026-12-26, 任务书 2.3): 现场覆盖里的 W 键按现场那一层自己的单位换算, 再叠到出厂默认上 ----
// 旧设备上的现场文件没有 weight_scale, 里面的值是旧的 0~255 刻度; 新出厂默认已经是 0~1。
// 不按层换算的话, 现场的 8 会被当成 8.0 (越界) 或者把门槛放大 255 倍。

TEST(SiteConfigWeightUnits, LegacySiteLayerIsConvertedBeforeMerge) {
    Fixture fx;
    writeFile(fx.factory,
        "localization:\n"
        "  maintainer:\n"
        "    weight_scale: unit\n"
        "    persistency_hit_gain: 0.03137254901960784\n"     // 8/255
        "    match_w_min: 0.5019607843137255\n"                 // 128/255
        "    base_voxel_w: 0.5019607843137255\n");
    writeFile(fx.dir + "/config.yaml",
        "localization:\n"
        "  maintainer:\n"
        "    persistency_hit_gain: 8\n"                        // 旧刻度, 没有 weight_scale
        "    match_w_min: 64\n");
    const Loaded l = load(fx, fx.dir);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Applied);
    EXPECT_TRUE(l.report.rejected.empty());
    const YAML::Node mt = l.node["localization"]["maintainer"];
    ASSERT_TRUE(mt);
    EXPECT_NEAR(mt["persistency_hit_gain"].as<double>(), 8.0 / 255.0, 1e-12);
    EXPECT_NEAR(mt["match_w_min"].as<double>(), 64.0 / 255.0, 1e-12);
    EXPECT_NEAR(mt["base_voxel_w"].as<double>(), 128.0 / 255.0, 1e-12);   // 没覆盖的键保持出厂值
    EXPECT_EQ(mt["weight_scale"].as<std::string>(), "unit");
}

TEST(SiteConfigWeightUnits, InvalidSiteWeightIsRejectedAndFactoryKept) {
    Fixture fx;
    writeFile(fx.factory,
        "localization:\n"
        "  maintainer:\n"
        "    weight_scale: unit\n"
        "    persistency_hit_gain: 0.03137254901960784\n"
        "    match_w_min: 0.5019607843137255\n");
    writeFile(fx.dir + "/config.yaml",
        "localization:\n"
        "  maintainer:\n"
        "    weight_scale: unit\n"                             // 自称新单位, 却写着旧刻度的值
        "    persistency_hit_gain: 8\n"
        "    match_w_min: 64\n");                              // 64 也不在 0~1 之间
    const Loaded l = load(fx, fx.dir);
    ASSERT_TRUE(l.ok);
    EXPECT_EQ(l.report.state, SiteConfigReport::State::Applied);        // 节点照常启动
    EXPECT_EQ(l.report.rejected.size(), 2u);
    bool gain_listed = false, match_listed = false;
    for (const auto& s : l.report.rejected) {
        if (s.find("persistency_hit_gain") != std::string::npos) gain_listed = true;
        if (s.find("match_w_min") != std::string::npos) match_listed = true;
    }
    EXPECT_TRUE(gain_listed);
    EXPECT_TRUE(match_listed);
    const YAML::Node mt = l.node["localization"]["maintainer"];
    EXPECT_NEAR(mt["persistency_hit_gain"].as<double>(), 8.0 / 255.0, 1e-12);   // 出厂值保留
    EXPECT_NEAR(mt["match_w_min"].as<double>(), 128.0 / 255.0, 1e-12);
}

TEST(SiteConfigWeightUnits, SiteFileWithoutWeightKeysIsNotTouched) {
    // 现场文件只调了别的键: 不能因为单位处理而多出键或多算"已应用"的数量
    Fixture fx;
    writeFile(fx.factory,
        "localization:\n"
        "  maintainer:\n"
        "    weight_scale: unit\n"
        "    match_w_min: 0.5019607843137255\n"
        "    radius: 60.0\n");
    writeFile(fx.dir + "/config.yaml",
        "localization:\n"
        "  maintainer:\n"
        "    radius: 30.0\n");
    const Loaded l = load(fx, fx.dir);
    ASSERT_TRUE(l.ok);
    EXPECT_TRUE(l.report.rejected.empty());
    EXPECT_EQ(l.report.applied, 1);
    EXPECT_TRUE(l.report.unknownKeys.empty());
    const YAML::Node mt = l.node["localization"]["maintainer"];
    EXPECT_DOUBLE_EQ(mt["radius"].as<double>(), 30.0);
    EXPECT_EQ(mt["weight_scale"].as<std::string>(), "unit");
}

TEST(SiteConfigWeightUnits, SimulationKeepsExplicitOneMeaning) {
    // 仿真配置里显式写的 1 表示 1/255 (便于观察), 不能被换算两次
    const std::string sim = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/simulation.yaml";
    const YAML::Node n = YAML::LoadFile(sim);
    ASSERT_TRUE(n["localization"] && n["localization"]["maintainer"]);
    const YAML::Node mt = n["localization"]["maintainer"];
    ASSERT_TRUE(mt["weight_scale"]) << "simulation.yaml 必须标明单位";
    EXPECT_EQ(mt["weight_scale"].as<std::string>(), "legacy255");
    EXPECT_DOUBLE_EQ(mt["persistency_hit_gain"].as<double>(), 1.0);
    EXPECT_DOUBLE_EQ(mt["persistency_anchor"].as<double>(), 1.0);

    // 出厂默认标明的是新单位, W 键都在 0~1 之间
    const std::string def = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/default.yaml";
    const YAML::Node d = YAML::LoadFile(def);
    ASSERT_TRUE(d["localization"] && d["localization"]["maintainer"]);
    const YAML::Node dm = d["localization"]["maintainer"];
    ASSERT_TRUE(dm["weight_scale"]) << "default.yaml 必须标明单位";
    EXPECT_EQ(dm["weight_scale"].as<std::string>(), "unit");
    for (const char* key : {"base_voxel_w", "persistency_anchor", "match_w_min", "persistency_hit_gain"}) {
        ASSERT_TRUE(dm[key]) << key;
        const double v = dm[key].as<double>();
        EXPECT_GE(v, 0.0) << key;
        EXPECT_LE(v, 1.0) << key;
    }
    EXPECT_NEAR(dm["persistency_hit_gain"].as<double>(), 8.0 / 255.0, 1e-12);
    EXPECT_NEAR(dm["match_w_min"].as<double>(), 128.0 / 255.0, 1e-12);
    EXPECT_NEAR(dm["base_voxel_w"].as<double>(), 128.0 / 255.0, 1e-12);
    EXPECT_NEAR(dm["persistency_anchor"].as<double>(), 128.0 / 255.0, 1e-12);
    EXPECT_FALSE(dm["target_w_min"]);
}

// 出厂层也可能是旧刻度 (现场手改过 default.yaml、或用 simulation.yaml 当出厂配置):
// 每一层按自己的单位换算一次之后再合并, 现场的键不能被除两次 255 (评审修复)。
TEST(SiteConfigWeightUnits, LegacyFactoryAndLegacySiteLayersAreEachConvertedOnce) {
    Fixture fx;
    writeFile(fx.factory,
        "localization:\n"
        "  maintainer:\n"
        "    match_w_min: 96\n"             // 出厂层: 旧刻度, 没有 weight_scale (合法)
        "    base_voxel_w: 128\n");
    writeFile(fx.dir + "/config.yaml",
        "localization:\n"
        "  maintainer:\n"
        "    match_w_min: 64\n");           // 现场层: 旧刻度
    const Loaded l = load(fx, fx.dir);
    ASSERT_TRUE(l.ok);
    EXPECT_TRUE(l.report.rejected.empty());
    const YAML::Node mt = l.node["localization"]["maintainer"];
    ASSERT_TRUE(mt);
    EXPECT_NEAR(mt["match_w_min"].as<double>(), 64.0 / 255.0, 1e-12);     // 不是 64/255/255
    EXPECT_NEAR(mt["base_voxel_w"].as<double>(), 128.0 / 255.0, 1e-12);
    EXPECT_EQ(mt["weight_scale"].as<std::string>(), "unit");
}

TEST(SiteConfigWeightUnits, LegacyFactoryWithUnitSiteLayer) {
    Fixture fx;
    writeFile(fx.factory,
        "localization:\n"
        "  maintainer:\n"
        "    match_w_min: 96\n"
        "    base_voxel_w: 128\n");
    writeFile(fx.dir + "/config.yaml",
        "localization:\n"
        "  maintainer:\n"
        "    weight_scale: unit\n"
        "    match_w_min: 0.25\n");
    const Loaded l = load(fx, fx.dir);
    ASSERT_TRUE(l.ok);
    EXPECT_TRUE(l.report.rejected.empty());              // 出厂的旧值不能因为被当成 0~1 而越界
    const YAML::Node mt = l.node["localization"]["maintainer"];
    EXPECT_DOUBLE_EQ(mt["match_w_min"].as<double>(), 0.25);
    EXPECT_NEAR(mt["base_voxel_w"].as<double>(), 128.0 / 255.0, 1e-12);
    EXPECT_EQ(mt["weight_scale"].as<std::string>(), "unit");
}

// 现场写了 0~1 的值却没写 weight_scale: unit: 照旧刻度换算 (不猜单位), 但必须在报告里提示。
TEST(SiteConfigWeightUnits, SiteValueBelowOneTickIsReported) {
    Fixture fx;
    writeFile(fx.factory,
        "localization:\n"
        "  maintainer:\n"
        "    weight_scale: unit\n"
        "    match_w_min: 0.5019607843137255\n");
    writeFile(fx.dir + "/config.yaml",
        "localization:\n"
        "  maintainer:\n"
        "    match_w_min: 0.376\n");
    const Loaded l = load(fx, fx.dir);
    ASSERT_TRUE(l.ok);
    EXPECT_TRUE(l.report.rejected.empty());
    EXPECT_NEAR(l.node["localization"]["maintainer"]["match_w_min"].as<double>(), 0.376 / 255.0, 1e-12);
    ASSERT_EQ(l.report.notes.size(), 1u);
    EXPECT_NE(l.report.notes[0].find("match_w_min"), std::string::npos);
    EXPECT_NE(l.report.notes[0].find("weight_scale: unit"), std::string::npos);
}

// 仿真配置走真实路径 (出厂层合并 -> 核心的那一层换算): 显式的 1 仍是 1/255, 且只换算一次。
TEST(SiteConfigWeightUnits, SimulationFileKeepsOneTickMeaningThroughTheRealPath) {
    const std::string sim = std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/simulation.yaml";
    Loaded l;
    l.ok = loadEffectiveConfig(sim, "", l.node, l.report);      // 没有现场文件: 只有出厂层
    ASSERT_TRUE(l.ok);
    const YAML::Node mt = l.node["localization"]["maintainer"];
    ASSERT_TRUE(mt);
    EXPECT_NEAR(mt["persistency_hit_gain"].as<double>(), 1.0 / 255.0, 1e-12);
    EXPECT_NEAR(mt["persistency_anchor"].as<double>(), 1.0 / 255.0, 1e-12);
    // 核心还会对合并结果再调用同一个换算: 必须幂等 (不能再除一次 255)
    YAML::Node again = YAML::Clone(mt);
    const auto r = rosiwit_slam::map_weight_config::normalizeLayer(again);
    EXPECT_TRUE(r.rejected.empty());
    EXPECT_NEAR(again["persistency_hit_gain"].as<double>(), 1.0 / 255.0, 1e-12);
    EXPECT_NEAR(again["persistency_anchor"].as<double>(), 1.0 / 255.0, 1e-12);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
