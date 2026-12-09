// 现场配置覆盖 (机器自带的配置叠在出厂默认上) 的单元测试
//
// 背景 (2026-12-06): default.yaml 是出厂默认, 随版本覆盖; 现场调参 (14004361 有 16 处) 以前只能
// 直接改安装目录里的 default.yaml, 每次升级都要人工做三方合并, 合错就丢调参。
// 改成: 机器自己的配置放 /opt/xzrobot/config/rosiwit_slam/config.{yaml,yml,json}, 启动时叠在默认上。
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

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
        "    \"elevator\": { \"mode\": \"none\" }\n"                             // 字符串 (出厂 amcl)
        "  }\n"
        "}\n");
    ASSERT_DOUBLE_EQ(fac["global"]["input"]["acc_scale"].as<double>(), 1.0);
    ASSERT_DOUBLE_EQ(fac["localization"]["matcher"]["inlier_dist"].as<double>(), 0.3);
    ASSERT_TRUE(fac["localization"]["corridor"]["enabled"].as<bool>());
    ASSERT_EQ(fac["localization"]["elevator"]["mode"].as<std::string>(), "amcl");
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
    expected["localization"]["elevator"]["mode"] = "none";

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
    EXPECT_EQ(report.applied, 15) << "现场配置的 15 项都应生效";
    EXPECT_TRUE(report.unknownKeys.empty())
        << (report.unknownKeys.empty() ? std::string() : report.unknownKeys[0]);
    EXPECT_TRUE(report.rejected.empty())
        << (report.rejected.empty() ? std::string() : report.rejected[0]);
    ASSERT_TRUE(merged["localization"]["matcher"]);
    EXPECT_DOUBLE_EQ(merged["localization"]["matcher"]["inlier_dist"].as<double>(), 0.4);
    EXPECT_EQ(merged["localization"]["matcher"]["match_z_min"].as<double>(), -10.0);
    EXPECT_FALSE(merged["localization"]["session_map"]["enabled"].as<bool>());
    EXPECT_FALSE(merged["localization"]["submap"]["enabled"].as<bool>());
    EXPECT_EQ(merged["localization"]["accept"]["mode"].as<int>(), 1);
    EXPECT_TRUE(merged["localization"]["experimental"]["corridor_landmark"]["enabled"].as<bool>());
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

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
