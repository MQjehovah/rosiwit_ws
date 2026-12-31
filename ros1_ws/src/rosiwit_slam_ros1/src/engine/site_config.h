// ============================================================================
// site_config.h — 现场配置: 机器自带的配置文件叠在出厂默认上 (纯计算, 无 ROS)
//
// 背景 (2026-12-06): 包里的 default.yaml 是出厂默认, 随版本覆盖。现场调参以前只能直接改
// 安装目录里的 default.yaml, 每次升级都要人工做三方合并, 合错就丢调参 (14004361 有 16 处)。
// 改成: 机器自己的配置放 /opt/xzrobot/configs/rosiwit_slam/config.yaml, 启动时
// 叠在默认上, 生成一份"实际生效"的 YAML 给核心和接口层读 (它们只认一个文件路径)。
//
// 规则:
//   * 文件格式: YAML 或 JSON (JSON 是合法的 YAML, 同一个解析器)。
//   * 深合并: 两边都是映射就递归; 其余**整体替换** (数组不合并)。
//   * 出厂默认里没有的键: 照常写入 (核心读缺失键时用的是代码里的缺省值, 新键可能是有意加的),
//     但记进 unknownKeys 提示可能有拼写错误。
//   * 类型相容 = 按读取方 (yaml-cpp) 的转换规则, 现场值能读成出厂值的类型。
//     不相容的键**不应用** (保留出厂值), 记进 rejected —— 否则节点会在第一次读到它时抛异常。
//     (yaml-cpp 不区分带引号和不带引号的标量, 所以 "0.4" 和 0.4 等价。)
//   * 现场文件写坏了: 节点照常启动, 用出厂默认, state=Invalid。
//   * 建图传感器离地高度 (2026-12-10): mapping.frontend.planar.sensor_height 是安装外参的一部分, 由 ROS1 层
//     按 TF 推导后写进核心要读的那份配置 (materializeConfigWithSensorHeight), 优先级最高 (见该函数的注释)。
// ============================================================================
#pragma once

#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "sensor_height.h"   // 同目录 (src/engine/)
#include "slam_core/map_weight_config.h"   // 核心里唯一的一份 W 单位换算

namespace rosiwit_slam_ros1 {

struct SiteConfigReport {
    enum class State { None, Applied, Invalid };
    State state = State::None;
    std::string path;                        // 实际加载的现场文件 (None 时为空)
    std::string error;                       // 解析失败原因 (Invalid)
    int applied = 0;                         // 覆盖掉的叶子键数 (整个数组算 1 个)
    std::vector<std::string> unknownKeys;    // 出厂默认里没有的键 (已写入, 但可能有拼写错误)
    std::vector<std::string> rejected;       // 类型不相容、没有应用的键 (出厂值保留)
    std::vector<std::string> notes;          // 应用了但值得看一眼的提示 (例如 W 键按旧刻度换算后不足一格)
    std::vector<std::string> ignored;        // 同目录下其它被忽略的候选文件
};

/// pathOrDir 是文件就用它; 是目录就在里面找 config.yaml / config.yml / config.json (按此顺序)。
/// 都没有返回空串。同时存在多个时, 其余的记进 ignored。
inline std::string findSiteConfigFile(const std::string& pathOrDir,
                                      std::vector<std::string>* ignored = nullptr) {
    if (ignored) ignored->clear();
    if (pathOrDir.empty()) return "";
    struct stat st;
    if (::stat(pathOrDir.c_str(), &st) != 0) return "";
    if (!S_ISDIR(st.st_mode)) return pathOrDir;
    static const char* kNames[] = {"config.yaml", "config.yml", "config.json"};
    std::string found;
    for (const char* name : kNames) {
        const std::string p = pathOrDir + "/" + name;
        if (::stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
            if (found.empty()) found = p;
            else if (ignored) ignored->push_back(p);
        }
    }
    return found;
}

namespace site_config_detail {

enum class Kind { Null, Bool, Int, Double, String, Seq, Map };

inline const char* kindName(Kind k) {
    switch (k) {
        case Kind::Bool: return "bool";
        case Kind::Int: return "int";
        case Kind::Double: return "double";
        case Kind::String: return "string";
        case Kind::Seq: return "array";
        case Kind::Map: return "object";
        default: return "null";
    }
}

inline Kind kindOf(const YAML::Node& n) {
    if (!n || n.IsNull()) return Kind::Null;
    if (n.IsMap()) return Kind::Map;
    if (n.IsSequence()) return Kind::Seq;
    if (!n.IsScalar()) return Kind::Null;
    bool b = false;
    if (YAML::convert<bool>::decode(n, b)) return Kind::Bool;
    int i = 0;
    if (YAML::convert<int>::decode(n, i)) return Kind::Int;
    double d = 0.0;
    if (YAML::convert<double>::decode(n, d)) return Kind::Double;
    return Kind::String;
}

/// 现场值按读取方的转换规则能不能读成 kind 类型
inline bool readableAs(const YAML::Node& ov, Kind kind) {
    if (!ov) return false;
    switch (kind) {
        case Kind::Bool: {
            if (!ov.IsScalar()) return false;
            bool b = false;
            return YAML::convert<bool>::decode(ov, b);
        }
        case Kind::Int: {
            if (!ov.IsScalar()) return false;
            int i = 0;
            return YAML::convert<int>::decode(ov, i);
        }
        case Kind::Double: {
            if (!ov.IsScalar()) return false;
            double d = 0.0;
            return YAML::convert<double>::decode(ov, d);
        }
        case Kind::String: return ov.IsScalar();
        case Kind::Seq: return ov.IsSequence();
        case Kind::Map: return ov.IsMap();
        case Kind::Null: return false;      // 调用方先处理
    }
    return false;
}

inline int countLeaves(const YAML::Node& n) {
    if (n.IsMap()) {
        int total = 0;
        for (const auto& it : n) total += countLeaves(it.second);
        return total;
    }
    return 1;                               // 标量、数组都算 1 个
}

inline std::string describe(const YAML::Node& n) {
    if (!n) return "null";
    if (n.IsMap()) return "object";
    if (n.IsSequence()) return "array";
    return "scalar '" + n.Scalar() + "'";
}

// Convert old site files before overlay so the destination's type check still
// applies. Leave old factory layouts (e.g. simulation) alone.
inline void migrateSitePaths(const YAML::Node& factory, YAML::Node& site, SiteConfigReport& report) {
    const YAML::Node& view = site;
    if (factory["global"] && factory["global"].IsMap() && factory["global"]["vision"] && view["vision"] &&
        (!view["global"] || view["global"].IsMap())) {
        const auto legacy = view["vision"];
        if (!view["global"] || !view["global"]["vision"]) {
            site["global"]["vision"] = legacy;
        } else if (legacy.IsMap() && view["global"]["vision"].IsMap()) {
            for (const auto& kv : legacy) {
                const auto k = kv.first.as<std::string>();
                if (!view["global"]["vision"][k]) site["global"]["vision"][k] = kv.second;
            }
        }
        site.remove("vision");
        report.notes.push_back("vision -> global.vision");
    }
    const auto defaults = factory["localization"];
    if (!defaults || !defaults.IsMap() || !view["localization"] || !view["localization"].IsMap()) return;
    auto loc = site["localization"];
    const YAML::Node& current = loc;
    const auto move = [&](const char* from, const char* to, const char* key) {
        if (!defaults[to] || !defaults[to].IsMap() || !defaults[to][key] || !current[from] ||
            !current[from].IsMap() || !current[from][key]) return;
        if (current[to] && !current[to].IsMap()) return;
        const bool duplicate = current[to] && current[to][key];
        if (!duplicate) loc[to][key] = current[from][key];
        loc[from].remove(key);
        if (!loc[from].size()) loc.remove(from);
        report.notes.push_back(std::string("localization.") + from + "." + key + " -> " +
                               to + "." + key + (duplicate ? " (new key wins)" : ""));
    };
    for (const char* key : {"enabled", "radius_m", "voxel", "match_radius_m", "anchor_min_inliers",
                            "anchor_min_eig_ratio", "anchor_patience", "target_refresh_s"})
        move("submap", "session_map", key);
    move("pipeline", "session_map", "session_flush_anchor_s");
    for (const char* key : {"working_map_save_min", "working_grid", "working_grid_generator",
                            "working_grid_resolution", "working_grid_min_height", "working_grid_max_height"})
        move("pipeline", "maintainer", key);
    // 2026-12-31: 走廊反光贴地标从 experimental.corridor_landmark 挪到 corridor.reflector_landmark.
    // 旧现场配置自动迁移；若新旧同时存在，新键优先，旧键只补新键缺的子键。
    if (defaults["corridor"] && defaults["corridor"].IsMap() &&
        defaults["corridor"]["reflector_landmark"] &&
        current["experimental"] && current["experimental"].IsMap() &&
        current["experimental"]["corridor_landmark"]) {
        const YAML::Node legacy = current["experimental"]["corridor_landmark"];
        const bool had_new = current["corridor"] && current["corridor"].IsMap() &&
                             current["corridor"]["reflector_landmark"];
        if (!loc["corridor"]) {
            loc["corridor"] = YAML::Node(YAML::NodeType::Map);
        }
        if (loc["corridor"].IsMap()) {
            if (!loc["corridor"]["reflector_landmark"]) {
                loc["corridor"]["reflector_landmark"] = legacy;
            } else if (legacy.IsMap() && loc["corridor"]["reflector_landmark"].IsMap()) {
                for (const auto& kv : legacy) {
                    const auto k = kv.first.as<std::string>();
                    if (!loc["corridor"]["reflector_landmark"][k]) {
                        loc["corridor"]["reflector_landmark"][k] = kv.second;
                    }
                }
            }
            loc["experimental"].remove("corridor_landmark");
            if (!loc["experimental"].size()) loc.remove("experimental");
            report.notes.push_back(
                std::string("localization.experimental.corridor_landmark -> corridor.reflector_landmark") +
                (had_new ? " (new key wins)" : ""));
        }
    }
}

// A stage may still supply its own value instead of inheriting the shared one.
inline Kind optionalOverrideKind(const std::string& path, const std::string& key) {
    if ((path == "localization.motion_prior" || path == "localization.fusion") &&
        (key == "gravity" || key == "odom_vel_min_span" || key == "odom_vel_max_span"))
        return Kind::Double;
    if (path == "localization.matcher" && (key == "scan_voxel" || key == "target_voxel"))
        return Kind::Double;
    if (path == "mapping.grid") {
        if (key == "realtime_resolution") return Kind::Double;
        if (key == "realtime_post_pipeline") return Kind::String;
        if (key == "realtime_min_component_cells" || key == "realtime_close_radius" ||
            key == "realtime_skeleton_width") return Kind::Int;
    }
    return Kind::Null;
}

/// 把 ov 叠到 def 上 (def 被原地修改)
inline void overlay(YAML::Node& def, const YAML::Node& ov, const std::string& path,
                    SiteConfigReport& r) {
    const Kind ovKind = kindOf(ov);
    if (ovKind == Kind::Null) {
        r.rejected.push_back(path + ": null is not supported (factory value kept)");
        return;
    }
    const Kind defKind = kindOf(def);
    if (defKind == Kind::Map && ovKind == Kind::Map) {
        for (const auto& it : ov) {
            const std::string key = it.first.as<std::string>();
            const std::string child = path.empty() ? key : path + "." + key;
            const YAML::Node constView = def;          // const 访问: 查缺失键不会顺手创建
            const auto optional = optionalOverrideKind(path, key);
            if (constView[key]) {
                YAML::Node childNode = def[key];
                overlay(childNode, it.second, child, r);
            } else if (optional != Kind::Null) {
                if (readableAs(it.second, optional)) {
                    def[key] = it.second;
                    ++r.applied;
                } else {
                    r.rejected.push_back(child + ": expected " + kindName(optional) + " (shared value kept)");
                }
            } else if (child == "localization.absolute.corridor_weak_robust_scale" ||
                       child == "localization.experimental.dynamic_removal.apply_to_target" ||
                       child == "global.vision.vo_rot_noise" ||
                       (path == "localization.maintainer" &&
                        (key == "override_base" || key == "target_w_min" ||
                         key == "persistency_miss_action" || key == "persistency_miss_confirm"))) {
                r.notes.push_back(child + " is obsolete and was ignored");
            } else {
                def[key] = it.second;
                r.applied += countLeaves(it.second);
                r.unknownKeys.push_back(child);
            }
        }
        return;
    }
    // 出厂值是 null/缺失 (空占位): 现场值是什么类型都行
    const Kind want = (defKind == Kind::Null) ? ovKind : defKind;
    if (readableAs(ov, want)) {
        def = ov;
        r.applied += 1;
        return;
    }
    r.rejected.push_back(path + ": expected " + kindName(want) + ", got " + describe(ov) +
                         " (factory value kept)");
}

}  // namespace site_config_detail

namespace site_config_detail {

/// 某一层 (出厂或现场) 的 localization.maintainer 里若有 W 键, 按它自己声明的单位换成 0~1
/// (没有 weight_scale 就是旧的 0~255 刻度)。每一层各换算一次, 合并结果恒为 unit —— 多层叠加时
/// 任何一层都不会被除两次 255 (2026-12-26, 任务书 2.3; 评审修复: 起初只换了现场层, 出厂层是
/// 旧刻度时现场的键会被核心再除一次)。校验不过的键从这一层移除 (上一层或代码默认值生效),
/// 与类型不相容的键一样记进 rejected; 换算后不足一格等提示记进 notes。
/// 返回这一层是否带了 W 键; 带了的话 *declared_scale 记下它有没有自己声明单位。
inline bool normalizeMaintainerLayer(YAML::Node& root, SiteConfigReport& r, const char* layer_name,
                                     const char* rejected_fallback, bool* declared_scale = nullptr) {
    if (declared_scale) *declared_scale = false;
    const YAML::Node& view = root;                         // 只读视图: 查缺失的键不会顺手创建
    // 逐级确认再往下取: yaml-cpp 0.5 在"缺失键返回的无效节点"上再取下标会抛异常。
    const YAML::Node loc = view["localization"];
    if (!loc || !loc.IsMap()) return false;
    const YAML::Node mt = loc["maintainer"];
    if (!mt || !mt.IsMap()) return false;
    namespace mwc = rosiwit_slam::map_weight_config;
    const YAML::Node scale = mt[mwc::kScaleKey];
    const bool declared = static_cast<bool>(scale);
    bool has_weight_key = declared;
    for (const char* key : mwc::kWeightKeys) {
        if (static_cast<bool>(mt[key])) { has_weight_key = true; break; }
    }
    if (!has_weight_key) return false;
    YAML::Node node = root["localization"]["maintainer"];  // 指向这一层的同一个节点
    const auto res = mwc::normalizeLayer(node);
    for (const auto& rej : res.rejected)
        r.rejected.push_back(std::string(layer_name) + " localization.maintainer." + rej + " (" +
                             rejected_fallback + ")");
    for (const auto& note : res.notices)
        r.notes.push_back(std::string(layer_name) + " localization.maintainer." + note);
    if (declared_scale) *declared_scale = declared;
    return true;
}

}  // namespace site_config_detail

/// 读出厂默认 + 现场覆盖, 深合并到 merged。不抛异常。
///   pathOrDir 为空 / 找不到文件: state=None, merged=出厂默认, 返回 true
///   现场文件解析失败等:        state=Invalid, merged=出厂默认, 返回 true
///   出厂默认读不了:            返回 false (merged 无效)
inline bool loadEffectiveConfig(const std::string& factoryPath, const std::string& pathOrDir,
                                YAML::Node& merged, SiteConfigReport& report) {
    report = SiteConfigReport();
    try {
        merged = YAML::LoadFile(factoryPath);
    } catch (const std::exception& e) {
        report.error = std::string("cannot load factory config: ") + e.what();
        return false;
    }
    // W 的单位按层换算 (2026-12-26): 出厂层先按它自己的单位换成 0~1。出厂层可能是旧刻度
    // (现场手改过 default.yaml, 或拿 simulation.yaml 当出厂配置), 不先换算的话下面叠加的现场值
    // 会被核心按合并结果的单位再除一次 255。
    site_config_detail::normalizeMaintainerLayer(merged, report, "出厂配置", "使用代码默认值");
    const std::string site = findSiteConfigFile(pathOrDir, &report.ignored);
    if (site.empty()) return true;
    report.path = site;
    try {
        YAML::Node ov = YAML::LoadFile(site);
        if (!ov || !ov.IsMap()) {
            report.state = SiteConfigReport::State::Invalid;
            report.error = "site config root must be an object, got " +
                           site_config_detail::describe(ov);
            merged = YAML::LoadFile(factoryPath);      // overlay 可能已经改了一半: 重新读
            site_config_detail::normalizeMaintainerLayer(merged, report, "出厂配置", "使用代码默认值");
            return true;
        }
        site_config_detail::migrateSitePaths(merged, ov, report);
        // 现场层同样按它自己的单位换算, 再叠加。现场没有声明单位时不替它声明 (不计入"已应用");
        // 出厂层没有 maintainer 段时合并结果的单位标识来自现场层, 所以叠加之后再保证它是 unit。
        namespace mwc = rosiwit_slam::map_weight_config;
        bool site_declared_scale = false;
        const bool site_has_weights =
            site_config_detail::normalizeMaintainerLayer(ov, report, "现场配置", "出厂值保留",
                                                         &site_declared_scale);
        if (site_has_weights && !site_declared_scale)
            ov["localization"]["maintainer"].remove(std::string(mwc::kScaleKey));
        site_config_detail::overlay(merged, ov, "", report);
        if (site_has_weights) {
            const YAML::Node& m_view = merged;
            const YAML::Node mloc = m_view["localization"];
            if (mloc && mloc.IsMap()) {
                const YAML::Node mmt = mloc["maintainer"];
                if (mmt && mmt.IsMap())
                    merged["localization"]["maintainer"][mwc::kScaleKey] = std::string(mwc::kUnit);
            }
        }
        report.state = SiteConfigReport::State::Applied;
    } catch (const std::exception& e) {
        report.state = SiteConfigReport::State::Invalid;
        report.error = e.what();
        report.applied = 0;
        report.unknownKeys.clear();
        report.rejected.clear();
        try {
            merged = YAML::LoadFile(factoryPath);
        } catch (const std::exception& e2) {
            report.error += std::string(" (and factory config reload failed: ") + e2.what() + ")";
            return false;
        }
    }
    return true;
}

/// 把合并结果写成 YAML (给核心读)。返回 false 时 error 带原因。
inline bool writeConfigYaml(const YAML::Node& node, const std::string& outPath, std::string& error) {
    try {
        YAML::Emitter out;
        out.SetIndent(2);
        out.SetSeqFormat(YAML::Flow);       // 数组保持 [a, b] 一行
        out.SetDoublePrecision(15);         // 默认只有 6 位有效数字, 会把 0.123456789 舍成 0.123457
        out << node;
        if (!out.good()) {
            error = std::string("yaml emitter: ") + out.GetLastError();
            return false;
        }
        std::ofstream f(outPath, std::ios::trunc);
        if (!f.good()) {
            error = "cannot open " + outPath + " for writing";
            return false;
        }
        f << "# generated by rosiwit_slam_ros1: factory defaults + site config. Do not edit.\n";
        f << out.c_str() << "\n";
        f.close();
        if (!f.good()) {
            error = "write failed: " + outPath;
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }
}

namespace site_config_detail {

inline bool makeDir(const std::string& dir) {
    return ::mkdir(dir.c_str(), 0755) == 0 || errno == EEXIST;
}

}  // namespace site_config_detail

/// 现场配置的落盘目录建不出来时的退路
constexpr const char* kSiteConfigFallbackDir = "/tmp/rosiwit_slam";

/// 现场配置的默认位置 (外部平台约定的配置文件路径)
constexpr const char* kDefaultSiteConfigPath = "/opt/xzrobot/configs/rosiwit_slam/config.yaml";

/// 从出厂默认 YAML 的 global.external_config 读取外部配置位置 (允许随版本调整路径)。
/// 未配置或读取失败时返回 fallback; 显式空串表示禁用现场覆盖。
inline std::string externalConfigPathFromFactory(const std::string& factoryPath,
                                                 const std::string& fallback = kDefaultSiteConfigPath) {
    try {
        const YAML::Node root = YAML::LoadFile(factoryPath);
        const YAML::Node global = root["global"];
        if (global && global.IsMap()) {
            const YAML::Node external = global["external_config"];
            if (external && external.IsScalar()) return external.as<std::string>();
        }
    } catch (const std::exception&) {
    }
    return fallback;
}

namespace site_config_detail {

/// 生效配置的落盘位置: <writableDir>/config.effective.<pid>.yaml (目录建不出来退回 kSiteConfigFallbackDir)。
/// 两级都建不出来返回空串, 原因在 error。
inline std::string effectiveConfigPath(const std::string& writableDir, std::string& error) {
    error.clear();
    // 目录要存在且本进程写得进去 (被别的用户先建了 = 写不进去): 否则退回 kSiteConfigFallbackDir
    const auto usable = [](const std::string& d) {
        return makeDir(d) && ::access(d.c_str(), W_OK) == 0;
    };
    std::string dir = writableDir;
    if (dir.empty() || !usable(dir)) {
        dir = kSiteConfigFallbackDir;
        if (!usable(dir)) {
            error = "cannot write config output directory (tried '" + writableDir + "' and '" + dir + "')";
            return "";
        }
    }
    char pid[32];
    std::snprintf(pid, sizeof(pid), "%d", static_cast<int>(::getpid()));
    return dir + "/config.effective." + pid + ".yaml";
}

}  // namespace site_config_detail

/// 读出厂默认 + 现场覆盖; 有覆盖时把合并结果写到 <writableDir>/config.effective.<pid>.yaml
/// (目录建不出来就退回 /tmp/rosiwit_slam)。返回核心/接口层应该读的文件:
/// 有覆盖且写盘成功 = 合并文件; 否则 = factoryPath。不抛异常; 写盘失败的原因在 error 里。
inline std::string materializeEffectiveConfig(const std::string& factoryPath,
                                               const std::string& pathOrDir,
                                               const std::string& writableDir,
                                               SiteConfigReport& report, std::string& error) {
    error.clear();
    YAML::Node merged;
    if (!loadEffectiveConfig(factoryPath, pathOrDir, merged, report)) return factoryPath;
    // 没有现场文件 / 现场文件坏了 / 一个键都没覆盖上: 直接读出厂默认
    if (report.state != SiteConfigReport::State::Applied || report.applied == 0) return factoryPath;

    // 合并结果放内存盘 (tmpfs): 核心每次重建都会重读这个路径
    const std::string out = site_config_detail::effectiveConfigPath(writableDir, error);
    if (out.empty()) return factoryPath;
    if (!writeConfigYaml(merged, out, error)) return factoryPath;
    return out;
}

/// 读 baseYaml, 把 mapping.frontend.planar.sensor_height 设成 sensorHeight, 写到生效配置文件
/// (位置见 site_config_detail::effectiveConfigPath)。
///
/// 建图传感器离地高度是安装外参的一部分 (TF base_footprint <- 传感器 的 z, 随机型变, 不能写成常量):
/// 由 ROS1 层按 TF 推导后写进核心要读的配置, 优先于 yaml 里的值; 只有在没有 TF 时 (离线回放) 核心才用
/// yaml 里的值。设计: docs/superpowers/specs/2026-12-10-config-naming-align-design.md
///
/// baseYaml 本身就是生效配置文件时 (出厂默认 + 现场叠加生成的那份) 原地覆盖: 先写 .tmp 再改名,
/// 不会留下写了一半的配置。出厂默认 / 现场配置文件本身永远不被改写。
///
/// 返回核心/接口层应该读的文件: 成功 = 写出的文件; sensorHeight 不可用 (非正 / 非有限 / 超过 5 m)、
/// baseYaml 读不了或不是映射、写不了 = baseYaml (原因在 error)。不抛异常。
inline std::string materializeConfigWithSensorHeight(const std::string& baseYaml, double sensorHeight,
                                                     const std::string& writableDir, std::string& error,
                                                     const Eigen::Matrix3d* r_il = nullptr,
                                                     const Eigen::Vector3d* t_il = nullptr) {
    error.clear();
    // NaN 的两个比较都是 false, 一并挡掉; 范围见 engine/sensor_height.h
    // 即使高度不可用，也允许仅同步运行时外参，保留原配置中的高度。
    if (!usableSensorHeight(sensorHeight) && !(r_il && t_il)) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "sensor height %.6f is not usable (must be >= %.2f and < %.2f m)",
                      sensorHeight, kMinSensorHeight, kMaxSensorHeight);
        error = buf;
        return baseYaml;
    }
    try {
        YAML::Node n = YAML::LoadFile(baseYaml);
        if (!n.IsMap()) {
            error = baseYaml + " is not a mapping";
            return baseYaml;
        }
        // 缺哪一级 (mapping / frontend / planar) 补哪一级; 中间某级是标量时 yaml-cpp 抛异常 -> 下面接住
        if (usableSensorHeight(sensorHeight))
            n["mapping"]["frontend"]["planar"]["sensor_height"] = sensorHeight;
        if (r_il && t_il) {
            std::vector<double> rot;
            for (int i = 0; i < 9; ++i) rot.push_back((*r_il)(i / 3, i % 3));
            n["global"]["extrinsics"]["imu_lidar_rotation"] = rot;
            n["global"]["extrinsics"]["imu_lidar_translation"] =
                std::vector<double>{t_il->x(), t_il->y(), t_il->z()};
        }
        const std::string out = site_config_detail::effectiveConfigPath(writableDir, error);
        if (out.empty()) return baseYaml;
        const std::string tmp = out + ".tmp";
        if (!writeConfigYaml(n, tmp, error)) {
            std::remove(tmp.c_str());   // 不留半截的临时文件
            return baseYaml;
        }
        if (::rename(tmp.c_str(), out.c_str()) != 0) {
            error = std::string("cannot replace ") + out + ": " + std::strerror(errno);
            std::remove(tmp.c_str());
            return baseYaml;
        }
        return out;
    } catch (const std::exception& e) {
        error = std::string("cannot put sensor_height into ") + baseYaml + ": " + e.what();
        return baseYaml;
    }
}

}  // namespace rosiwit_slam_ros1
