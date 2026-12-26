// include/slam_core/map_weight_config.h
//
// localization.maintainer 这一层的 W 键的单位换算与逐键校验（任务书 2.2、2.3）。
//
// 只有这一份实现：核心解析配置时调用它，ROS1 把现场覆盖文件叠到出厂默认上之前也调用它，
// 所以多层配置叠加时每一层都按自己的单位换算一次，旧设备上的覆盖项不会被新模板误解。
//
// 规则：
//   weight_scale 缺失或为 legacy255：这一层的 W 键是旧的 0～255 刻度，除以 255。
//   weight_scale 为 unit：原样使用，不再换算。
//   其他单位：不按数值大小猜，这一层的 W 键全部拒绝。
//   校验不过的键从节点里移除（调用方保留上一层或代码默认值），并把“键: 原因”报出来。
//   处理完把 weight_scale 写成 unit。重复调用不产生变化。
#pragma once
#ifndef YAML_CPP_DISABLED

#include <cmath>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "slam_core/map_evidence.h"

namespace rosiwit_slam {
namespace map_weight_config {

constexpr const char* kScaleKey = "weight_scale";
constexpr const char* kUnit = "unit";
constexpr const char* kLegacy255 = "legacy255";

/// 这一层里受管的 W 键（任务书 2.2 的表）
inline const char* const kWeightKeys[] = {"base_voxel_w", "persistency_anchor", "match_w_min",
                                          "persistency_hit_gain", "target_w_min"};
constexpr const char* kHitGainKey = "persistency_hit_gain";

struct NormalizeResult {
    std::vector<std::string> rejected;  ///< “键: 原因”。该键已从节点移除，上一层或代码默认值生效
    std::vector<std::string> notices;   ///< 提示，例如满票不是整格时的实际格数。键保留
};

namespace detail {

inline bool readDouble(const YAML::Node& n, double& out) {
    try {
        out = n.as<double>();
    } catch (const YAML::Exception&) {
        return false;
    }
    return true;
}

inline bool readString(const YAML::Node& n, std::string& out) {
    try {
        out = n.as<std::string>();
    } catch (const YAML::Exception&) {
        return false;
    }
    return true;
}

inline std::string shown(const YAML::Node& n) {
    std::string s;
    return readString(n, s) ? s : std::string("(非标量)");
}

}  // namespace detail

/// 把 maintainer 这一层的 W 键换成 0～1。不抛异常。
inline NormalizeResult normalizeLayer(YAML::Node& maintainer) {
    NormalizeResult r;
    if (!maintainer || !maintainer.IsMap()) return r;

    const YAML::Node& view = maintainer;  // 只读视图：查缺失的键不会顺手把它创建出来
    bool legacy = true;                   // 缺失 = legacy255
    if (const YAML::Node scale = view[kScaleKey]) {
        std::string s;
        if (detail::readString(scale, s) && s == kUnit) {
            legacy = false;
        } else if (!detail::readString(scale, s) || s != kLegacy255) {
            // 未知单位：不按数值大小猜。这一层的 W 键全部拒绝，原因写明 weight_scale；单位标识也移除。
            const std::string why = "weight_scale 未知 (" + detail::shown(scale) + "), 只认 " + kUnit +
                                    " 或 " + kLegacy255;
            bool any = false;
            for (const char* key : kWeightKeys) {
                if (!view[key]) continue;
                maintainer.remove(std::string(key));
                r.rejected.push_back(std::string(key) + ": " + why);
                any = true;
            }
            if (!any) r.rejected.push_back(std::string(kScaleKey) + ": " + why);
            maintainer.remove(std::string(kScaleKey));
            return r;
        }
    }

    for (const char* key : kWeightKeys) {
        const YAML::Node kv = view[key];
        if (!kv) continue;
        double raw = 0.0;
        if (!detail::readDouble(kv, raw)) {
            maintainer.remove(std::string(key));
            r.rejected.push_back(std::string(key) + ": 不是数字 (" + detail::shown(kv) + ")");
            continue;
        }
        const double v = legacy ? raw / 255.0 : raw;
        if (!std::isfinite(v) || v < 0.0 || v > 1.0) {
            maintainer.remove(std::string(key));
            r.rejected.push_back(std::string(key) + ": 越界 (" + detail::shown(kv) +
                                 (legacy ? ", 旧刻度除以 255 后" : "") + ", 应在 0 到 1 之间)");
            continue;
        }
        if (v > 0.0 && std::string(key) == kHitGainKey) {
            const int ticks = map_evidence::gainTicks(v);
            if (ticks <= 0) {
                // 不足半格：每一票都会取整成 0 格，W 永远不变。
                maintainer.remove(std::string(key));
                r.rejected.push_back(std::string(key) + ": 小于半格 (" + detail::shown(kv) +
                                     "), 每一票都会取整成 0 格");
                continue;
            }
            if (std::fabs(v * 255.0 - static_cast<double>(ticks)) > 1e-6)
                r.notices.push_back(std::string(key) + ": 实际生效 " + std::to_string(ticks) +
                                    "/255 格 (" + detail::shown(kv) + ")");
        }
        maintainer[key] = v;
    }
    // 旧刻度的层里, 非满票键换算后不足一格: 很可能是照着新模板写了 0~1 的值、却没写 weight_scale: unit。
    // 换算不变 (不按数值大小猜单位), 只提示。
    if (legacy) {
        for (const char* key : kWeightKeys) {
            if (std::string(key) == kHitGainKey) continue;     // 满票不足半格已被拒绝
            const YAML::Node kv = view[key];
            if (!kv) continue;
            const double v = kv.as<double>();
            // 与换算用同一种精度比较: 恰好一格 (旧刻度的 1, 例如仿真配置) 不算不足一格
            if (v > 0.0 && v < 1.0 / 255.0)
                r.notices.push_back(std::string(key) + ": 按旧刻度换算后不足一格 (" + detail::shown(kv) +
                                    " -> " + std::to_string(v) + "); 如果这是 0~1 的值, 请在这一层写 " +
                                    kScaleKey + ": " + kUnit);
        }
    }
    maintainer[kScaleKey] = std::string(kUnit);
    return r;
}

}  // namespace map_weight_config
}  // namespace rosiwit_slam

#endif  // YAML_CPP_DISABLED
