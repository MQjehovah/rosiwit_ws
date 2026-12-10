// ============================================================================
// core_override_check.hpp — ROS2 层写给核心的 override YAML 能不能用 (只依赖 yaml-cpp, 不依赖 ROS)
//
// override 是用纯文本处理 (extrinsic_override.hpp) 从基底配置改出来的。节点把文件写完之后、交给核心之前
// 必须过这一道: 能解析, 而且要求注入的键确实在里面、值是对的。不过就不用这个文件 (退回只含外参的版本,
// 或干脆让核心读基底配置) —— 核心读到一份缺了键 / 写坏了的配置只会在 init 时静默失败。
//
// 文本处理只保证"仓库里那种块风格"的配置: 键名不带引号、冒号紧跟键名、行首没有 BOM / 文档标记。
// 其它写法 (带引号的 "mapping":、冒号前有空格的 mapping :、带 BOM 或 --- 的行) 可能造出重复键或非法 YAML
// (yaml-cpp 遇到重复键取第一个, 写重了等于静默丢弃)。这里就是为这些情况兜底的。
// ============================================================================
#pragma once

#include <cmath>
#include <string>

#include <yaml-cpp/yaml.h>

namespace rosiwit_slam_ros2 {

/// 写出的 override 文件能不能交给核心。
///   need_extrinsics     为 true 时要求 global.extrinsics.imu_lidar_rotation 在
///   height_must_equal   非空时要求 mapping.frontend.planar.sensor_height 等于 *height_must_equal (容差 1e-6)
/// 原因写在 *why (通过时清空)。不抛异常。
inline bool coreOverrideIsUsable(const std::string& path, bool need_extrinsics, const double* height_must_equal,
                                 std::string* why) {
    if (why) why->clear();
    try {
        const YAML::Node n = YAML::LoadFile(path);
        if (!n.IsMap()) {
            if (why) *why = "the file is not a mapping";
            return false;
        }
        // 逐级取节点: 中间键缺失时报"缺键", 不让 yaml-cpp 抛 InvalidNode 混成"解析失败"
        if (need_extrinsics) {
            const YAML::Node g = n["global"] ? n["global"] : YAML::Node();
            const YAML::Node ext = g ? g["extrinsics"] : YAML::Node();
            if (!ext || !ext["imu_lidar_rotation"]) {
                if (why) *why = "global.extrinsics.imu_lidar_rotation is missing";
                return false;
            }
        }
        if (height_must_equal) {
            const YAML::Node m = n["mapping"] ? n["mapping"] : YAML::Node();
            const YAML::Node fe = m ? m["frontend"] : YAML::Node();
            const YAML::Node pl = fe ? fe["planar"] : YAML::Node();
            const YAML::Node h = pl ? pl["sensor_height"] : YAML::Node();
            if (!h) {
                if (why) *why = "mapping.frontend.planar.sensor_height is missing";
                return false;
            }
            if (!h.IsScalar() || !std::isfinite(h.as<double>()) ||
                std::fabs(h.as<double>() - *height_must_equal) > 1e-6) {
                if (why) *why = "mapping.frontend.planar.sensor_height does not hold the injected value";
                return false;
            }
        }
        return true;
    } catch (const std::exception& e) {
        if (why) *why = std::string("the file does not parse: ") + e.what();
        return false;
    }
}

/// 同上, 按值传要求的高度 (要求"等于这个值"时用这个; 不要求高度时用指针版本传 nullptr)。
inline bool coreOverrideIsUsable(const std::string& path, bool need_extrinsics, double height_must_equal,
                                 std::string* why) {
    return coreOverrideIsUsable(path, need_extrinsics, &height_must_equal, why);
}

}  // namespace rosiwit_slam_ros2
