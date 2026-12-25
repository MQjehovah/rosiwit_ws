// src/interface/map_switch_rules.h
//
// 切图 (/switch_map) 的初值规则. 纯 inline 函数, 只依赖标准库: 便于单测 (test_map_switch_rules.cpp).
//
// 背景 (2026-12-25 E03): 跨层切换 (A 层 -> B 层) 时应用层给的初始位姿可能无效 (四元数全零 / 坐标非有限).
// 旧实现此时用"最近一次实际位姿"兜底 —— 那是 A 层的坐标, 被当成 B 层的初值, 还会被写进目标层的
// 2D 播种缓存; 两层地图原点/朝向不同时, 机器人一上来就"定位"在错误位置, 2D 定位也跟着播错.
// 规则: 历史位姿只允许在**同一张图**上兜底 (只是重设初值); 跨层必须用目标层的有效初值
// (或已标定的轿厢变换 —— 当前没有), 否则不向核心下发任何初始位姿, 核心走冷启动全局重定位.
#pragma once
#include <cmath>

namespace rosiwit_slam_ros1 {
namespace map_switch {

/// 应用层下发的初始位姿是否可用: x/y 有限, 且四元数模长 >= 0.5.
/// App 没下发时四元数通常是全零 (占位), 不是 base_link 的 (0,0,0).
inline bool appInitPoseUsable(double x, double y, double q_norm) {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(q_norm) && q_norm >= 0.5;
}

/// 是否允许用"最近一次实际位姿"兜底: 只在同图重设初值时; 跨层一律不允许, 无论它多新.
/// last_pose_age_s < 0 表示从未定位过.
inline bool lastPoseFallbackAllowed(bool same_map, double last_pose_age_s, double max_age_s = 120.0) {
    if (!same_map) return false;
    return last_pose_age_s >= 0.0 && last_pose_age_s < max_age_s;
}

/// 切图初值是否写入 2D 定位的播种缓存: 只有来自应用层且可用的位姿才算 (兜底位姿/单位四元数都不算).
inline bool switchSeedUsable(bool app_pose_usable) { return app_pose_usable; }

/// 跨层切换是否向核心下发初始位姿: 只有应用层初值可用时才下发.
/// 不可用时**不下发** (不是"给个单位四元数"): toCoreBodyPose 只在四元数全零时才走"地图默认位姿"
/// 分支, 单位四元数会变成"消息位置 + yaw=0"的显式种子; 而原点伪种子会被核心当成"已定位"僵尸跟踪.
/// 不下发 = 核心保持未初始化, 走冷启动全局重定位 (slam_pipeline: init_pose.time < 0 的既有路径).
inline bool applyInitPoseOnFloorSwitch(bool app_pose_usable) { return app_pose_usable; }

}  // namespace map_switch
}  // namespace rosiwit_slam_ros1
