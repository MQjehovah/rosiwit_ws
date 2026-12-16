// include/algorithms/localization/localization_consensus.h
//
// 匹配↔融合长期分歧判丢的平移新息口径 (纯函数, 便于单测).
//
// 背景 (2026-12-16, 14004361 走廊转弯处每次必丢):
//   长走廊里 3D 匹配沿走廊(弱轴)是退化的, 匹配器可给出 1.5~2m 的沿轴偏移而 fitness 仍 0.98;
//   融合 trans_update_mode=1 故意不采纳弱轴分量 (dir_gain_weak=0), 所以融合位姿与匹配位姿的
//   原始总平移差会长期 >1.0m. 旧 consensus 拿总新息判"匹配与融合分歧"连续 30 帧 -> LOST.
//   弱轴不可观测时应剔除弱轴分量, 只用可观测(垂直)方向的新息判分歧; 真实横向/航向错位仍会判丢.
#pragma once
#include <cmath>

namespace rosiwit_slam {

/// 共识检查用的有效平移新息 (m).
/// ignore_weak=true 且弱方向有效时, 从 (dx,dy) 中投影掉弱方向分量, 只返回垂直方向新息.
inline double consensusTranslationInnovation(double dx, double dy,
                                             double weak_x, double weak_y,
                                             bool ignore_weak) {
    const double norm = std::hypot(dx, dy);
    if (!ignore_weak) return norm;
    const double wnorm = std::hypot(weak_x, weak_y);
    if (!(wnorm > 1e-6)) return norm;
    const double wx = weak_x / wnorm, wy = weak_y / wnorm;
    const double along = dx * wx + dy * wy;
    return std::hypot(dx - along * wx, dy - along * wy);
}

}  // namespace rosiwit_slam
