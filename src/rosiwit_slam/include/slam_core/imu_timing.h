#pragma once

namespace rosiwit_slam {
// 跨过此间隔的 IMU 样本既不能插值，也不能用于连续预积分。
constexpr double kImuGapSeconds = 0.12;
}
