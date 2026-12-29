#pragma once

#include <Eigen/Core>

namespace rosiwit_slam {

// v 是旋转中心的速度（表达在 IMU 轴），rho 是中心到 IMU 的固定杆臂。
// 平移用端点梯形积分，杆臂位移用旋转前后之差，原地旋转时车体中心严格不动。
inline Eigen::Vector3d bodyStep(const Eigen::Matrix3d& before, const Eigen::Matrix3d& after,
                                const Eigen::Vector3d& v, double dt, bool mounted,
                                const Eigen::Vector3d& rho) {
    Eigen::Vector3d step = (0.5 * dt) * ((before + after) * v);
    if (mounted) step += (after - before) * rho;
    return step;
}

}  // namespace rosiwit_slam
