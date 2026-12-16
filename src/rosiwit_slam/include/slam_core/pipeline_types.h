#pragma once
#include <string>
#include <vector>
#include <memory>
#include "slam_core/slam_types.h"

namespace rosiwit_slam {

struct KeyFrame {
    PoseStamped pose;
    CloudType::Ptr cloud;       // 降采样后的关键帧点云
    std::string id;
    int64_t timestamp = 0;
    // 关键帧时刻的轮速 /odom 位姿 (odom 自身坐标系). 只用于后端相邻关键帧的
    // 相对位姿因子, 不做绝对对齐.
    PoseStamped wheel_pose;
    bool has_wheel_pose = false;
};

struct Constraint {
    std::string from_kf;
    std::string to_kf;
    PoseStamped relative_pose;
    double cov = 1.0;
    // 可选的 2D 加权 (水平 from 系): w_xx > 0 时后端只约束平移 (x,y) + yaw, 并按
    // 信息矩阵 W = [[w_xx, w_xy], [w_xy, w_yy]] (单位 1/m) 和 w_yaw (1/rad) 加权;
    // m2d_* 是水平 from 系里的 2D 测量 (m, m, rad).
    // 用于"只有部分方向可观测"的回环 (长走廊里沿走廊方向不可观测), 不给它虚假的约束.
    double w_xx = -1.0, w_xy = 0.0, w_yy = 0.0, w_yaw = 0.0;
    double m2d_x = 0.0, m2d_y = 0.0, m2d_yaw = 0.0;
};

} // namespace rosiwit_slam
