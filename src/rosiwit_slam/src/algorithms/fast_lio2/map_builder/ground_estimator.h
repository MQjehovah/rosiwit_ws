// algorithms/fast_lio2/map_builder/ground_estimator.h
//
// 地面量测 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D7).
//
// 从一帧扫描里估计车/人脚下那块地面在世界系 (重力对齐) 里的平面, 给出:
//   - 地面法向 n_w (朝上): 相对重力的坡度, 与位姿平移无关;
//   - 传感器 (IMU 原点) 到地面的垂直距离 h: 也就是离地高度, 与位姿无关 (点云与平面随位姿一起平移).
// 建图前端用它施加运动学约束"传感器沿地面平行移动 n·v = 0" (LidarProcessor::applyGround, 设计文档 D7):
// 平地即 v.z ≈ 0, 坡道自动是 v·tan(坡度). 这两样都不含世界系 z, 地面本身给不出 z 的绝对参考 ——
// 离地高度全程是常数 (实车 0.965~0.976 m), 分不出"车下坡了"和"z 漂了".
//
// 选点 (2026-12-07 在实车 bag 上验证, ground_probe.py): 距离 ground_min_range~max_range、天顶角至少
// 2° (地平线以下) 的点, 按方位分成 36 个扇区, 每个扇区只取最低的 4 cm. 之前的在线实现取"天底夹角
// 60~84°"的环, 在平地上 92% 落在 1~3 m —— 拟合到的是车体自身 (离地 0.27 m 而不是 ~1 m), 坡度恒报 7~10°.
// 分扇区取最低点之后: 坡度 0.17~0.57°, 内点 rms 3~9 mm, 离地高度全程 0.965~0.976 m.
// 拟合 = "比最低点高 10 cm 以内"的那一层做初值 + 3 cm 内点迭代; 车体、货物、行人都在地面之上, 不在
// "最低"里, 落选的是离群点; 离传感器不足 ground_min_height 的"平面"是车体自身, 判无效.
#pragma once
#include "commons.h"
#include <pcl/point_types.h>

class GroundEstimator
{
public:
    struct Result
    {
        bool valid = false;
        V3D normal_w = V3D::UnitZ();   // 地面法向 (世界系, 朝上)
        double height = 0.0;           // IMU 原点到地面的垂直距离 (m), > 0
        int n_inliers = 0;
        int n_sectors = 0;             // 有内点的扇区数
        double rms = -1.0;             // 内点到平面的 rms (m)
        const char *why = "init";      // 无效原因 (诊断)
    };

    /// cloud: 雷达系点云; r_wl / t_wl: 雷达系 -> 世界系; t_imu: IMU 原点在世界系的位置 (高度从它量起).
    bool estimate(const CloudType::Ptr &cloud, const M3D &r_wl, const V3D &t_wl, const V3D &t_imu,
                  const Config &cfg, Result &out) const;
};
