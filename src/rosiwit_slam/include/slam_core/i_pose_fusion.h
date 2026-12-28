// include/slam_core/i_pose_fusion.h
#pragma once
#include <Eigen/Eigen>
#include <string>
#include "slam_core/localization_stage_types.h"

namespace rosiwit_slam {

/// 位姿融合诊断 (供 /nav_diagnostics 与离线指标使用).
struct FusionDiag {
    int    accepted = 0;          // 接受并应用的匹配数
    int    rejected_chi2 = 0;     // 新息卡方门控拒收
    int    rejected_stale = 0;    // 早于历史窗口的迟到/乱序观测拒收数
    int    rejected_in_place = 0; // 原地旋转时丢弃平移分量
    double last_chi2 = -1.0;      // 最近一次观测的 χ²
    double last_gain_trans = 0.0; // 最近一次平移增益 (0~1)
    double last_gain_rot = 0.0;
    double last_gain_yaw = 0.0;   // yaw 增益 K=P/(P+R) (协方差决定; 2026-12-02)
    double yaw_bias = 0.0;        // 在线估计的陀螺残余零偏 (rad/s, 沿 up_body)
    int    bias_clamped = 0;      // 零偏估计触到物理上限的次数 (匹配带偏而非陀螺的信号)
    double applied_trans = 0.0;   // 最近一次实际应用的平移修正 (m)
    double applied_rot_deg = 0.0; // 最近一次实际应用的旋转修正 (deg)
    // ---- 相对位姿观测 (LIO) ----
    int    relative_accepted = 0;      // 相对观测被采用的次数
    int    relative_reanchored = 0;    // 相对观测因跳变/中断被重新锚定的次数
    int    relative_rejected = 0;      // 相对观测因卡方门控被拒的次数
    double last_rel_residual = 0.0;    // 最近一次相对观测残差 (m); 也作为 LIO/S2M 分歧代理
    double last_rel_chi2 = -1.0;       // 最近一次相对观测卡方 (<0=无)
    double last_rel_time = -1.0;       // 最近一次被采用的相对观测时间 (s); <0=无
    // ---- odom 打滑门控 ----
    double odom_weight = 1.0;          // 最近一次 odom 速度观测的权重 [0,1]
    // ---- 方向性平移更新 (2026-11-30 长走廊) ----
    double dir_gain_weak = -1.0;       // 弱方向平移增益 (≈0 = 沿廊不跟)
    double dir_gain_strong = -1.0;     // 强方向平移增益
    double dir_chi2_trans = -1.0;      // 方向性卡方 (仅平移)
    double shadow_trans_diff = -1.0;   // shadow 模式: |d_dir - d_legacy| (m)
    // ---- 长走廊 landmark 沿轴观测 (2026-12-01) ----
    int    axis_updates = 0;           // 被采纳的沿轴观测数
    double last_axis_offset = 0.0;     // 最近一次沿轴观测的原始修正量 (m)
    double last_axis_applied = 0.0;    // 最近一次实际应用的沿轴修正量 (m)
    // ---- 绝对观测 (反光板 / 2D 激光 AMCL / UWB ..., 2026-12-05) ----
    int    absolute_updates = 0;      // 被采纳的绝对观测数
    double last_abs_applied = 0.0;    // 最近一次绝对观测实际应用的平移修正 (m)
    double last_abs_gain = -1.0;      // 最近一次绝对观测的最小方向增益 (≈0 = 观测自报不可信)
};

/// 位姿融合层: 把"配准结果(观测)"变成"位姿(状态)".
///
/// 两种实现:
///   direct —— 配准结果直接作为位姿 (改造前行为, 默认)
///   eskf   —— IMU/odom 推进 + 带协方差的匹配观测做增益修正 (单帧修正有界)
///
/// 配置: localization.pose_fusion (direct | eskf) + localization.fusion.*
class IPoseFusion {
public:
    virtual ~IPoseFusion() = default;

    virtual std::string name() const = 0;

    virtual void configure(const PoseFusionConfig& /*cfg*/) {}

    /// 走廊/退化态: 为真时实现应沿弱方向不做平移修正, 只让先验协方差增长
    /// (degeneracy-aware)。默认忽略。
    virtual void setAlongAxisHold(bool /*hold*/) {}

    /// 显式指定"沿轴保持"的世界系平面方向 (零向量 = 沿用匹配协方差弱方向)。
    virtual void setAlongAxisHoldAxis(const Eigen::Vector3d& /*axis*/) {}

    /// Escape 后连续强匹配渐进锚回: 指定帧数内跳过匹配 chi2 门控,
    /// 让 ESKF 按单帧修正上限逐步收敛 (不直接 reset 瞬移)。默认忽略。
    virtual void setChi2Bypass(int /*frames*/) {}

    /// 初始化/重定位后锚定 (清速度, 重置协方差)
    virtual void reset(const PoseStamped& pose) = 0;

    /// 只清相对观测锚点 (模式切换/重新进入定位时调用; 不动状态量)
    virtual void resetRelative() {}

    /// 高频 IMU: 用于姿态推进与协方差扩散
    virtual void onImu(const IMUSample& /*s*/) {}

    /// 陀螺零偏 (rad/s, **传感器系 3D**): 由管道从运动先验同步。yaw 积分必须用与
    /// 角速度同一个投影 (gyro - bias)·up_body —— slam_types.h 的轴向约定。
    /// 只传 z 分量、再从投影值里减, 是坐标系错配: IMU 俯装 ~39° 时
    /// (gyro·up - b_z) ≠ (gyro - b)·up, 差值直接变成 yaw 幻影漂移
    /// (2026-11-26 实机: b_z 误差 0.103 rad/s -> 融合层 5.9°/s)。
    /// 这是静态零偏; 残余零偏 (温漂等) 由 eskf 内部的 b_yaw 状态在线估计。
    virtual void setGyroBias(const V3D& /*b*/) {}

    /// 轮式里程计位姿 (frame=odom, 车体姿态): 速度观测, 实现自行门控
    virtual void onOdom(const PoseStamped& /*odom*/) {}

    /// 相对位姿观测 (LIO 里程计): 只表达"相对上一帧走了多少", 不含绝对位置。
    /// 默认忽略 —— direct 实现保持"配准结果直通"的旧语义。
    virtual void onRelative(const PoseStamped& /*pose*/,
                            const Eigen::Matrix<double, 6, 6>& /*cov*/) {}

    /// 配准观测 (带协方差). 是否采信由实现决定 (chi2 / 原地旋转 / 限幅).
    virtual void onMatch(const PoseStamped& pose,
                         const Eigen::Matrix<double, 6, 6>& cov,
                         const MatchResult& res) = 0;

    /// 沿轴 1D 观测 (长走廊 landmark, 2026-12-01): 只修正 axis 方向的位置,
    /// 不做任何 reset/重锚。offset = 期望沿轴修正量 (m), sigma = 不确定度 (m),
    /// max_step = 单帧应用上限 (m)。默认忽略 (direct 实现由管道直接软应用)。
    virtual void onAxisObservation(const Eigen::Vector3d& /*axis*/, double /*offset*/,
                                   double /*sigma*/, double /*max_step*/) {}

    /// 绝对位姿观测 (反光板 / 2D 激光 AMCL / UWB ..., 2026-12-05): 平面位置 + 绕重力轴的航向,
    /// 带协方差. 融合层把它当作一次普通的观测更新 —— 增益 K = P/(P+R) 由**观测自己的协方差**
    /// 决定, 不借扫描匹配的可观测性 (走廊里匹配沿廊增益为 0: 绝对修正若混进匹配位姿, 就被
    /// 当成"不可观"一起丢掉). 不 reset、不做创新门限 (完整性由观测自身保证); 没观测的自由度
    /// (z / roll / pitch) 不动. 默认忽略 (direct 实现: 由管道直接采纳).
    virtual void onAbsolute(const PoseStamped& /*pose*/,
                            const Eigen::Matrix<double, 6, 6>& /*cov*/) {}

    /// t 时刻位姿 (推进 + 外推)
    virtual PoseStamped predict(double t) const = 0;

    /// 当前位姿协方差 (order: [rot(3), trans(3)]); 不支持时返回 false
    virtual bool getCov(Eigen::Matrix<double, 6, 6>& /*out*/) const { return false; }

    virtual FusionDiag diag() const { return FusionDiag{}; }
};

}  // namespace rosiwit_slam
