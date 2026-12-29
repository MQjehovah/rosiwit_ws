// include/algorithms/localization/motion_prior/ekf_motion_prior.h
#pragma once
#include <deque>
#include "algorithms/localization/motion_quality.h"
#include "algorithms/localization/motion_prior/odom_vel_window.h"
#include "slam_core/i_motion_prior.h"

namespace rosiwit_slam {

/// odom + IMU 误差状态 EKF 运动先验 (2026-10-17, 替代 ImuMotionPrior 的启发式融合).
///
/// 状态 x = [vx, vy] (体系二维速度), P 2x2; 陀螺零偏沿用 L11 静止标定 + 匹配航向
/// 误差在线微调 (与 ImuMotionPrior 同款, 该部分已被实机验证, 不重造)。
///   预测 @IMU 199Hz:  p += R(θ)·v·dt ; θ += (gz - b)·dt ; P += q_v·dt·I
///   更新 @odom:       Δp 先由 R_ow(odom→world) 旋到世界系, 再 z = R(θ)ᵀ·Δp_world/dt
///                     (体系速度), 卡方门控(χ²)后标准更新
///   更新 @match:      同结构, 大测量噪声(激光位移是低频弱观测); 并锚定绝对位姿
///
/// 对比 ImuMotionPrior (常速外推 + odom 锚定偏移 + 速度上限硬阈值) 的三个实质提升:
///   ① 体系二维速度 -> **被侧推可测**(单前向速度模型表达不了横向推行)
///   ② 打滑判断 = 卡方新息检验(协方差自适应), 替代 max_odom_speed 硬阈值的"一刀切"
///   ③ 协方差 P 可导出 -> 后续给重播种半径/接受判据做原则性门控(预留)
///
/// 已知局限 (v1, 文档 §17):
///   轮子抱死被推行时 odom=0 而机器人真在动 —— 新息检验无法分辨"真停车"与"抱死滑行"
///   (v 会收敛到 0, 预测冻结, 与旧行为一致, 仍靠每帧 GICP 修正兜底)。
class EkfMotionPrior : public IMotionPrior {
public:
    std::string name() const override { return "imu_ekf"; }
    void configure(const MotionPriorConfig& cfg) override {
        m_cfg = cfg;
        m_odom_vel.configure(cfg.odom_vel_min_span, cfg.odom_vel_max_span);
    }
    void reset(const PoseStamped& pose) override;
    /// 重定位/位姿注入专用: 只重置运动学状态, **保留陀螺/加速度零偏与静止标定**。
    /// 零偏是传感器属性, 与位姿解无关 —— reset() 清零偏会让重定位后 yaw 以
    /// 真实零偏速率自转 (2026-11-26 实机: 1.5°/s, 子图被抹成扇形)。
    void resetPose(const PoseStamped& pose) override;
    double gyroBiasZ() const override { return m_gyro_bias.z(); }
    void onImu(const IMUSample& s) override;
    void onOdom(const PoseStamped& odom) override;
    PoseStamped predict(double t) override;
    void onMatch(const PoseStamped& pose) override;
    /// 绝对锚重锚: 同 onMatch, 但不学习陀螺零偏 (见 IMotionPrior::onAnchor)
    void onAnchor(const PoseStamped& pose) override;
    bool gyroDelta(double t0, double t1, Eigen::Quaterniond& dq) override;

    // 测试/诊断
    Eigen::Vector2d velocity() const { return m_v; }
    Eigen::Matrix2d velocityCov() const { return m_P; }
    int odomRejected() const { return m_odom_rejected; }
    V3D gyroBias() const override { return m_gyro_bias; }
    /// 求得的 odom→world 旋转 yaw (deg)。本机 /odom 与 map 差 ~-90°，这个值应≈-90。
    double odomToWorldYawDeg() const { return m_odom_offset_yaw_deg; }
    /// 最近一次 odom 速度观测与滤波速度的夹角 (deg)。直行时应≈0；稳定在 ±90 说明坐标系没对齐。
    double odomZvsVDeg() const { return m_odom_z_vs_v_deg; }

    void onWheel(const PoseStamped& odom, const WheelAid& aid);
    void onWeakMatch(const PoseStamped& pose);
private:
    double m_last_vo = -1;
    bool m_skip_velocity = false;
    bool velocityUpdate(const Eigen::Vector2d& z, double r_var, bool use_gate = true,
                        double longitudinal_weight = 1.0);
    /// 历史插值: t ∈ [front, back] 时返回该时刻位姿, 否则 false.
    bool histAt(double t, PoseStamped& out) const;
    /// 延迟锚定: 把位姿锚到 pose(时刻 t_a ≤ 最新 IMU 时刻), 并把旧历史链上
    /// (t_a, now] 的**相对运动**整体接到新锚点上 (历史尾部重锚).
    void reanchorHistory(const PoseStamped& pose);
    /// onMatch / onAnchor 的公共部分; learn_bias=false 时不做陀螺零偏的在线微调
    void updateFromPose(const PoseStamped& pose, bool learn_bias);
    MotionPriorConfig m_cfg;
    PoseStamped m_pose;

    // EKF: 体系速度 [vx, vy]
    Eigen::Vector2d m_v = Eigen::Vector2d::Zero();
    Eigen::Matrix2d m_P = Eigen::Matrix2d::Identity();
    int m_odom_rejected = 0;

    // ---- odom → 体系速度 (2026-10-31 修正) ----
    // 旧实现把 odom 系位移当世界系位移用 (R(θ_map)ᵀ·Δp_odom)，而本机 map→odom
    // 的 yaw ≈ -90°，等于把前向速度观测转成横向。体系速度只能用 odom 自己的
    // 朝向转：z = R(θ_odom)ᵀ·Δp_odom/dt —— 与地图无关，重定位也不会污染它。
    double m_odom_offset_yaw_deg = 0.0;   // 诊断: θ_map - θ_odom (本机应≈-90°)，不参与计算
    // 观测质量计数 (现场只调参、看不到这些数就没法判断 odom 是否在起作用)
    int m_odom_accepted = 0;
    int m_odom_rejected_speed = 0;
    int m_odom_rejected_slip = 0;    // 打滑判据拒绝 (轮加速度 >> 车体加速度)
    std::deque<std::pair<double, Eigen::Vector2d>> m_z_hist;   // odom 速度滑窗 (打滑判据, ~0.3s)
    double m_imu_acc_h = 0.0;        // 车体水平加速度 EMA (m/s^2)
    int m_odom_rejected_yaw = 0;
    int m_odom_rejected_chi2 = 0;
    double m_odom_z_vs_v_deg = 0.0;
    int m_odom_probe = 0;

    // IMU 姿态历史: 雷达帧 end_time 常比"最新 IMU 时刻"早 0.1~0.2s,
    // predict(t) 对过去时刻必须插值历史; 否则返回的是未来姿态, 转弯时超前
    // (45°/s × 0.2s = 9°, 10m 处错 1.5m -> 匹配度从 0.95 掉到 0.4).
    std::deque<std::pair<double, PoseStamped>> m_hist;
    // 自由陀螺积分 (不受 onMatch 锚定/reset 影响): deskew 帧内相对旋转的唯一来源.
    // 位姿链滞后(实测转弯落后 20°)时, 用位姿差做帧内插值会欠去畸变(5° 只补 1°),
    // 扫描被抹开 -> 覆盖率天花板 0.65 < 接受线 0.7 -> 拒帧 -> 更滞后 (死亡螺旋).
    Eigen::Quaterniond m_q_free = Eigen::Quaterniond::Identity();
    std::deque<std::pair<double, Eigen::Quaterniond>> m_qhist;
    // IMU 积分
    double m_last_imu_time = -1.0;
    bool m_first_imu = false;

    // odom 缓存
    PoseStamped m_odom;
    double m_odom_time = -1.0;
    // odom 速度观测的窗口差分 (2026-12-03): 只在"位置更新时刻"之间差分, 见 odom_vel_window.h
    OdomVelWindow m_odom_vel;
    double m_still_s = 0.0;              // 静止零偏吸收的连续计时(s)
    bool m_have_odom = false;
    double m_odom_yaw_rate = 0.0;
    bool m_wheel_rate_valid = false;
    bool wheelsStill(double t) const;
    double m_gyro_yaw_rate = 0.0;

    // match 间隔 (速度弱观测)
    double m_last_match_time = -1.0;
    V3D m_last_match_trans = V3D::Zero();
    M3D m_last_match_rot = M3D::Identity();  // 杆臂换算用: base 原点位移 = Δp_lidar - (R'-R)·ρ
    V3D m_last_w = V3D::Zero();              // 最近传感器系角速度 (predict 外推的轨道项用)

    // L11 静止标定 + 重力姿态校正 (与 ImuMotionPrior 同款实现)
    V3D m_gyro_bias = V3D::Zero();
    V3D m_acc_bias = V3D::Zero();
    V3D m_up_body = V3D::UnitZ();
    bool m_calibrated = false;
    std::deque<V3D> m_cal_gyro, m_cal_acc;
};

}   // namespace rosiwit_slam
