// include/algorithms/localization/fusion/ekf_pose_fusion.h
#pragma once
#include <Eigen/Eigen>
#include <algorithm>
#include <deque>
#include <string>
#include "algorithms/localization/motion_quality.h"
#include "algorithms/localization/motion_prior/odom_vel_window.h"
#include "slam_core/i_pose_fusion.h"

namespace rosiwit_slam {

/// eskf: IMU/odom 推进 + 带协方差的匹配观测做增益修正。
///
/// v1 状态 (9): p(3) / v_body(2) / θ(3 小角度)；协方差: 姿态对角维护, 位置的平面块是完整的
/// 2×2 (2026-12-05: 表达"沿廊不准、横向准")。
///   - 推进: onImu 用陀螺积分姿态、用 v 推进位置
///   - odom: z = R(θ_odom)ᵀ·Δp_odom/dt (体体系, 与 imu_ekf 先验同一套写法)
///   - 匹配: χ² 门控 + 增益 K = P/(P+R) + 单帧修正限幅 (trans_cov_update.h)
///   - 绝对观测 (onAbsolute): 同一套增益, 不限幅、不做 χ² 门控
///
/// 设计目标不是"更准", 而是**让一次错配不可能造成瞬移**: 1 m 的错配最多
/// 走 max_correction_trans (默认 0.15 m), 并计入 rejected/chi2 诊断。
class EkfPoseFusion : public IPoseFusion {
public:
    std::string name() const override { return "eskf"; }

    void configure(const PoseFusionConfig& cfg) override;

    // 走廊态: 为真时弱方向平移不修 (degeneracy-aware; 见 onMatch 的 axis_hold)。
    void setAlongAxisHold(bool hold) override { m_axis_hold = hold; }
    void setAlongAxisHoldAxis(const Eigen::Vector3d& axis) override {
        m_axis_hold_dir = axis;
        m_axis_hold_dir.z() = 0.0;
        if (m_axis_hold_dir.norm() > 1e-6) m_axis_hold_dir.normalize();
    }
    void setChi2Bypass(int frames) override { m_chi2_bypass_frames = std::max(0, frames); }

    void reset(const PoseStamped& pose) override;
    void resetRelative() override;
    // 已经由多帧仲裁确认的坐标修正。保持帧末之后的 IMU 传播和机体系速度。
    void reanchorPose(const PoseStamped& pose);

    void onImu(const IMUSample& s) override;
    void setGyroBias(const V3D& b) override { m_gyro_bias = b; }
    // 重定位语义: 注入位姿只是假设, 注入后的第一次高匹配才是地图一致的解 ——
    // 该帧 yaw 全量采纳 (不是门控, 是"锚定第一观测"), 之后按协方差增益更新。
    // 否则小增益需要 1~2s 收敛, 期间的写图会把几度烙进子图 (实机 1.25° 偏移).
    void anchorYawOnNextMatch() { m_anchor_yaw_next = true; }
    void onOdom(const PoseStamped& odom) override;
    void onRelative(const PoseStamped& pose,
                    const Eigen::Matrix<double, 6, 6>& cov) override;

    void onMatch(const PoseStamped& pose,
                 const Eigen::Matrix<double, 6, 6>& cov,
                 const MatchResult& res) override;

    // Bounded displacement correction over [from,to]. No absolute pose information.
    bool onAxisDisplacement(double from, double to, const V3D& axis, double residual,
                            double gain, double cap, bool correct_velocity);
    void onAxisObservation(const Eigen::Vector3d& axis, double offset,
                           double sigma, double max_step) override;

    void onAbsolute(const PoseStamped& pose,
                    const Eigen::Matrix<double, 6, 6>& cov) override;

    PoseStamped predict(double t) const override;

    // 输出查询禁止把窗口外的请求伪装成同刻位姿。内部匹配仍可使用有界预测。
    bool covers(double t) const;
    bool getCov(Eigen::Matrix<double, 6, 6>& out) const override;

    FusionDiag diag() const override { return m_diag; }

    void onWheel(const PoseStamped& odom, const WheelAid& aid);
private:
    double m_last_vo = -1;
    double m_last_displacement = -1;
    static void yawOf(const Eigen::Matrix3d& R, double& yaw);
    static Eigen::Matrix3d yawToRot(double yaw);
    /// 延迟观测用: 历史插值, t ∈ [front, back] 时返回该时刻的滤波器状态
    bool histAt(double t, PoseStamped& out) const;
    /// 观测修正后把历史缓冲同步重锚到修正后的链 (下一次延迟观测要用):
    /// 近期只读轨迹与当前状态一起做刚体修正，回写水位独立于读取窗口。
    double m_anchor_time = -1.0;
    void reanchorHistory(double t_a, const PoseStamped& S_a,
                         const Eigen::Vector3d& p_fix, const Eigen::Matrix3d& R_fix);
    void pushHistory(double t, const PoseStamped& s);

    PoseFusionConfig m_cfg;

    // 状态历史 (~3s @200Hz): 匹配观测属于帧末时刻 t_a, 到达时 IMU 已积到 now.
    // 延迟观测必须先把状态退回 t_a (2026-11-23, 见 onMatch)
    std::deque<std::pair<double, PoseStamped>> m_hist;

    bool   m_valid = false;
    double m_time = -1.0;

    Eigen::Vector3d m_p = Eigen::Vector3d::Zero();   // world 系位置
    Eigen::Vector3d m_theta = Eigen::Vector3d::Zero(); // world 系姿态 (rpy 近似)
    Eigen::Matrix3d m_R = Eigen::Matrix3d::Identity();

    Eigen::Vector2d m_v = Eigen::Vector2d::Zero();   // 体体系速度 [vx, vy]
    Eigen::Matrix2d m_v_cov = Eigen::Matrix2d::Identity();

    // 位姿协方差: m_P_rot = 姿态 (rpy, rad², 对角); m_Pt = 位置 (world 系 m², 完整 3×3 ——
    // 平面块是完整的 2×2, 能表达"沿廊不准、横向准"; 2026-12-05 长走廊, 原来只有对角线,
    // 走廊里只好整个平移协方差都不收缩)
    Eigen::Vector3d m_P_rot = Eigen::Vector3d::Constant(0.1);
    Eigen::Matrix3d m_Pt = Eigen::Matrix3d::Identity() * 0.1;
    Eigen::Vector3d m_axis_hold_dir = Eigen::Vector3d::Zero();   // 零 = 自动取匹配协方差弱方向

    double m_last_imu_time = -1.0;
    bool   m_have_imu = false;
    double m_gyro_z = 0.0;
    // 传感器系 3D 陀螺零偏 (运动先验同步)。与角速度一起先去零偏、再按 up_body 投影;
    Eigen::Vector3d m_gyro_bias = Eigen::Vector3d::Zero();
    // ---- 在线陀螺残余零偏 (yaw, 2026-12-02) ----
    // 静态零偏 m_gyro_bias 之后仍会剩 ~0.01 rad/s 量级的偏差 (温漂/启动姿态),
    // 走廊里 yaw 若再被固定小增益压着, 陀螺漂多少位姿就转多少。把残余零偏当状态:
    //   θ̇ = (gyro - b_static)·up - b_yaw,   b_yaw 随机游走
    // 用 yaw 新息做联合更新 K = P/(P+R): 持续同向的新息被 b_yaw 吸收 (它就是零偏的
    // 定义), 不需要任何阈值。先验收敛到"物理上合理的残余零偏"范围 (先验 std 0.02 rad/s),
    // 超出说明匹配本身带偏而不是陀螺, 夹住并计数 (FusionDiag.bias_clamped)。
    static constexpr double kBgYawP0 = 0.02 * 0.02;     // (rad/s)^2 先验
    // 随机游走: 决定零偏的稳态方差 (强 yaw 观测下 P_b,ss ≈ sqrt(q_b·S)/T), 取 4e-6
    // 使 b_yaw 的时间常数 ~20s —— 慢于位姿修正 (位姿不等它), 快于温漂。
    static constexpr double kBgYawRw = 4e-6;            // (rad/s)^2 / s 随机游走
    static constexpr double kBgYawMax = 0.05;          // rad/s 物理上限
    double m_bg_yaw = 0.0;              // 残余零偏估计 (rad/s)
    double m_P_bg = kBgYawP0;           // 其方差
    double m_P_theta_bg = 0.0;          // Cov(θ_yaw, b_yaw): 传播时按 -P_b·dt 增长 (负)
    bool m_anchor_yaw_next = true;   // 下一帧 yaw 全量采纳 (注入/初始化后)
    // 机体 up 方向 (IMU 系). 本车 IMU 随雷达俯装 ~38°, gyro.z **不是**偏航角速度,
    // 必须投影: yaw_rate = ω·up_body. 直接用 gyro.z 会让转弯转速少算 ~22%
    // (转 180° 丢 38°) —— 2026-11-23 实机"一转弯就丢定位"的根因.
    Eigen::Vector3d m_up_body = Eigen::Vector3d::UnitZ();
    bool m_up_valid = false;
    double m_diag_yaw_int = 0.0;   // 诊断: 融合层投影积分累计(rad)

    PoseStamped m_last_odom;
    double m_last_odom_time = -1.0;
    bool   m_have_odom = false;
    double m_odom_yaw = 0.0;
    // odom 速度观测的窗口差分 (2026-12-03, 与 EkfMotionPrior 同款): 只在"位置更新时刻"
    // 之间差分, 见 odom_vel_window.h
    OdomVelWindow m_odom_vel;

    // 最近一次被采信的匹配, 用于原地旋转判定 (本帧航向变化)
    double m_last_match_yaw = 0.0;
    bool   m_have_last_match = false;
    // 激光位移速度观测的锚点 (与 odom 无关, odom_mode=none 时是唯一速度来源)
    bool        m_lv_have_prev = false;
    PoseStamped m_lv_prev_pose;
    double      m_last_match_time = -1.0;   // 平移限幅随间隔放宽用

    // ---- 相对位姿观测 (LIO) 的锚点 ----
    bool        m_have_rel_prev = false;
    PoseStamped m_rel_prev_lio;                              // 上一帧 LIO 位姿
    Eigen::Vector3d m_rel_prev_state_p = Eigen::Vector3d::Zero();  // 同一时刻滤波器位置
    Eigen::Matrix3d m_rel_prev_state_R = Eigen::Matrix3d::Identity();  // 同一时刻滤波器姿态

    // 独立对照: 两次匹配之间的位移 vs 同区间 odom 位移 (不被滤波器自证)
    bool        m_have_prev_match = false;
    PoseStamped m_prev_match_pose;                            // 上一次被接受的匹配位姿
    PoseStamped m_prev_match_odom;                            // 上一次匹配时刻的 odom
    double      m_odom_slip_weight = 1.0;                     // 由匹配区间算出的 odom 权重
    // 走廊态: 由管道按 corridor monitor 置位; 为真时弱方向平移不修 (见 onMatch)。
    bool        m_axis_hold = false;
    int         m_chi2_bypass_frames = 0;

    FusionDiag m_diag;
};

}  // namespace rosiwit_slam
