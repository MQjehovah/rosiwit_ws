#pragma once
#include <Eigen/Eigen>
#include <sophus/so3.hpp>
#include "commons.h"

using M12D = Eigen::Matrix<double, 12, 12>;
using M21D = Eigen::Matrix<double, 21, 21>;

using V12D = Eigen::Matrix<double, 12, 1>;
using V21D = Eigen::Matrix<double, 21, 1>;
using M21X12D = Eigen::Matrix<double, 21, 12>;

M3D Jr(const V3D &inp);
M3D JrInv(const V3D &inp);

struct SharedState
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    M12D H;
    V12D b;
    double res = 1e10;
    bool valid = false;
    size_t iter_num = 0;
    // [D2] 本次线性化点上的加权威残差平方和 sum w_i * lidar_cov_inv * r_i^2 与残差方程数
    // (点到面每点 1 行, 点到点每点 3 行). 配置的量测噪声如实时 chi2/(rows-6) ≈ 1.
    double chi2 = 0.0;
    int rows = 0;
};
struct Input
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    V3D acc;
    V3D gyro;
    Input() = default;
    Input(V3D &a, V3D &g) : acc(a), gyro(g) {}
    Input(double a1, double a2, double a3, double g1, double g2, double g3) : acc(a1, a2, a3), gyro(g1, g2, g3) {}
};
struct State
{
    static double gravity;
    static double accel_bias_max;        // 加计零偏限幅 (m/s^2), 由配置设置
    static bool physical_clamp_enable;   // [开关] false 时 clampPhysical() 直接返回
    M3D r_wi = M3D::Identity();
    V3D t_wi = V3D::Zero();
    M3D r_il = M3D::Identity();
    V3D t_il = V3D::Zero();
    V3D v = V3D::Zero();
    V3D bg = V3D::Zero();
    V3D ba = V3D::Zero();
    V3D g = V3D(0.0, 0.0, -9.81);

    void initGravityDir(const V3D &gravity_dir) { g = gravity_dir.normalized() * State::gravity; }

    void operator+=(const V21D &delta);

    /// 物理限幅: 每次 EKF 迭代/预测后都调用, 防止一次坏匹配把 v/z/ba/bg
    /// 推到 1e30, 进而让 PCL VoxelGrid 整数索引溢出并破坏堆 (服务器实测).
    void clampPhysical();

    V21D operator-(const State &other) const;

    friend std::ostream &operator<<(std::ostream &os, const State &state);
};

using loss_func = std::function<void(State &, SharedState &)>;
using stop_func = std::function<bool(const V21D &)>;

class IESKF
{
public:
    IESKF() = default;
    void setMaxIter(size_t iter) { m_max_iter = iter; }
    /// 方向性退化阈值: LiDAR 信息矩阵 λ_min/λ_max 低于它的方向被视为退化,
    /// 注入正则让该方向回落到 IMU/odom 先验 (窄通道沿轴无约束的场景).
    void setDegenerateEigenRatio(double r) { m_degenerate_eigen_ratio = std::max(1e-6, r); }
    /// 无有效约束时的协方差更新: true = 官方语义 (仍按 H/b 更新 P);
    /// false = 直接返回, 保留 predict 的 P (rosiwit 旧行为).
    void setOfficialPUpdate(bool en) { m_official_p_update = en; }
    /// [开关] 弱方向自适应降权 (0 = 关闭, 只检测): gain_k = clamp((r_k/thr)^0.25, gain, 1).
    /// 没有删除路径, 该方向至少保留 gain 的信息量.
    void setDegenerateGain(double g) { m_degenerate_gain = g; }
    /// [D2] 激光量测噪声按后验方差因子定标: IEKF 收敛后 s2 = max(1, chi2/(rows-6)),
    /// 激光信息矩阵与右端项按 1/s2 缩放后再解一次. 只放大不缩小. 默认关.
    void setScaleLidarNoiseByResiduals(bool en) { m_scale_lidar_noise = en; }
    void setAccelBiasMax(double v) { State::accel_bias_max = std::max(0.01, v); }
    void setPhysicalClamp(bool en) { State::physical_clamp_enable = en; }
    // 状态速度物理上限(m/s); <=0 关闭。坏配准把速度打爆后的最后一道刹车(见 update)。
    void setMaxVel(double v) { m_max_vel = v; }
    /// [诊断] 逐帧日志 (trace_frames) 用: 轮速 yaw 约束被丢弃/施加时打印, 不改行为.
    void setTrace(bool en) { m_trace = en; }
    /// [诊断] 最近一次迭代中 LiDAR 信息矩阵旋转块的 λmin/λmax (<0 = 本帧无有效迭代),
    /// 以及最弱旋转方向在世界系竖直轴上的分量 (→1 表示退化方向就是纯转角).
    double lastRotRatio() const { return m_last_rot_ratio; }
    double lastWeakYaw() const { return m_last_weak_yaw; }
    void setLossFunction(loss_func func) { m_loss_func = func; }
    void setStopFunction(stop_func func) { m_stop_func = func; }

    void predict(const Input &inp, double dt, const M12D &Q);

    void update();
    /// 轮速相对位移约束: 使"窗口内 EKF 位移"与"odom 位移"一致.
    /// 只约束相对量, 不需要 map<->odom 对齐, 因此不会把 odom 的慢漂灌进地图.
    /// @param d_meas odom 在该窗口内的水平位移
    /// @param p_ref  窗口起点的 EKF 水平位置
    void updateOdomPos(const V2D &d_meas, const V2D &p_ref, double sigma,
                       double p_floor = 0.0);
    /// 垂直速度软约束: 车体在坡上 v.z 仍然是小量, 长时间累积会变成 z 漂移.
    /// 每帧把 v.z 轻拉向 0, sigma 取 0.5m/s, 不影响正常爬坡分量.
    /// 窗口内相对转角约束: yaw(now) - yaw(窗口起点) 应等于 dpsi.
    /// 比"用瞬时 yaw 率"稳得多: 轮速 odom 的 twist.angular.z 在 50Hz 上抖动 ±8 deg/s,
    /// 但它的**位姿 yaw** 在 1s 窗口上与陀螺积分相关系数 0.999 (实测 300 个窗口).
    /// @param dpsi    轮速 odom 在窗口内的转角 (rad, 已去 wrap)
    /// @param yaw_ref 窗口起点的 EKF yaw (rad)
    void updateYawDelta(double dpsi, double yaw_ref, double sigma,
                        double p_floor = 0.0);
    void updateVerticalVelocity(double target_vz, double sigma);
    /// 沿车头方向的速度标量约束: (cosψ,sinψ)·v_xy = v_meas.
    /// 只用轮速 odom 的**里程**, 不用它的 yaw (实测 yaw 只有真值 0.64 倍).
    /// 用于压制长走廊沿轴无观测导致的"静止滑行".
    void updateForwardSpeed(double v_meas, double sigma);
    /// 沿给定世界方向 ĥ 的速度标量约束: ĥ·v_xy = v_meas (只作用速度, 1 维).
    void updateSpeedAlong(const V2D &h, double v_meas, double sigma);
    /// 轮速速度量测 (2026-12-06): 速度在行进方向 (IMU 系单位向量) 上的投影 = 轮速.
    /// 1 维标量量测, 含姿态误差的雅可比 (误差约定 r_wi <- r_wi*Exp(dtheta), 与 updateGround 相同).
    /// 见 docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D1.
    void updateSpeedAlong(const V3D &dir_imu, double speed, double sigma);
    /// 水平速度零约束 (静止检测/ZUPT): v_x = v_y = 0.
    void updateHorizontalVelocityZero(double sigma);
    /// 轮速速度观测 (2026-12-04): 世界系水平速度的 2 维量测, 只作用 v_x / v_y.
    /// 速度没有别的量测 (激光只观测位姿), 在电梯这类退化场景里会错到 1 m/s 以上,
    /// 位姿跟着滑、去畸变跟着错. @param p_floor 速度协方差下限 (m/s): 过程噪声很小,
    /// P_vv 稳态 ~1e-9, 不抬高则增益 ~1e-7 等于没加 (同 updateOdomPos 的做法).
    void updateHorizontalVelocity(const V2D &v_meas, double sigma, double p_floor = 0.0);
    /// 重力方向倾斜约束 (2 维, 只作用于 roll/pitch).
    /// up_world 由**车体系**加速度计方向经当前姿态旋到世界系; 与点云无关,
    /// 因此不会像地面法向那样自指.
    void updateTilt(const V3D &up_world, double sigma);
    /// 地面 3-DoF 量测 (LeGO-LOAM 式): 用地平面法向约束 roll/pitch, 用地面高度约束 z.
    /// n_world 是世界系地面法向; z_target 是传感器高度期望 (地面 + h0).
    void updateGround(const V3D &n_world, double z_target, double sigma_tilt, double sigma_z);

    /// 位置级 z 弱先验: 把 t_wi.z 软拉向 z_target (sigma 米), 不动 roll/pitch/yaw.
    /// 用于地面高度里程计兜住 z 的慢漂, 避免自由积分.
    void updateZ(double z_target, double sigma);

    /// 平面约束 (平地假设): z 锁到 z_ref, v.z=0; lock_roll_pitch 时把 roll/pitch
    /// 对齐到 r_flat 但保留当前 yaw. 与 odom 模式无关, 坡道上由调用方按坡度解锁.
    void updatePlanar(double z_ref, const M3D &r_flat, bool lock_roll_pitch);

    State &x() { return m_x; }

    M21D &P() { return m_P; }

private:
    size_t m_max_iter = 10;
    double m_degenerate_eigen_ratio = 0.02;
    bool m_official_p_update = true;
    double m_degenerate_gain = 0.0;   // 0 = 关闭降权 (只检测)
    bool m_scale_lidar_noise = false; // [D2] 激光量测噪声按后验方差因子定标
    double m_max_vel = 3.0;
    double m_last_dt = 0.1;          // 上次 predict 的 dt (s), 供单帧位姿限幅使用
    double m_max_step_factor = 2.0;  // 单帧位移上限 = factor * max_vel * dt
    double m_max_rot_step_deg = 30.0; // 单帧转角上限 (deg)
    bool m_trace = false;             // [诊断] trace_frames
    double m_last_rot_ratio = -1.0;   // [诊断] 旋转块 λmin/λmax
    double m_last_weak_yaw = 0.0;     // [诊断] 最弱旋转方向的竖直轴分量
    State m_x;
    M21D m_P;
    loss_func m_loss_func;
    stop_func m_stop_func;
    M21D m_F;
    M21X12D m_G;
};
