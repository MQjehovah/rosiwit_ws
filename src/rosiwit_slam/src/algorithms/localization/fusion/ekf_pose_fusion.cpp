#include "algorithms/localization/body_motion.h"
// src/algorithms/localization/fusion/ekf_pose_fusion.cpp
#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/fusion/trans_cov_update.h"
#include <algorithm>
#include <cmath>

namespace rosiwit_slam {

namespace {
inline double normAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}
/// 位移比 -> 连续权重: ratio 落在 [lo, hi] 内=1, 越界线性衰减到 odom_weight_min。
/// |d_odom| 小于 1e-3 时视为"没动", ratio 取 1 (除零保护)。
inline double slipWeight(double d_pose, double d_odom, const PoseFusionConfig& cfg) {
    double ratio = 1.0;
    if (d_odom > 1e-3) ratio = d_pose / d_odom;
    if (!std::isfinite(ratio)) return cfg.odom_weight_min;
    const double lo = cfg.slip_ratio_lo;
    const double hi = cfg.slip_ratio_hi;
    if (ratio >= lo && ratio <= hi) return 1.0;
    const double dev = (ratio < lo) ? (lo - ratio) / std::max(lo, 1e-3)
                                    : (ratio - hi) / std::max(hi, 1e-3);
    return std::max(cfg.odom_weight_min, 1.0 - std::min(1.0, dev));
}
inline Eigen::Vector3d rotToRpy(const Eigen::Matrix3d& R) {
    Eigen::Vector3d rpy;
    rpy.x() = std::atan2(R(2, 1), R(2, 2));
    rpy.y() = std::asin(std::max(-1.0, std::min(1.0, -R(2, 0))));
    rpy.z() = std::atan2(R(1, 0), R(0, 0));
    return rpy;
}
inline Eigen::Matrix3d rpyToRot(const Eigen::Vector3d& rpy) {
    const double cr = std::cos(rpy.x()), sr = std::sin(rpy.x());
    const double cp = std::cos(rpy.y()), sp = std::sin(rpy.y());
    const double cy = std::cos(rpy.z()), sy = std::sin(rpy.z());
    Eigen::Matrix3d R;
    R << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
         sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
         -sp,     cp * sr,                cp * cr;
    return R;
}
inline Eigen::Vector3d rotLog(const Eigen::Matrix3d& R) {
    Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
}
}  // namespace

void EkfPoseFusion::configure(const PoseFusionConfig& cfg) {
    m_cfg = cfg;
    m_odom_vel.configure(cfg.odom_vel_min_span, cfg.odom_vel_max_span);
}

void EkfPoseFusion::reset(const PoseStamped& pose) {
    m_p = pose.trans;
    m_R = pose.rot;
    m_theta = rotToRpy(pose.rot);
    m_v.setZero();
    m_v_cov = Eigen::Matrix2d::Identity();
    m_P_rot.setConstant(0.05);
    m_Pt = Eigen::Matrix3d::Identity() * 0.05;
    m_time = pose.time;
    m_valid = true;
    m_anchor_yaw_next = true;   // 注入/重初始化后: 第一帧高匹配可直接锚定 yaw
    m_have_imu = false;
    m_last_imu_time = -1.0;
    m_gyro_z = 0.0;
    m_have_odom = false;
    m_odom_vel.reset();
    m_last_odom_time = -1.0;
    m_have_last_match = false;
    m_lv_have_prev = false;
    m_last_match_time = -1.0;
    m_odom_yaw = rotToRpy(pose.rot).z();
    m_have_rel_prev = false;
    m_rel_prev_state_R = Eigen::Matrix3d::Identity();
    m_last_vo = -1;
    m_last_displacement = -1;
    m_have_prev_match = false;
    m_odom_slip_weight = 1.0;
    m_diag = FusionDiag{};
    m_chi2_bypass_frames = 0;
    m_diag.yaw_bias = m_bg_yaw;         // 零偏是传感器属性: 重定位不清, 只清互协方差
    m_P_theta_bg = 0.0;                 // θ 已重新给种, 与零偏不再相关
    m_anchor_time = pose.time;
    m_hist.clear();
    {
        PoseStamped h;
        h.time = pose.time;
        h.trans = m_p;
        h.rot = m_R;
        m_hist.emplace_back(pose.time, h);
    }
}

void EkfPoseFusion::reanchorPose(const PoseStamped& pose) {
    if (!covers(pose.time)) {
        reset(pose);
        return;
    }
    // 与延迟观测同一时刻求刚体变换，但不再按观测协方差衰减已落地的修正。
    const PoseStamped from = predict(pose.time);
    const Eigen::Matrix3d D = pose.rot * from.rot.transpose();
    m_p = (pose.trans + D * (m_p - from.trans)).eval();
    m_R = Eigen::Quaterniond(D * m_R).normalized().toRotationMatrix();
    m_theta = rotToRpy(m_R);
    m_Pt = (D * m_Pt * D.transpose()).eval();
    if (pose.time > m_hist.back().first) {
        // 外推锚点不可插到 IMU 历史尾部之后，否则下一批 IMU 会重复积分。
        const auto tail = m_hist.back();
        reanchorHistory(tail.first, tail.second, m_p, m_R);
        m_anchor_time = std::max(m_anchor_time, pose.time);
    } else {
        reanchorHistory(pose.time, from, pose.trans, pose.rot);
    }
    // 跨坐标变更的差分不代表真实速度、轮滑或陀螺漂移。
    m_have_last_match = m_lv_have_prev = m_have_prev_match = false;
    m_last_match_time = -1.;
    m_last_displacement = -1.;
    m_axis_hold = false;
    m_axis_hold_dir.setZero();
    m_anchor_yaw_next = false;
    m_P_theta_bg = 0.;
    resetRelative();
}

void EkfPoseFusion::resetRelative() {
    m_have_rel_prev = false;
    m_rel_prev_state_R = m_R;
}

void EkfPoseFusion::onImu(const IMUSample& s) {
    if (!std::isfinite(s.time) || s.time <= m_last_imu_time ||
        !s.acc.allFinite() || !s.gyro.allFinite()) return;
    if (!m_valid) return;
    // 机体 up 方向 (IMU 系): IMU 可能随雷达俯装 (TF/URDF/参数里定义), gyro.z 不是偏航角速度.
    // 偏航角速度必须投影: yaw_rate = ω·up_body (统一走 slam_types.h: imuYawRate, 不允许写死 gyro.z).
    // 首次直接取加速度方向; 之后极慢跟踪, 只跟安装漂移, 不跟运动加速度.
    V3D up;
    if (m_cfg.up_body_valid) {
        // 参数优先: 安装姿态来自 TF/URDF/启动参数, 由定位管线解析后写进 config.
        m_up_body = m_cfg.up_body;
        m_up_valid = true;
    } else if (accelUpBody(s.acc, m_cfg.gravity, m_cfg.gravity_tol, up)) {
        if (!m_up_valid) { m_up_body = up; m_up_valid = true; }
        else m_up_body = (0.9999 * m_up_body + 0.0001 * up).normalized();
    }
    if (!m_up_valid) {
        static bool warned = false;
        if (!warned) {
            warned = true;
            std::cout << "[EkfPoseFusion] WARN up_body unknown (无安装外参且加速度不可用), "
                         "暂时按 IMU z 轴积分" << std::endl;
        }
    }
    // 偏航角速度 = (gyro - bias)·up_body: 去零偏与投影是同一步 (slam_types.h 轴向约定)。
    // 旧实现是 gyro·up_body - b_z —— 把传感器系 z 分量当成了重力轴分量, IMU 俯装时
    // 二者差 (b·up - b_z), 静止即以该差值自转 (2026-11-26 实机 5.9°/s)。
    // 再扣在线估计的残余零偏 b_yaw (2026-12-02): 走廊里匹配每帧给 +0.12° 的修正被
    // 固定增益吃掉, 陀螺残余零偏直接变成 yaw 自转 (0.7°/s)。
    // 去静态零偏后再扣沿重力轴的在线残余零偏。
    const V3D w_eff = (s.gyro - m_gyro_bias) - m_bg_yaw * m_up_body;
    const double yaw_rate = w_eff.dot(m_up_body);

    if (!m_have_imu) {
        m_last_imu_time = s.time;
        m_have_imu = true;
        m_gyro_z = yaw_rate;
        return;
    }
    const double dt = s.time - m_last_imu_time;
    if (dt <= 0.0 || dt > 0.2) {
        // IMU 断流/重置后的首包：把断流期间按上限 0.2s 外推的位姿补进状态，
        // 保持输出连续；随后用新包角速度，不再拿断流前的旧角速度 外推。
        if (dt > 0.0) {
            const double old_time = m_last_imu_time;
            const double stale_dt = std::min(dt, 0.2);
            // 断流期间按实际时长扩散协方差，恢复后不能保持断流前的过度自信。
            m_P_rot.array() += m_cfg.process_rot * dt;
            m_Pt.diagonal().array() += m_cfg.process_trans * dt;
            m_v_cov += Eigen::Matrix2d::Identity() * (0.5 * dt);
            m_P_bg += kBgYawRw * dt;
            const M3D before = m_R;
            m_theta.z() = normAngle(m_theta.z() + m_gyro_z * stale_dt);
            m_R = rpyToRot(m_theta);
            const V3D v_sensor = m_cfg.lever_valid
                ? m_cfg.r_base_lidar.transpose() * V3D(m_v.x(), m_v.y(), 0.0)
                : V3D(m_v.x(), m_v.y(), 0.0);
            m_p += bodyStep(before, m_R, v_sensor, stale_dt, m_cfg.lever_valid, m_cfg.lever_arm);
            // 平台段历史：外推封顶点 (old_time+stale_dt) 与恢复时刻 s.time 都写入
            // 同一状态，避免 histAt 跨断流区间线性插值把 0.2s 外推压缩到整个 gap。
            const double t_cap = std::min(s.time, old_time + stale_dt);
            PoseStamped h;
            h.trans = m_p;
            h.rot = m_R;
            pushHistory(t_cap, h);
            if (s.time > t_cap + 1e-6) pushHistory(s.time, h);
            m_last_imu_time = s.time;
            m_time = s.time;
            m_gyro_z = yaw_rate;
            return;
        }
        m_last_imu_time = s.time;
        m_time = s.time;
        m_gyro_z = yaw_rate;
        return;
    }
    // 姿态: 只积分 yaw; roll/pitch 由匹配与重力约束保持 (v1 简化, 见设计文档)
    const M3D before = m_R;
    m_theta.z() = normAngle(m_theta.z() + yaw_rate * dt);
    m_diag_yaw_int += yaw_rate * dt;
    {
        static int dn = 0;
        if (++dn % 400 == 0) {   // 2s @200Hz
            std::cout << "[ImuDiag] fusion_yaw=" << m_theta.z() * 57.2957795
                      << " proj_int=" << m_diag_yaw_int * 57.2957795
                      << " gz=" << s.gyro.z() << " yaw_rate=" << yaw_rate
                      << " b_yaw=" << m_bg_yaw
                      << " up=(" << m_up_body.x() << "," << m_up_body.y() << "," << m_up_body.z() << ")"
                      << std::endl;
        }
    }
    m_R = rpyToRot(m_theta);
    // 位置与外推共用同一刚体运动模型。
    {
        const Eigen::Vector3d v_sensor = m_cfg.lever_valid
            ? m_cfg.r_base_lidar.transpose() * Eigen::Vector3d(m_v.x(), m_v.y(), 0.0)
            : Eigen::Vector3d(m_v.x(), m_v.y(), 0.0);
        m_p += bodyStep(before, m_R, v_sensor, dt, m_cfg.lever_valid, m_cfg.lever_arm);
    }
    // 协方差扩散 (平移各向同性; 走廊里的各向异性来自"哪些方向被观测", 不是过程噪声本身)
    m_P_rot.array() += m_cfg.process_rot * dt;
    m_Pt.diagonal().array() += m_cfg.process_trans * dt;
    // yaw 与残余零偏的联合扩散: θ' = θ + (ω - b)dt, b' = b + w
    //   Var(θ') = Var(θ) + dt²·P_b - 2dt·Cov(θ,b);  Cov(θ',b) = Cov(θ,b) - dt·P_b
    // (process_rot 已在上一行加过; 这里只补与零偏相关的三项)
    m_P_rot(2) += m_P_bg * dt * dt - 2.0 * m_P_theta_bg * dt;
    m_P_theta_bg -= m_P_bg * dt;
    m_P_bg += kBgYawRw * dt;
    m_v_cov += Eigen::Matrix2d::Identity() * (0.5 * dt);
    m_last_imu_time = s.time;
    m_time = s.time;
    {
        PoseStamped h;
        h.trans = m_p;
        h.rot = m_R;
        // 可选 LIO 相对观测可能已把未来时间条目插入历史；IMU 条目必须有序插入。
        pushHistory(s.time, h);
    }
    m_gyro_z = yaw_rate;
}

void EkfPoseFusion::pushHistory(double t, const PoseStamped& s) {
    PoseStamped h = s;
    h.time = t;
    auto it = std::lower_bound(
        m_hist.begin(), m_hist.end(), t,
        [](const std::pair<double, PoseStamped>& e, double tt) { return e.first < tt; });
    if (it != m_hist.end() && std::fabs(it->first - t) <= 1e-6) {
        it->second = h;
    } else {
        m_hist.insert(it, std::make_pair(t, h));
    }
    while (m_hist.size() > 600) m_hist.pop_front();
}

void EkfPoseFusion::onOdom(const PoseStamped& odom) {
    onWheel(odom, {});
}

void EkfPoseFusion::onWheel(const PoseStamped& odom, const WheelAid& aid) {
    if (!std::isfinite(odom.time) || !odom.trans.allFinite() || !odom.rot.allFinite()) return;
    if (!m_valid) return;
    if (!m_have_odom) {
        m_last_odom = odom;
        m_last_odom_time = odom.time;
        m_odom_yaw = rotToRpy(odom.rot).z();
        m_have_odom = true;
        m_diag.odom_weight = 1.0;
        return;
    }
    const double dt = odom.time - m_last_odom_time;
    if (dt <= 1e-3) return;
    V3D dp = odom.trans - m_last_odom.trans;
    if (m_cfg.lever_valid) dp -= (odom.rot - m_last_odom.rot) * m_cfg.lever_arm;
    const double speed = dp.head<2>().norm() / dt;
    if (m_cfg.max_odom_speed > 0.0 && speed > m_cfg.max_odom_speed) {
        m_last_odom = odom;
        m_last_odom_time = odom.time;
        m_odom_yaw = rotToRpy(odom.rot).z();
        m_odom_vel.reset();
        m_have_prev_match = false;
        m_odom_slip_weight = 1.0;
        m_diag.odom_weight = 0.0;   // 未参与融合
        return;   // 打滑/毛刺样本, 整包丢弃 (与 imu_ekf 先验一致)
    }
    // Never use integrated filter motion as independent evidence for its own input.
    double weight = aid.enabled ? aid.weight :
        (odom.time - m_last_match_time <= .4 ? m_odom_slip_weight : 1.0);
    // 横摆率一致性: 打滑时轮速差速给出的转角与陀螺不一致
    if (!aid.enabled && m_have_imu && std::abs(odom.time - m_last_imu_time) <= .08 &&
        m_cfg.slip_yaw_thresh_deg > 0.0) {
        const double yaw_rate =
            normAngle(rotToRpy(odom.rot).z() - m_odom_yaw) / dt;
        const double thresh = m_cfg.slip_yaw_thresh_deg * M_PI / 180.0;
        if (std::fabs(yaw_rate - m_gyro_z) > thresh) {
            weight = std::max(m_cfg.odom_weight_min, weight * 0.2);
        }
    }
    weight = std::max(m_cfg.odom_weight_min, std::min(1.0, weight));
    m_diag.odom_weight = weight;

    // 体系速度观测 (2026-11-23 修正, 与 EkfMotionPrior::onOdom 同款): ROS 层送来的 odom 是
    // IMU/雷达体在 odom 系的位姿. 有安装外参时换算到 base: 减掉雷达绕 base 的轨道位移,
    // 用 base 在 odom 系的朝向转回体系.
    // 2026-12-03: 速度用**窗口差分** (odom_vel_window.h) —— 单帧差分在"一帧不动、下一帧走
    // 双倍"的里程计上是 0/2v 交替的伪观测。窗口不够长时本样本不产生速度观测。
    Eigen::Vector2d z = Eigen::Vector2d::Zero();
    bool have_z = false;
    {
        Eigen::Vector2d p_b;
        double psi = 0.0;
        if (m_cfg.lever_valid) {
            const M3D R_ob = odom.rot * m_cfg.r_base_lidar.transpose();   // base -> odom
            const V3D t_bl = m_cfg.r_base_lidar * m_cfg.lever_arm;        // 雷达原点 (base 系)
            p_b = (odom.trans - R_ob * t_bl).head<2>();                   // base 原点 (odom 系)
            psi = std::atan2(R_ob(1, 0), R_ob(0, 0));
        } else {
            p_b = odom.trans.head<2>();
            psi = std::atan2(odom.rot(1, 0), odom.rot(0, 0));
        }
        double span = 0.0;
        have_z = m_odom_vel.push(odom.time, p_b, psi, z, span);
    }
    if (have_z) {
        // 权重 w 等价于把观测噪声放大 1/w²
        for (int i = 0; i < 2; ++i) {
            const double w = aid.enabled && i == 1 ? 1.0 : weight;
            const double r = 0.15 * 0.15 / std::max(w * w, 1e-6);
            const double k = m_v_cov(i, i) / (m_v_cov(i, i) + r);
            if (!std::isfinite(k)) continue;
            m_v(i) += k * (z(i) - m_v(i));
            m_v_cov(i, i) = (1.0 - k) * m_v_cov(i, i);
        }
    }
    if (aid.vo_time >= 0 && aid.vo_time >= m_last_vo + .39) {
        const double k = m_v_cov(0,0) / (m_v_cov(0,0) + .04);
        m_v.x() += k * (aid.vo_speed - m_v.x());
        m_v_cov(0,0) *= 1-k;
        m_last_vo = aid.vo_time;
    }
    m_last_odom = odom;
    m_last_odom_time = odom.time;
    m_odom_yaw = rotToRpy(odom.rot).z();
}

void EkfPoseFusion::onMatch(const PoseStamped& pose,
                            const Eigen::Matrix<double, 6, 6>& cov,
                            const MatchResult& res) {
    if (!m_valid) {
        reset(pose);
        return;
    }
    // 迟到超过历史窗口的乱序观测：先拒收，不能触碰打滑门控锚点或其他状态。
    if (!std::isfinite(pose.time) || pose.time < m_anchor_time - 1e-6 ||
        (!m_hist.empty() && pose.time < m_hist.front().first - 1e-6)) {
        ++m_diag.rejected_stale;
        return;
    }
    const bool comparable = res.trans_observability_valid &&
        res.trans_ratio >= m_cfg.degenerate_trans_ratio && !m_axis_hold &&
        m_have_odom && std::abs(pose.time - m_last_odom.time) <= .025;
    // ---- 延迟观测: 先把状态退回到匹配时刻 t_a (2026-11-23) ----
    // IMU 从回调线程实时积分, 匹配到达时状态已在 now = 最新 IMU 时刻, 晚于帧末
    // t_a (处理延迟 0.1~0.4s). 旧实现直接拿 pose(t_a) 与 now 的状态比, 转弯时
    // 新息里混着 ω·(now - t_a) (回放 ~10°), 被当成误差往回拉 -> 融合 yaw 恒落后
    // IMU 积分 ([ImuDiag] 实测少 35°), 发布位姿的 yaw 跟不上转弯.
    // 相对运动与锚点无关: 退回 t_a -> 算新息/修正 -> 把 (t_a, now] 的相对运动接回.
    PoseStamped S_a;                                  // t_a 时刻的滤波器状态
    Eigen::Matrix3d dR_rel = Eigen::Matrix3d::Identity();   // t_a -> now 相对旋转
    Eigen::Vector3d dp_rel = Eigen::Vector3d::Zero();       // t_a -> now 相对位移 (t_a 系)
    const bool delayed = histAt(pose.time, S_a);
    const bool future_obs = !delayed && !m_hist.empty() &&
                            pose.time > m_hist.back().first + 1e-6;
    if (delayed) {
        dR_rel = S_a.rot.transpose() * m_R;
        dp_rel = S_a.rot.transpose() * (m_p - S_a.trans);
    } else if (future_obs) {
        // 观测晚于最新 IMU：用同一外推模型在当前时刻求观测时刻状态做新息，
        // 但修正施加在当前传播时刻，不把状态时钟推到未来，避免后续 IMU/预测重复积分。
        S_a = predict(pose.time);
    } else {
        S_a.trans = m_p;
        S_a.rot = m_R;
    }
    // ---- 新息 (与匹配同时刻) ----
    const Eigen::Vector3d e_rot = rotLog(pose.rot * S_a.rot.transpose());
    const Eigen::Vector3d e_trans = pose.trans - S_a.trans;
    // ---- 观测噪声: 旋转取对角; 平移优先用完整 3×3 块 (各向异性) ----
    Eigen::Matrix<double, 6, 1> Rdiag;
    for (int i = 0; i < 3; ++i) {
        Rdiag(i) = std::max(cov(i, i), m_cfg.rot_cov_floor);
    }
    // matcher 把平移信息矩阵的特征基协方差写进 cov 的 3×3 块 (2026-11-30)。
    // 只填对角线的旧匹配器这里得到对角阵, 与 legacy 行为一致。
    Eigen::Matrix3d R_trans = cov.block<3, 3>(3, 3);
    if (!R_trans.allFinite() || R_trans.cwiseAbs().maxCoeff() < 1e-12) {
        R_trans.setZero();
        for (int i = 0; i < 3; ++i) {
            R_trans(i, i) = std::max(cov(3 + i, 3 + i), m_cfg.trans_cov_floor);
        }
    }
    // ---- 平移观测更新 (2026-11-30 长走廊; 0=legacy 1=directional 2=shadow) ----
    // directional (2026-12-05 改为完整协方差): K = P (P+R)⁻¹, 增益在 K 自己的特征基里限幅,
    // 后验 P⁺ = G P G 保留交叉项 (trans_cov_update.h). P 为对角且与 R 同轴时, 与旧的逐方向
    // 标量增益 (directional_update.h) 数值一致; 完整协方差下还能表达"沿廊不准、横向准".
    // Explicit axis replacement must suppress this component of the 3D
    // observation even in the default coordinate-wise update mode.
    const bool directional = m_cfg.trans_update_mode == 1 ||
        (m_axis_hold && m_axis_hold_dir.head<2>().squaredNorm() > 1e-12);
    const bool dir_mode = directional || m_cfg.trans_update_mode == 2;
    TransUpdateResult tres;
    bool use_dir = false;
    bool axis_hold = false;
    bool hold_requested = false;
    if (dir_mode) {
        // ---- 退化/走廊: 沿轴不修 (2026-12-03, degeneracy-aware) ----
        // 走廊态 (corridor monitor) 或平移退化帧里, 匹配协方差最弱的特征方向 (投到水平面)
        // 视为"没被观测": 增益为 0, 协方差在该方向不收缩 —— P 随过程噪声沿廊变长;
        // 其余 (横向) 方向照常修正、收缩. 出走廊/特征恢复可观时, 增益把累计漂移锚回来
        // (标准 solution remapping). (对角 P 时代只能整个平移协方差都不缩.)
        Eigen::Vector3d weak_dir = Eigen::Vector3d::Zero();
        if (R_trans.allFinite() && e_trans.allFinite() && m_Pt.allFinite()) {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(0.5 * (R_trans + R_trans.transpose()));
            if (es.info() == Eigen::Success) {
                int iw = 0;
                if (es.eigenvalues()(1) > es.eigenvalues()(iw)) iw = 1;
                if (es.eigenvalues()(2) > es.eigenvalues()(iw)) iw = 2;
                Eigen::Vector3d vw = es.eigenvectors().col(iw);
                vw.z() = 0.0;
                if (vw.norm() > 1e-6) weak_dir = vw.normalized();
            }
        }
        // 显式 hold 轴优先: 上层纵向多假设滤波器管理的走廊方向, 即使当前匹配
        // 协方差特征方向漂到别处, 也必须沿该轴保持 (否则错位解会灌进 ESKF).
        if (m_axis_hold && m_axis_hold_dir.head<2>().squaredNorm() > 1e-12) {
            weak_dir = Eigen::Vector3d(m_axis_hold_dir.x(), m_axis_hold_dir.y(), 0.0);
            weak_dir.normalize();
        }
        hold_requested =
            m_axis_hold ||
            (m_cfg.degenerate_trans_ratio > 0.0 && res.trans_ratio >= 0.0 &&
             res.trans_ratio < m_cfg.degenerate_trans_ratio);
        axis_hold = directional && hold_requested &&
                    weak_dir.squaredNorm() > 1e-12;
        tres = transCovUpdate(m_Pt, R_trans, e_trans, m_cfg.gain_trans, m_cfg.trans_cov_floor,
                              axis_hold, weak_dir);
        use_dir = directional && tres.ok;
    }
    // ---- 卡方门控 ----
    double chi2 = 0.0;
    for (int i = 0; i < 3; ++i) chi2 += e_rot(i) * e_rot(i) / (m_P_rot(i) + Rdiag(i));
    if (use_dir) {
        chi2 += tres.chi2;   // 方向性 (完整协方差): 弱方向的大方差会把新息吃掉
    } else {
        for (int i = 0; i < 3; ++i) {
            const double r = std::max(R_trans(i, i), m_cfg.trans_cov_floor);
            chi2 += e_trans(i) * e_trans(i) / (m_Pt(i, i) + r);
        }
    }
    m_diag.last_chi2 = chi2;
    bool chi2_bypass = false;
    if (m_chi2_bypass_frames > 0) {
        --m_chi2_bypass_frames;
        chi2_bypass = true;
    }
    if (!chi2_bypass && m_cfg.chi2_gate > 0.0 && chi2 > m_cfg.chi2_gate) {
        ++m_diag.rejected_chi2;
        m_Pt.diagonal().array() += 0.02;   // 拒收后放宽, 让下一帧更容易通过
        m_P_rot.array() += 0.005;
        // 拒收不改变状态时钟；延迟观测被拒时不能把 m_time 回退到旧观测时间。
        return;
    }
    // 通过新息门后才更新航向和打滑参考，拒收帧不能影响下一次运动分类。
    // ---- 原地旋转: 丢弃平移分量 (旋转时车体位置不应变化) ----
    bool in_place = false;
    if (m_cfg.reject_in_place_trans) {
        M3D base_rot = pose.rot;
        if (m_cfg.lever_valid) base_rot = pose.rot * m_cfg.r_base_lidar.transpose();
        const double yaw_now = std::atan2(base_rot(1, 0), base_rot(0, 0));
        const double yaw_step = m_have_last_match
            ? std::fabs(normAngle(yaw_now - m_last_match_yaw)) : 0.0;
        const bool nearly_static = m_v.norm() < 0.05;
        if (nearly_static && yaw_step > m_cfg.in_place_yaw_step_deg * M_PI / 180.0) {
            in_place = true;
        }
        m_last_match_yaw = yaw_now;
        m_have_last_match = true;
    }
    // ---- 增益 (协方差决定, 上限 gain_*) ----
    // yaw 与 roll/pitch 同一口径 K = P/(P+R), R 取匹配 Hessian 的 yaw 块 (2026-12-02,
    // 替代原固定 yaw_gain 互补滤波): 走廊里两侧墙把航向约束得很死 -> R_yaw 小 ->
    // 增益自动变大, 匹配的修正能真正落到位姿上; 空旷/对称区 R_yaw 大 -> 增益自动变小,
    // 陀螺接管。"弱观测"由协方差识别, 不靠阈值。
    Eigen::Matrix<double, 6, 1> gain;
    for (int i = 0; i < 3; ++i) {
        gain(i) = std::min(m_cfg.gain_rot, m_P_rot(i) / (m_P_rot(i) + Rdiag(i)));
        gain(3 + i) = std::min(m_cfg.gain_trans,
                               m_Pt(i, i) /
                                   (m_Pt(i, i) + std::max(R_trans(i, i), m_cfg.trans_cov_floor)));
    }
    Eigen::Vector3d d_rot = gain.head<3>().asDiagonal() * e_rot;
    // ---- yaw 与残余零偏 b_yaw 的联合标量更新 (观测 z=θ_yaw, H=[1 0]) ----
    //   S = P_θ + R_yaw;  K_θ = P_θ/S;  K_b = Cov(θ,b)/S (传播保证为负)
    //   θ += K_θ e;  b += K_b e。持续同向的 yaw 新息就是"没建模的零偏", 会被 b 吸收,
    //   推算用 (ω - b) 后新息自然回零 —— 不需要任何门限。
    // 注入/重定位后的第一帧高匹配是地图一致解 (重定位语义): yaw 全量采纳, 不动零偏。
    double k_yaw = gain(2);
    double db_yaw = 0.0;
    if (m_anchor_yaw_next) {
        m_anchor_yaw_next = false;   // 只此一次
        k_yaw = 1.0;
        d_rot.z() = e_rot.z();
    } else {
        const double S_yaw = m_P_rot(2) + Rdiag(2);
        db_yaw = (m_P_theta_bg / S_yaw) * e_rot.z();
    }

    Eigen::Vector3d d_trans = gain.tail<3>().asDiagonal() * e_trans;
    // 方向性修正 (或 shadow 对照)
    if (dir_mode && tres.ok) {
        m_diag.shadow_trans_diff = (tres.K * e_trans - d_trans).norm();
        m_diag.dir_gain_weak = tres.gain.minCoeff();
        m_diag.dir_gain_strong = tres.gain.maxCoeff();
        m_diag.dir_chi2_trans = tres.chi2;
        if (use_dir) d_trans = tres.K * e_trans;   // 沿轴不修已含在 K 里 (弱方向行列为 0)
    } else {
        m_diag.shadow_trans_diff = -1.0;
        m_diag.dir_gain_weak = -1.0;
        m_diag.dir_gain_strong = -1.0;
        m_diag.dir_chi2_trans = -1.0;
    }
    // ---- 单帧修正限幅 (核心: 一次错配不可能瞬移) ----
    const double max_rot = m_cfg.max_correction_rot_deg * M_PI / 180.0;
    if (d_rot.norm() > max_rot && d_rot.norm() > 1e-12) {
        d_rot *= max_rot / d_rot.norm();
    }
    // 平移限幅随 "距上次匹配的时间内按当前速度能走的距离" 放宽 (2026-11-23): 固定
    // 0.15 m/帧的限幅在持续运动下等价于给输出加一个稳态滞后 (滞后 ≈ 限幅/增益),
    // 越快越落后 —— 实车推车 0.6 m/s 时发布位姿落后匹配 0.5~1.4 m.
    const double dtm = (m_last_match_time > 0.0 && pose.time > m_last_match_time)
                           ? std::min(pose.time - m_last_match_time, 1.0) : 0.0;
    const double max_trans_eff = m_cfg.max_correction_trans + m_v.norm() * dtm;
    if (d_trans.norm() > max_trans_eff && d_trans.norm() > 1e-12) {
        d_trans *= max_trans_eff / d_trans.norm();
    }
    // ---- 应用: 先修到 t_a 的状态, 再把 (t_a, now] 的相对运动接回来 ----
    Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    if (d_rot.norm() > 1e-12) axis = d_rot / d_rot.norm();
    const Eigen::Matrix3d dR = Eigen::AngleAxisd(d_rot.norm(), axis).toRotationMatrix();
    const Eigen::Matrix3d R_fix = dR * S_a.rot;
    if (in_place) {
        // 拒绝车体中心的平移观测。接受的转角仍会带动偏心 IMU 绕中心移动。
        d_trans.setZero();
        if (m_cfg.lever_valid) d_trans = (R_fix - S_a.rot) * m_cfg.lever_arm;
        ++m_diag.rejected_in_place;
    }
    const Eigen::Vector3d p_fix = S_a.trans + d_trans;
    if (delayed) {
        m_p = p_fix + R_fix * dp_rel;
        m_R = R_fix * dR_rel;
    } else if (future_obs) {
        // 对当前状态施加同一地图系修正（当前时刻 = 最新 IMU 时刻），
        // 这样后续 onImu 从旧传播时刻继续积分时不会重复计入 (now, pose.time)。
        // 将观测时刻的刚体修正反推回 IMU 时刻，外推段的位移也要旋转。
        m_p = (p_fix + dR * (m_p - S_a.trans)).eval();
        m_R = dR * m_R;
        if (!m_hist.empty()) {
            const auto tail = m_hist.back();
            reanchorHistory(tail.first, tail.second, m_p, m_R);
        }
    } else {
        m_p = p_fix;
        m_R = R_fix;
    }
    m_R = Eigen::Quaterniond(m_R).normalized().toRotationMatrix();
    m_theta = rotToRpy(m_R);
    // 历史尾部同步重锚 (下一次延迟观测要用修正后的链; 说明见 reanchorHistory)
    if (delayed) reanchorHistory(pose.time, S_a, p_fix, R_fix);
    // ---- 协方差更新 ----
    // 原地旋转帧 (in_place): 未采纳中心平移观测, 这里也不能收缩平移协方差 ——
    // 否则"没做平移观测"却降低了不确定度, 下一帧匹配增益被高估。
    const double P2_prev = m_P_rot(2);   // 更新前的 yaw 方差 (yaw 块单独按 k_yaw 处理)
    for (int i = 0; i < 3; ++i) {
        m_P_rot(i) = (1.0 - gain(i)) * m_P_rot(i) + m_cfg.rot_cov_floor;
    }
    {
        // yaw 与残余零偏联合更新 P' = (I-KH)P, H=[1 0]:
        //   Pθθ'=(1-Kθ)Pθθ;  Pθb'=(1-Kθ)Pθb;  Pbb'=Pbb-Kb·Pθb  (Kb=Pθb/(Pθθ+R), 为负)
        m_P_rot(2) = (1.0 - k_yaw) * P2_prev + m_cfg.rot_cov_floor;
        if (k_yaw >= 1.0) {
            m_P_theta_bg = 0.0;            // 重新锚定: yaw 与零偏不再相关
        } else {
            const double p_theta_bg_prev = m_P_theta_bg;
            const double k_b = p_theta_bg_prev / (P2_prev + Rdiag(2));
            m_P_theta_bg = (1.0 - k_yaw) * p_theta_bg_prev;
            m_P_bg = std::max(0.0, m_P_bg - k_b * p_theta_bg_prev);
        }
        // 应用零偏更新。物理上限 kBgYawMax: 残余零偏不应超过它, 触顶说明是匹配
        // 带偏而不是陀螺 —— 夹住并计数 (FusionDiag.bias_clamped), 不让它无界增长。
        m_bg_yaw += db_yaw;
        if (m_bg_yaw > kBgYawMax) { m_bg_yaw = kBgYawMax; ++m_diag.bias_clamped; }
        if (m_bg_yaw < -kBgYawMax) { m_bg_yaw = -kBgYawMax; ++m_diag.bias_clamped; }
        m_diag.last_gain_yaw = k_yaw;
        m_diag.yaw_bias = m_bg_yaw;
    }
    if (!in_place) {
        if (use_dir) {
            // 完整协方差的方向性更新. 沿轴不修 (axis_hold) 已含在里面: 弱方向的行列为 0,
            // 后验在该方向不收缩、其余方向照常 —— P 于是沿走廊变长 (横向准、沿廊不准).
            m_Pt = tres.cov_post;
        } else {
            // legacy (按世界轴逐轴增益): 对角 P 时就是 (1-k)·p + floor (与旧规则一致);
            // 完整 P 取 G P G + floor·I.
            const Eigen::Matrix3d G =
                (Eigen::Vector3d::Ones() - gain.tail<3>()).cwiseSqrt().asDiagonal();
            const Eigen::Matrix3d Pn = G * m_Pt * G;
            m_Pt = 0.5 * (Pn + Pn.transpose()) +
                   Eigen::Matrix3d::Identity() * m_cfg.trans_cov_floor;
        }
    }
    if (!future_obs) m_time = std::max(m_time, pose.time);
    m_anchor_time = std::max(m_anchor_time, pose.time);
    ++m_diag.accepted;
    m_diag.last_gain_trans = use_dir ? tres.gain.minCoeff() : gain(3);   // 方向性: 弱方向有效增益
    m_diag.last_gain_rot = gain(0);
    m_diag.applied_trans = d_trans.norm();
    m_diag.applied_rot_deg = d_rot.norm() * 180.0 / M_PI;
    // ---- 激光位移速度观测 (2026-11-23): 相邻两次被接受匹配的位移 -> 体系速度 ----
    // odom_mode=none 时这是融合层**唯一**的速度来源: 没有它, 位置只能靠限幅修正挪动
    // (0.15 m/帧 ≈ 0.75 m/s), 1~2 m/s 的推行必然落后, 再被马氏门限拒掉 (实车复现).
    // 与 EkfMotionPrior::onMatch 同款: 去杆臂 (雷达绕 base 划弧不是平移), 用 base yaw
    // 转回体系. 原地旋转时杆臂误差会伪装成速度, 跳过. 有 odom 时它的权重自然较低.
    // 退化方向不喂速度: 沿廊滑动时相邻匹配的位移不是真速度, 喂进去会形成
    // "匹配滑移 -> 速度偏大 -> 先验冲出去 -> 匹配再滑" 的正反馈 (2026-11-30 现场:
    // 30s 内 odom 10.5m, 位姿 path 22m/净位移 1.9m, 表现为持续回撤)。
    // 走廊沿轴保持态不喂匹配位移速度 (沿轴滑动不是真实速度);
    // 且单帧位移换算出的速度不能超过既有里程计物理上限 max_odom_speed ——
    // 匹配错解单帧跳 6.8m (0.1s -> 68m/s) 曾从这里灌进 m_v, predict 按它外推数米
    // (14004361 2026-12-17 18:07:36 走廊回撤 5.5m 后丢定位)。
    // 2026-12-22: 退化/走廊 hold 期间必须断开匹配速度观测 (原来只看 match_vel_min_ratio 与
    // m_axis_hold; 现在同时看当前帧的 hold_requested/degenerate 比例, 并清掉速度差分链,
    // 防止跨走廊段的滑移位移在出走廊后灌进 m_v 造成回撤).
    const double vel_ratio_min = std::max(m_cfg.match_vel_min_ratio,
                                          m_cfg.degenerate_trans_ratio);
    const bool vel_allowed = !in_place && !m_axis_hold && !hold_requested &&
                             (res.trans_ratio < 0.0 || res.trans_ratio >= vel_ratio_min);
    if (m_cfg.match_vel_r > 0.0 && vel_allowed) {
        if (m_lv_have_prev && pose.time > m_lv_prev_pose.time &&
            pose.time - m_lv_prev_pose.time < 1.0) {
            const double dtv = pose.time - m_lv_prev_pose.time;
            V3D dpw = pose.trans - m_lv_prev_pose.trans;
            if (m_cfg.lever_valid)
                dpw -= pose.rot * m_cfg.lever_arm - m_lv_prev_pose.rot * m_cfg.lever_arm;
            const M3D R_mb = m_cfg.lever_valid ? pose.rot * m_cfg.r_base_lidar.transpose()
                                               : pose.rot;
            const double cy = std::atan2(R_mb(1, 0), R_mb(0, 0));
            const double c = std::cos(cy), s = std::sin(cy);
            const Eigen::Vector2d z((c * dpw.x() + s * dpw.y()) / dtv,
                                    (-s * dpw.x() + c * dpw.y()) / dtv);
            const double r = m_cfg.match_vel_r * m_cfg.match_vel_r;
            const double vmax = m_cfg.max_odom_speed;
            if (z.allFinite() && (vmax <= 0.0 || z.norm() <= vmax)) {
                for (int i = 0; i < 2; ++i) {
                    const double k = m_v_cov(i, i) / (m_v_cov(i, i) + r);
                    m_v(i) += k * (z(i) - m_v(i));
                    m_v_cov(i, i) = (1.0 - k) * m_v_cov(i, i);
                }
            }
        }
        m_lv_have_prev = true;
        m_lv_prev_pose = pose;
    } else {
        // 退化/走廊保持/原地旋转期间断开速度差分链, 恢复后从干净的一帧重新起算.
        m_lv_have_prev = false;
    }
    m_last_match_time = pose.time;
    // ---- 打滑门控锚点 (只有被接受的匹配才更新) ----
    m_odom_slip_weight = 1.0;
    if (comparable && vel_allowed && m_have_prev_match &&
        pose.time > m_prev_match_pose.time && pose.time - m_prev_match_pose.time < .5 &&
        m_last_odom.time > m_prev_match_odom.time) {
        auto distance = [&](const PoseStamped& p, const PoseStamped& prev) {
            V3D d = p.trans - prev.trans;
            if (m_cfg.lever_valid) d -= (p.rot - prev.rot) * m_cfg.lever_arm;
            return d.head<2>().norm();
        };
        const double dm = distance(pose, m_prev_match_pose);
        const double dw = distance(m_last_odom, m_prev_match_odom);
        if (std::max(dm,dw) > .02)
            m_odom_slip_weight = dw <= .001 ? m_cfg.odom_weight_min : slipWeight(dm,dw,m_cfg);
    }
    m_have_prev_match = comparable && vel_allowed;
    m_prev_match_pose = pose;
    m_prev_match_odom = m_last_odom;
}

bool EkfPoseFusion::onAxisDisplacement(double from, double to, const V3D& axis, double residual,
                                       double gain, double cap, bool correct_velocity) {
    const double dt = to - from;
    if (!m_valid || !covers(to) || !(dt >= .18 && dt <= 1.3) || to < m_anchor_time - 1e-6 ||
        from < m_last_displacement - 1e-6 || !axis.allFinite() || std::abs(axis.z()) > 1e-6 ||
        std::abs(axis.norm() - 1.) > 1e-4 || !std::isfinite(residual) || std::abs(residual) > .5 ||
        !(gain > 0 && gain <= 1 && cap > 0 && cap <= .25))
        return false;

    // Spread the incremental drift over the measurement interval, leaving
    // the origin and its absolute covariance untouched. The history can be
    // shorter than the window because matching retains only the recent tail.
    const double step = std::clamp(gain * residual, -cap, cap);
    const V3D shift = axis * step;
    double dv = 0.;
    if (correct_velocity && std::abs(to - m_time) <= .2) {
        V3D forward = V3D::UnitX();
        if (m_cfg.lever_valid) forward = m_cfg.r_base_lidar.transpose() * forward.eval();
        const double proj = axis.dot(m_R * forward);
        // A mean displacement error must never launch a stopped robot or
        // reverse its velocity. Limit feedback to wheel over-reporting.
        if (std::abs(proj) > .85 && m_v.x() * proj * step < 0.)
            dv = std::clamp(step / (dt * proj), -std::min(.12, std::abs(m_v.x())),
                            std::min(.12, std::abs(m_v.x())));
    }
    // predict() extrapolates using the new velocity beyond the history tail.
    // Compensate the extrapolated portion once, without moving older states.
    const double future = m_last_imu_time > 0. ? std::clamp(to - m_last_imu_time, 0., .2) : 0.;
    V3D tail_shift = shift;
    if (future > 0. && dv != 0.) {
        V3D dv_sensor(dv, 0., 0.);
        if (m_cfg.lever_valid) dv_sensor = m_cfg.r_base_lidar.transpose() * dv_sensor.eval();
        const M3D end = Eigen::AngleAxisd(m_gyro_z * future, V3D::UnitZ()) * m_R;
        tail_shift -= bodyStep(m_R, end, dv_sensor, future, false, V3D::Zero());
    }
    m_p += tail_shift;
    m_v.x() += dv;
    for (auto& e : m_hist) {
        if (e.first <= from) continue;
        const double span = std::max(.001, to - future - from);
        e.second.trans += std::min(1., (e.first - from) / span) * tail_shift;
    }
    m_last_displacement = to;
    return true;
}

void EkfPoseFusion::onAxisObservation(const Eigen::Vector3d& axis, double offset,
                                      double sigma, double max_step) {
    if (!m_valid) return;
    if (!axis.allFinite() || !std::isfinite(offset) || !(sigma > 0.0)) return;
    Eigen::Vector3d u(axis.x(), axis.y(), 0.0);
    if (!u.allFinite() || u.norm() < 0.2) return;
    u.normalize();

    // 先验在轴上的投影方差 -> 标量 Kalman 增益 (完整协方差: p_uu = uᵀ P u)
    const Eigen::Vector3d Pu = m_Pt * u;
    const double p_uu = std::max(0.0, u.dot(Pu));
    const double s = p_uu + sigma * sigma;
    if (!(s > 1e-12) || !(p_uu > 1e-12)) return;

    const double g = p_uu / s;                 // 沿轴标量增益
    double delta = g * offset;                 // 本帧实际沿轴修正
    if (max_step > 0.0) delta = std::max(-max_step, std::min(max_step, delta));
    if (std::fabs(delta) < 1e-12) return;
    double beta = std::fabs(g * offset) > 1e-12 ? delta / (g * offset) : 0.0;
    beta = std::max(0.0, std::min(1.0, beta));  // 只允许"少用", 不放大
    if (!std::isfinite(beta) || beta <= 0.0) return;

    // 状态修正: m_p += beta * (P u / S) * offset (对角 P 时就是逐轴的 P_i·u_i/S·offset)
    const Eigen::Vector3d dp = beta * (Pu / s) * offset;
    m_p += dp;
    // 协方差: P -= beta * (P u)(P u)ᵀ / S (对角 P 时退化为逐轴的 P_i - beta·(P_i u_i)²/S),
    // 再抬到特征值下限 (对角 P 时就是逐轴的 max(P_i, floor))
    {
        Eigen::Matrix3d Pn = m_Pt - beta * (Pu * Pu.transpose()) / s;
        Pn = 0.5 * (Pn + Pn.transpose());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> ep(Pn);
        if (ep.info() == Eigen::Success) {
            Eigen::Vector3d lp = ep.eigenvalues();
            for (int i = 0; i < 3; ++i) lp(i) = std::max(lp(i), m_cfg.trans_cov_floor);
            Pn = ep.eigenvectors() * lp.asDiagonal() * ep.eigenvectors().transpose();
        }
        m_Pt = 0.5 * (Pn + Pn.transpose());
    }
    // 历史尾部同步: 下一帧的延迟观测回退到的是修正前的链, 只修正最近 0.5s,
    // 避免把很久以前(修正不适用)的位姿一起挪走。
    for (auto& e : m_hist) {
        if (e.first >= m_time - 0.5) e.second.trans += dp;
    }
    ++m_diag.axis_updates;
    m_diag.last_axis_offset = offset;
    m_diag.last_axis_applied = delta;
}

void EkfPoseFusion::onRelative(const PoseStamped& pose,
                               const Eigen::Matrix<double, 6, 6>& cov) {
    if (!m_valid) return;
    auto anchor = [&]() {
        m_rel_prev_lio = pose;
        m_rel_prev_state_p = m_p;
        m_rel_prev_state_R = m_R;
        m_have_rel_prev = true;
    };
    if (!m_have_rel_prev) {
        // 首帧只做锚定: 相对观测没有绝对信息, 需要一个基准才能比较增量
        anchor();
        return;
    }
    // 连续性保护: LIO 复位/模式切换/长时间丢帧后位姿会跳变, 此时重新锚定,
    // 否则一次跳变会被当成真实位移拉进位姿。
    const double rel_gap = pose.time - m_rel_prev_lio.time;
    const double rel_step = (pose.trans - m_rel_prev_lio.trans).norm();
    if (!(rel_gap > 0.0) || rel_gap > m_cfg.rel_max_gap ||
        !std::isfinite(rel_step) || rel_step > m_cfg.rel_max_step) {
        anchor();
        ++m_diag.relative_reanchored;
        return;
    }
    // 两个增量都在**上一锚点的体体系**里比较, 修正也回到同一参考系,
    // 避免转弯时把"坐标系旋转"误当成横向位移。
    const Eigen::Vector3d d_lio =
        m_rel_prev_lio.rot.transpose() * (pose.trans - m_rel_prev_lio.trans);
    const Eigen::Vector3d d_state =
        m_rel_prev_state_R.transpose() * (m_p - m_rel_prev_state_p);
    const Eigen::Vector3d e = d_lio - d_state;
    if (!e.allFinite()) {
        anchor();
        ++m_diag.relative_reanchored;
        return;
    }

    // 观测噪声: 取协方差平移块的均值 + 下限 (点数少时协方差会被低估)
    double r = 0.0;
    for (int i = 0; i < 3; ++i) {
        r += std::max(cov(3 + i, 3 + i), m_cfg.trans_cov_floor);
    }
    r /= 3.0;
    // 位置协方差均值 -> 标量增益, 上限 gain_trans
    const double p = m_Pt.trace() / 3.0;

    // 新息门控: 平滑但错误的 LIO 不能每帧都拉满 max_correction_trans
    const double chi2 = e.squaredNorm() / std::max(p + r, 1e-9);
    m_diag.last_rel_chi2 = chi2;
    if (m_cfg.rel_chi2_gate > 0.0 && (!std::isfinite(chi2) ||
                                      chi2 > m_cfg.rel_chi2_gate)) {
        ++m_diag.relative_rejected;
        return;   // 保持锚点, 等 LIO 回到一致再继续用
    }

    double k = p / (p + r);
    if (!std::isfinite(k)) k = 0.0;
    k = std::min(m_cfg.gain_trans, k);

    Eigen::Vector3d d = k * e;
    if (d.norm() > m_cfg.max_correction_trans && d.norm() > 1e-12) {
        d *= m_cfg.max_correction_trans / d.norm();
    }
    const Eigen::Vector3d dp_rel = m_rel_prev_state_R * d;
    // 先在修正前的历史里取观测时刻状态，再把观测时刻之后的条目平移，并在
    // pose.time 处插入/覆盖一条修正后的状态，避免跨相邻条目插值时只得到部分修正。
    PoseStamped state_at_obs;
    const bool have_state_at_obs = histAt(pose.time, state_at_obs);
    m_p += dp_rel;
    for (auto& e : m_hist) {
        if (e.first > pose.time + 1e-6) e.second.trans += dp_rel;
    }
    if (have_state_at_obs) {
        state_at_obs.trans += dp_rel;
        state_at_obs.time = pose.time;
        auto it = std::lower_bound(m_hist.begin(), m_hist.end(), pose.time,
            [](const std::pair<double, PoseStamped>& e, double t) { return e.first < t; });
        if (it != m_hist.end() && std::fabs(it->first - pose.time) <= 1e-6) {
            it->second = state_at_obs;
        } else {
            m_hist.insert(it, std::make_pair(pose.time, state_at_obs));
        }
    } else if (!m_hist.empty() && pose.time >= m_hist.back().first - 1e-6) {
        PoseStamped h;
        h.time = pose.time;
        h.trans = m_p;
        h.rot = m_R;
        if (pose.time > m_hist.back().first + 1e-6)
            m_hist.emplace_back(pose.time, h);
        else
            m_hist.back().second = h;
    }
    while (m_hist.size() > 600) m_hist.pop_front();
    m_Pt = (1.0 - k) * m_Pt +
           Eigen::Matrix3d::Identity() * m_cfg.trans_cov_floor;
    m_Pt = 0.5 * (m_Pt + m_Pt.transpose());
    m_time = std::max(m_time, pose.time);

    ++m_diag.relative_accepted;
    m_diag.last_rel_residual = e.norm();
    m_diag.last_rel_time = pose.time;
    anchor();   // 修正后重新锚定 (等价于滤波器的观测更新)
}

bool EkfPoseFusion::histAt(double t, PoseStamped& out) const {
    if (m_hist.empty() || !std::isfinite(t)) return false;
    if (t == m_hist.back().first) {
        out = m_hist.back().second;
        out.time = t;
        return true;
    }
    if (t < m_hist.front().first || t > m_hist.back().first) return false;
    size_t lo = 0, hi = m_hist.size() - 1;
    while (hi - lo > 1) {
        const size_t mid = (lo + hi) / 2;
        if (m_hist[mid].first <= t) lo = mid; else hi = mid;
    }
    const auto& a = m_hist[lo];
    const auto& b = m_hist[hi];
    const double d = b.first - a.first;
    const double u = (d > 1e-9) ? std::max(0.0, std::min(1.0, (t - a.first) / d)) : 0.0;
    Eigen::Quaterniond qa(a.second.rot), qb(b.second.rot);
    qa.normalize();
    qb.normalize();
    out = a.second;
    out.rot = qa.slerp(u, qb).toRotationMatrix();
    out.trans = (1.0 - u) * a.second.trans + u * b.second.trans;
    out.time = t;
    return true;
}

bool EkfPoseFusion::covers(double t) const {
    if (!m_valid || !std::isfinite(t) || m_hist.empty() || t < m_hist.front().first)
        return false;
    return t <= m_hist.back().first ||
           (m_have_imu && t >= m_last_imu_time && t - m_last_imu_time <= 0.2);
}

PoseStamped EkfPoseFusion::predict(double t) const {
    PoseStamped out;
    // **过去时刻: 历史插值** (2026-11-23). 延迟观测修正后状态始终在"最新 IMU 时刻",
    // 帧末 t_a 比它早一个处理延迟; 直接返回当前状态 = 拿"现在"的位姿盖 t_a 的时间戳,
    // 转弯 40°/s × 0.2s 就差 8°. 历史尾部已随观测重锚, 插值出来的就是修正后的位姿.
    bool past = histAt(t, out);
    if (!past && !m_hist.empty() && t <= m_hist.front().first) {
        // 仅供内部预测兜底。对外查询必须先检查 covers()。
        out = m_hist.front().second;
        out.time = t;
        past = true;
    }
    if (!past) {
        out.time = t;
        out.trans = m_p;
        out.rot = m_R;
    }
    const Eigen::Vector3d v_sensor = m_cfg.lever_valid
        ? m_cfg.r_base_lidar.transpose() * Eigen::Vector3d(m_v.x(), m_v.y(), 0.0)
        : Eigen::Vector3d(m_v.x(), m_v.y(), 0.0);
    out.vel = out.rot * v_sensor;
    const double dt = (m_last_imu_time > 0.0) ? (t - m_last_imu_time) : 0.0;
    // 外推有界 (最多 0.2s) 且连续：超过上限后保持最后有效外推值，不再在 0.5s
    // 处突然回退到未外推状态。onImu 的长间隔分支按同一上限把状态推进到该点。
    const double dt_ext = std::min(dt, 0.2);
    if (!past && dt_ext > 0.0) {
        // 与 onImu 相同，仅绕世界竖直轴积分。不能在预测阶段临时放开 roll/pitch。
        out.rot = Eigen::AngleAxisd(m_gyro_z * dt_ext, V3D::UnitZ()) * m_R;
        out.trans += bodyStep(m_R, out.rot, v_sensor, dt_ext, m_cfg.lever_valid, m_cfg.lever_arm);
        out.vel = out.rot * v_sensor;
        if (dt > 0.2) out.vel = Eigen::Vector3d::Zero();
    }
    return out;
}

void EkfPoseFusion::reanchorHistory(double t_a, const PoseStamped& S_a,
                                    const Eigen::Vector3d& p_fix, const Eigen::Matrix3d& R_fix) {
    // 保留锚点前半秒用于延迟 TF 查询。整段一起重锚，避免锚点处产生假速度。
    m_anchor_time = std::max(m_anchor_time, t_a);
    while (m_hist.size() > 1 && m_hist[1].first < t_a - 0.5) m_hist.pop_front();
    const Eigen::Matrix3d delta = R_fix * S_a.rot.transpose();
    for (auto& e : m_hist) {
        e.second.trans = (p_fix + delta * (e.second.trans - S_a.trans)).eval();
        e.second.rot = (delta * e.second.rot).eval();
    }
    PoseStamped fixed = S_a;
    fixed.trans = p_fix;
    fixed.rot = R_fix;
    pushHistory(t_a, fixed);
}

void EkfPoseFusion::onAbsolute(const PoseStamped& pose,
                               const Eigen::Matrix<double, 6, 6>& cov) {
    if (!m_valid) {
        reset(pose);
        return;
    }
    if (!std::isfinite(pose.time) || (!m_hist.empty() && pose.time < m_hist.front().first - 1e-6)) {
        ++m_diag.rejected_stale;
        return;
    }
    // ---- 延迟观测: 与 onMatch 同款, 先把状态退回到观测时刻 t_a ----
    // 绝对观测的时间戳是传感器采样时刻, 早于帧末/处理时刻; 不回退的话新息里混着
    // v·(now - t_a) 与 ω·(now - t_a), 被当成位置/航向误差往回拉 (onMatch 同一处的修复).
    PoseStamped S_a;
    Eigen::Matrix3d dR_rel = Eigen::Matrix3d::Identity();
    Eigen::Vector3d dp_rel = Eigen::Vector3d::Zero();
    const bool delayed = histAt(pose.time, S_a);
    const bool future_obs = !delayed && !m_hist.empty() &&
                            pose.time > m_hist.back().first + 1e-6;
    if (delayed) {
        dR_rel = S_a.rot.transpose() * m_R;
        dp_rel = S_a.rot.transpose() * (m_p - S_a.trans);
    } else if (future_obs) {
        S_a = predict(pose.time);
    } else {
        S_a.trans = m_p;
        S_a.rot = m_R;
    }
    // ---- 新息 (与观测同时刻): 平面位置 + 绕重力轴 (世界 z) 的航向 ----
    Eigen::Vector3d e_trans = pose.trans - S_a.trans;
    e_trans.z() = 0.0;                 // 2D 观测不观测 z
    // up (传感器系的重力轴) 只用于把协方差投影到重力轴上 —— 那一步坐标系是对的。
    Eigen::Vector3d up = m_up_valid ? m_up_body
                                    : (m_cfg.up_body_valid ? m_cfg.up_body
                                                           : Eigen::Vector3d::UnitZ());
    if (!up.allFinite() || up.norm() < 1e-9) up = Eigen::Vector3d::UnitZ();
    up.normalize();
    // 航向新息 = 世界系旋转向量的 z 分量 (e_rot 是左乘的相对旋转, 与 onMatch 同款)。
    // ★不能对 up 点乘 (2026-12-17 根因): up 是 IMU 系的向量 (本车 (-0.025,0.67,0.74)), 当世界轴
    // 用时新息只剩 0.742 倍, 修正还绕一根与世界 z 夹角 42° 的轴转 —— 67% 变成倾斜进了状态
    // (= 运动先验的锚点), 先验的零偏被学到垂直重力轴的方向上 (14004361 停桩 7.5h:
    // 0.124 rad/s -> 预测位姿 0.09 m/s 漂出 8m)。见 test_pose_fusion / test_ekf_prior。
    const Eigen::Vector3d e_rot = rotLog(pose.rot * S_a.rot.transpose());
    const double e_yaw = e_rot.z();
    // ---- 观测噪声: 平移取协方差的平面块 (world 系); z 没被观测 (无论提供方怎么填, 反光板节点
    // 填的是 0); 航向取旋转协方差在重力轴上的分量 ----
    Eigen::Matrix3d R_trans = Eigen::Matrix3d::Zero();
    R_trans.topLeftCorner<2, 2>() = cov.block<2, 2>(3, 3);
    if (!R_trans.allFinite() || R_trans.cwiseAbs().maxCoeff() < 1e-12) {
        R_trans = Eigen::Matrix3d::Identity() * 0.01;      // 没给协方差: 按 10 cm
    }
    // z 的占位方差取平面块均值: 它的增益被下面的 hold 精确置零, 但下限处理是相对 R 的最小
    // 特征值做的 —— 取均值保证最小特征值来自平面块, 占位值不影响平面块的比例.
    R_trans(2, 2) = 0.5 * (R_trans(0, 0) + R_trans(1, 1));
    Eigen::Matrix3d C_rot = cov.block<3, 3>(0, 0);
    C_rot = 0.5 * (C_rot + C_rot.transpose());
    if (!C_rot.allFinite()) C_rot = Eigen::Matrix3d::Identity();
    const double R_yaw = std::max(up.dot(C_rot * up), m_cfg.rot_cov_floor);
    // ---- 增益 K = P (P+R)⁻¹ (完整协方差, trans_cov_update.h); 航向绕重力轴 ----
    // 不做卡方门控、不做单帧限幅: 这两样是给"可能错配的扫描匹配"准备的. 绝对观测稀疏而权威,
    // 它的信任度就是自己的协方差; 错观测的完整性要在观测源头保证 (>=3 块反光板的残差自检).
    const TransUpdateResult tres =
        transCovUpdate(m_Pt, R_trans, e_trans, m_cfg.gain_trans, m_cfg.trans_cov_floor,
                       /*hold_valid=*/true, Eigen::Vector3d::UnitZ());
    Eigen::Vector3d d_trans = Eigen::Vector3d::Zero();
    if (tres.ok) {
        d_trans = tres.K * e_trans;
        d_trans.z() = 0.0;                     // z 没被观测
        m_Pt = tres.cov_post;
        m_diag.last_abs_gain = tres.gain(1);   // 平面内较小的那个增益 (z 方向恒为 0, 不计)
    } else {
        for (int i = 0; i < 2; ++i) {          // 回退: 按世界轴
            const double r = std::max(R_trans(i, i), m_cfg.trans_cov_floor);
            const double k = std::min(m_cfg.gain_trans, m_Pt(i, i) / (m_Pt(i, i) + r));
            d_trans(i) = k * e_trans(i);
            m_Pt(i, i) = (1.0 - k) * m_Pt(i, i) + m_cfg.trans_cov_floor;
        }
        m_diag.last_abs_gain = -1.0;
    }
    const double p_yaw = up.cwiseAbs2().dot(m_P_rot);
    const double k_yaw =
        (p_yaw + R_yaw > 1e-12) ? std::min(m_cfg.gain_rot, p_yaw / (p_yaw + R_yaw)) : 0.0;
    // ---- 应用: 先修到 t_a 的状态, 再把 (t_a, now] 的相对运动接回来 (与 onMatch 同一写法) ----
    // 航向修正是世界系的旋转: 绕世界 z 左乘, roll/pitch 原样保留。
    const Eigen::Vector3d p_fix = S_a.trans + d_trans;
    const Eigen::Matrix3d R_fix =
        Eigen::AngleAxisd(k_yaw * e_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * S_a.rot;
    if (delayed) {
        m_p = p_fix + R_fix * dp_rel;
        m_R = R_fix * dR_rel;
    } else if (future_obs) {
        const Eigen::Matrix3d dRabs =
            Eigen::AngleAxisd(k_yaw * e_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        m_p += d_trans;
        m_R = dRabs * m_R;
        if (!m_hist.empty()) {
            const auto tail = m_hist.back();
            reanchorHistory(tail.first, tail.second, m_p, m_R);
        }
    } else {
        m_p = p_fix;
        m_R = R_fix;
    }
    m_R = Eigen::Quaterniond(m_R).normalized().toRotationMatrix();
    m_theta = rotToRpy(m_R);
    if (delayed) reanchorHistory(pose.time, S_a, p_fix, R_fix);   // 历史尾部同步重锚 (同 onMatch)
    // ---- 协方差: 航向沿重力轴收缩 (roll/pitch 原样); 不学陀螺零偏 (绝对锚的航向可观性弱) ----
    for (int i = 0; i < 3; ++i) {
        const double u2 = up(i) * up(i);
        m_P_rot(i) = (1.0 - k_yaw * u2) * m_P_rot(i) + m_cfg.rot_cov_floor * u2;
    }
    m_P_theta_bg *= (1.0 - k_yaw);
    ++m_diag.absolute_updates;
    m_diag.last_abs_applied = d_trans.norm();
}

bool EkfPoseFusion::getCov(Eigen::Matrix<double, 6, 6>& out) const {
    if (!m_valid) return false;
    out.setZero();
    for (int i = 0; i < 3; ++i) out(i, i) = m_P_rot(i);
    out.block<3, 3>(3, 3) = m_Pt;   // 平移块是完整的 (平面 2x2 含交叉项), 下游的 Mahalanobis 门据此各向异性
    return true;
}

}  // namespace rosiwit_slam
