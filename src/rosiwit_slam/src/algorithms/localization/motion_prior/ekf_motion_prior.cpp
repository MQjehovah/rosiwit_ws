#include "algorithms/localization/body_motion.h"
// src/algorithms/localization/motion_prior/ekf_motion_prior.cpp
#include "algorithms/localization/motion_prior/ekf_motion_prior.h"
#include <cmath>
#include <numeric>
#include <algorithm>
#include <iostream>

namespace rosiwit_slam {

namespace {
inline V3D meanOf(const std::deque<V3D>& d) {
    V3D s = V3D::Zero();
    for (const auto& v : d) s += v;
    return d.empty() ? s : s / static_cast<double>(d.size());
}
inline V3D stdOf(const std::deque<V3D>& d, const V3D& m) {
    V3D s = V3D::Zero();
    for (const auto& v : d) s += (v - m).cwiseProduct(v - m);
    return d.empty() ? s : (s / static_cast<double>(d.size())).cwiseSqrt();
}
inline Eigen::Matrix2d yawRot(double th) {
    const double c = std::cos(th), s = std::sin(th);
    Eigen::Matrix2d R;
    R << c, -s, s, c;
    return R;
}
}   // namespace

void EkfMotionPrior::reset(const PoseStamped& pose) {
    m_hist.clear();
    m_hist.emplace_back(pose.time, pose);
    m_q_free = Eigen::Quaterniond::Identity();
    m_qhist.clear();
    m_pose = pose;
    m_v.setZero();
    m_P = Eigen::Matrix2d::Identity() * 1.0;   // 初值不确定度 1 m/s
    m_odom_rejected = 0;
    m_odom_vel.reset();
    m_z_hist.clear();
    m_last_vo = -1;
    m_skip_velocity = false;
    m_last_imu_time = -1.0;
    m_first_imu = false;
    m_have_odom = false;
    m_wheel_rate_valid = false;
    m_still_s = 0.0;
    m_odom_time = -1.0;
    m_last_w = V3D::Zero();
    m_last_match_rot = pose.rot;
    m_last_match_time = pose.time;
    m_last_match_trans = pose.trans;
    m_gyro_bias.setZero();
    m_acc_bias.setZero();
    m_up_body = V3D::UnitZ();
    m_calibrated = false;
    m_cal_gyro.clear();
    m_cal_acc.clear();
}

void EkfMotionPrior::resetPose(const PoseStamped& pose) {
    // 与 reset() 相同, 但保留 m_gyro_bias / m_acc_bias / m_calibrated:
    // 零偏是传感器属性, 换解/重定位不改变它。清掉会让重定位后 yaw 以真实零偏
    // 速率自转, 直到 200 帧标定重新完成 (实机 1.5°/s × 数秒, 子图抹成扇形)。
    m_hist.clear();
    m_hist.emplace_back(pose.time, pose);
    m_q_free = Eigen::Quaterniond::Identity();
    m_qhist.clear();
    m_pose = pose;
    m_v.setZero();
    m_P = Eigen::Matrix2d::Identity() * 1.0;
    m_odom_rejected = 0;
    m_odom_vel.reset();
    m_z_hist.clear();
    m_last_vo = -1;
    m_skip_velocity = false;
    m_last_imu_time = -1.0;
    m_first_imu = false;
    m_have_odom = false;
    m_wheel_rate_valid = false;
    m_still_s = 0.0;
    m_odom_time = -1.0;
    m_last_w = V3D::Zero();
    m_last_match_rot = pose.rot;
    m_last_match_time = pose.time;
    m_last_match_trans = pose.trans;
    // m_up_body 与 m_calibrated 同属安装/标定结果：保留已标定的重力轴，
    // 否则无安装外参配置时重定位后不再重新标定，yaw 投影会退回错误 z 轴。
    if (!m_calibrated) m_up_body = V3D::UnitZ();
    // 已标定的零偏保留，未完成的标定窗口不可跨重置拼接。
    m_cal_gyro.clear();
    m_cal_acc.clear();
}

bool EkfMotionPrior::wheelsStill(double t) const {
    return m_wheel_rate_valid && std::abs(t - m_odom_time) <= 0.08 &&
           std::abs(m_odom_yaw_rate) < 0.01 && m_v.norm() < 0.05;
}

void EkfMotionPrior::onImu(const IMUSample& s) {
    if (!std::isfinite(s.time) || s.time <= m_last_imu_time ||
        !s.acc.allFinite() || !s.gyro.allFinite()) return;
    // ---- L11 静止标定 (与 ImuMotionPrior 同款) ----
    if (!m_calibrated && m_cfg.imu_calib_samples > 0) {
        // 匀速自转时陀螺方差接近零。轮速确认运动时，整段窗口作废。
        if ((m_wheel_rate_valid && std::abs(s.time - m_odom_time) <= 0.08 &&
             !wheelsStill(s.time)) || (m_first_imu && s.time - m_last_imu_time > m_cfg.max_dt)) {
            m_cal_gyro.clear();
            m_cal_acc.clear();
        }
        m_cal_gyro.push_back(s.gyro);
        m_cal_acc.push_back(s.acc);
        if (static_cast<int>(m_cal_gyro.size()) > m_cfg.imu_calib_samples) {
            m_cal_gyro.pop_front();
            m_cal_acc.pop_front();
        }
        if (static_cast<int>(m_cal_gyro.size()) == m_cfg.imu_calib_samples) {
            const V3D mg = meanOf(m_cal_gyro);
            const V3D ma = meanOf(m_cal_acc);
            const V3D sg = stdOf(m_cal_gyro, mg);
            const V3D sa = stdOf(m_cal_acc, ma);
            const bool is_static = (sg.norm() < m_cfg.static_gyro_std) &&
                                   (mg.norm() < (wheelsStill(s.time) ? 0.15 : 0.04)) &&
                                   (sa.norm() < m_cfg.static_accel_std) &&
                                   (std::fabs(ma.norm() - m_cfg.gravity) < m_cfg.static_accel_std);
            if (is_static) {
                m_gyro_bias = mg;
                m_up_body = ma.normalized();
                m_calibrated = true;
            } else {
                m_cal_gyro.pop_front();
                m_cal_acc.pop_front();
            }
        }
    }

    if (!m_first_imu) {
        m_last_imu_time = s.time;
        m_first_imu = true;
        m_last_w = s.gyro - m_gyro_bias;
        return;
    }
    const double dt = s.time - m_last_imu_time;
    if (dt <= 0.0 || dt > m_cfg.max_dt) {
        // 断流/重置后的首包：按 predict 的同一外推上限 0.2s 把旧角速度的预测
        // 补进状态以保持输出连续，随后改用新样本角速度，不再沿用断流前旧值。
        if (dt > 0.0) {
            const double old_time = m_last_imu_time;
            const double stale_dt = std::min(dt, 0.2);
            // 断流时长为过程噪声扩散，避免恢复后先验过度自信。
            m_P += Eigen::Matrix2d::Identity() * (m_cfg.ekf_q_v * dt);
            const M3D before = m_pose.rot;
            const V3D angle_inc = m_last_w * stale_dt;
            const double an = angle_inc.norm();
            if (an > 1e-12) {
                const M3D dR = Eigen::AngleAxisd(an, angle_inc / an).toRotationMatrix();
                m_pose.rot = m_pose.rot * dR;
                m_q_free = (m_q_free * Eigen::Quaterniond(dR)).normalized();
            }
            const V3D v_sensor = m_cfg.lever_valid
                ? m_cfg.r_base_lidar.transpose() * V3D(m_v.x(), m_v.y(), 0.0)
                : V3D(m_v.x(), m_v.y(), 0.0);
            m_pose.trans += bodyStep(before, m_pose.rot, v_sensor, stale_dt,
                                     m_cfg.lever_valid, m_cfg.lever_arm);
            // 外推封顶点 + 恢复时刻平台段: 不把 0.2s 外推压缩到整个断流区间。
            const double t_cap = std::min(s.time, old_time + stale_dt);
            m_pose.time = t_cap;
            m_hist.emplace_back(t_cap, m_pose);
            m_qhist.emplace_back(t_cap, m_q_free);
            if (s.time > t_cap + 1e-6) {
                m_pose.time = s.time;
                m_hist.emplace_back(s.time, m_pose);
                m_qhist.emplace_back(s.time, m_q_free);
            }
            while (m_hist.size() > 500) m_hist.pop_front();
            while (m_qhist.size() > 500) m_qhist.pop_front();
        }
        m_last_imu_time = s.time;
        m_last_w = s.gyro - m_gyro_bias;
        return;
    }

    // ---- 静止陀螺零偏自吸收 (2026-11-25) ----
    // 万集 722 内置 IMU 的 z 零偏会漂 (实测静止机器 gz 匀速 ~0.03rad/s, 还有 -8/-87 的
    // 尖峰): 航向匀速漂 -> 匹配解与预测差 >创新量门 -> 全部拒收 -> onMatch 不来 ->
    // 零偏估计(在 onMatch 里)永不更新 -> 死锁到人工重播种, 有界恢复也救不回
    // (从转飞的猜测出发 GICP 到不了 min_coverage, 冻结逃逸的 fitness 前置条件也不满足)。
    // 轮速是最硬的静止证据: 里程计速度≈0 且长时间无采纳匹配时, 真实 yaw 角速度必然≈0,
    // 把 z 零偏向测量值拉使 (gz-bg)->0, 匹配即可重新过门, 零偏估计闭环恢复。
    // 只拉 z 轴 (yaw); 运动中或刚有采纳匹配时完全不干预。
    {
        const bool wheels_still = wheelsStill(s.time);
        // 原地匀速旋转时线速度也为 0：必须同时确认 yaw 角速度残差接近零，
        // 不能把真实旋转当作静止零偏吸收。
        const V3D up_now = m_cfg.up_body_valid ? m_cfg.up_body : m_up_body;
        const double yaw_resid = imuYawRate(s.gyro - m_gyro_bias, up_now);
        const double match_age =
            (m_last_match_time >= 0.0) ? (s.time - m_last_match_time) : 1e9;
        if (wheels_still && std::fabs(yaw_resid) < 0.08 && match_age > 2.0 && m_calibrated) {
            m_still_s += dt;
        } else {
            m_still_s = 0.0;
        }
        if (m_still_s > 1.0) {
            const double k = std::min(1.0, 2.0 * dt);   // 时间常数 ~0.5s
            const double resid = s.gyro.z() - m_gyro_bias.z();
            if (std::fabs(resid) > 0.01) {
                m_gyro_bias.z() += k * resid;
                static double s_last_log = 0.0;
                if (s.time - s_last_log > 2.0) {
                    s_last_log = s.time;
                    std::cout << "[StillBg] 静止零偏吸收: gz=" << s.gyro.z()
                              << " bg_z=" << m_gyro_bias.z()
                              << " (|v|=" << m_v.head<2>().norm()
                              << " m/s, 无采纳匹配 " << match_age << "s)" << std::endl;
                }
            }
        }
    }

    // ---- 姿态: 陀螺积分(去零偏) ----
    const V3D w_s = s.gyro - m_gyro_bias;   // 传感器系角速度
    const M3D before = m_pose.rot;
    const V3D angle_inc = w_s * dt;
    const double an = angle_inc.norm();
    if (an > 1e-12)
        m_pose.rot = m_pose.rot * Eigen::AngleAxisd(an, angle_inc / an).toRotationMatrix();

    // ---- 自由陀螺积分: deskew 帧内相对旋转 (与锚定无关, 见头文件注释) ----
    if (an > 1e-12)
        m_q_free = m_q_free * Eigen::Quaterniond(Eigen::AngleAxisd(an, angle_inc / an));
    else
        m_q_free = m_q_free * Eigen::Quaterniond(1.0, angle_inc.x() * 0.5, angle_inc.y() * 0.5,
                                                 angle_inc.z() * 0.5);
    m_q_free.normalize();
    m_qhist.emplace_back(s.time, m_q_free);
    while (m_qhist.size() > 500) m_qhist.pop_front();

    // ---- 位置: ṗ_lidar = R·(R_blᵀ·v_base + ω_s×ρ) ----
    // v 是体系(base)速度, 需先转到传感器系; ω_s×ρ 是绕 base 自转时雷达绕 base
    // 划弧的轨道项 (slam_types.h: leverArmSensorFrame). 缺它时原地转 180° 位置
    // 误差 2|ρ_xy|≈0.83m 且方向随转向旋转 —— 2026-11-23 "一转弯就丢"根因.
    m_last_w = w_s;
    const V3D v_sensor = m_cfg.lever_valid
                             ? m_cfg.r_base_lidar.transpose() * V3D(m_v.x(), m_v.y(), 0.0)
                             : V3D(m_v.x(), m_v.y(), 0.0);

    // ---- 协方差扩散 (速度随机游走) ----
    m_P += Eigen::Matrix2d::Identity() * (m_cfg.ekf_q_v * dt);

    // ---- 重力姿态校正 (roll/pitch, 不改 yaw; 与 ImuMotionPrior 同款) ----
    if (m_cfg.use_gravity && m_calibrated) {
        const V3D a = s.acc - m_acc_bias;
        const double anorm = a.norm();
        if (anorm > 1e-3 && std::fabs(anorm - m_cfg.gravity) < m_cfg.static_accel_std) {
            const V3D body_up = a / anorm;
            const V3D up_world = m_pose.rot * body_up;
            if (up_world.z() > 0.1) {
                Eigen::Quaterniond qa;
                qa.setFromTwoVectors(up_world, V3D::UnitZ());
                const Eigen::Quaterniond q_cur(m_pose.rot);
                const Eigen::Quaterniond q_des(qa.toRotationMatrix() * m_pose.rot);
                m_pose.rot = q_cur.slerp(m_cfg.gravity_gain, q_des).normalized().toRotationMatrix();
            }
        }
    }

    m_pose.trans += bodyStep(before, m_pose.rot, v_sensor, dt, m_cfg.lever_valid, m_cfg.lever_arm);
    m_pose.vel = m_pose.rot * v_sensor;
    m_pose.time = s.time;

    // 车体水平加速度 EMA: 打滑判据的独立参照 (与轮速推出的加速度比较).
    {
        const V3D a = s.acc - m_acc_bias;
        const V3D up = m_cfg.up_body_valid ? m_cfg.up_body : m_up_body;
        const V3D a_h = a - a.dot(up) * up;
        m_imu_acc_h = 0.9 * m_imu_acc_h + 0.1 * a_h.norm();
    }

    m_last_imu_time = s.time;
    // 机体系偏航角速度: 必须投影到重力轴 —— 本车 IMU 俯装 ~38°, gyro.z 只有真实转速的 ~81%.
    const V3D up_axis = m_cfg.up_body_valid ? m_cfg.up_body : m_up_body;
    m_gyro_yaw_rate = imuYawRate(w_s, up_axis);
    // 姿态历史 (~2s @200Hz): 供 predict(t) 对"过去时刻"插值
    m_hist.emplace_back(s.time, m_pose);
    while (m_hist.size() > 500) m_hist.pop_front();
}

void EkfMotionPrior::onOdom(const PoseStamped& odom) {
    onWheel(odom, {});
}

void EkfMotionPrior::onWheel(const PoseStamped& odom, const WheelAid& aid) {
    if (!std::isfinite(odom.time) || !odom.trans.allFinite() || !odom.rot.allFinite()) return;
    if (m_have_odom && odom.time <= m_odom_time + 1e-3) return;
    const bool fresh_imu = m_first_imu && std::abs(odom.time - m_last_imu_time) <= .08;
    if (!m_cfg.use_odom) return;   // 开关: 关闭时速度只来自激光位移(纯 IMU+EKF 退化为智能常速)

    m_wheel_rate_valid = false;
    if (m_have_odom && odom.time > m_odom_time) {
        const double dt = odom.time - m_odom_time;
        if (dt > 1e-3) {
            // 前置物理门 (硬阈值, 卡方之外的保底):
            //   平移速度超物理上限 = 打滑/毛刺样本, 整包丢弃
            V3D dp_odom = odom.trans - m_odom.trans;
            if (m_cfg.lever_valid) dp_odom -= (odom.rot - m_odom.rot) * m_cfg.lever_arm;
            const double speed = dp_odom.head<2>().norm() / dt;
            if (m_cfg.max_odom_speed > 0 && speed > m_cfg.max_odom_speed) {
                ++m_odom_rejected;
                ++m_odom_rejected_speed;
                m_z_hist.clear();
                m_odom_vel.reset();
                m_odom = odom;
                m_odom_time = odom.time;
                return;
            }
            // 前置偏航一致性门: 直行打滑时 yaw 两边都 ~0 挡不住平移, 但转弯打滑
            // (odom 转、机身不转) 能挡住 —— 便宜的先验信息, 不浪费
            const M3D dR = odom.rot * m_odom.rot.transpose();
            m_odom_yaw_rate = std::atan2(dR(1, 0), dR(0, 0)) / dt;
            m_wheel_rate_valid = dt <= 0.2;
            if (!aid.enabled && fresh_imu && m_cfg.slip_yaw_thresh > 0 &&
                std::fabs(m_odom_yaw_rate - m_gyro_yaw_rate) > m_cfg.slip_yaw_thresh) {
                ++m_odom_rejected;
                ++m_odom_rejected_yaw;
                m_z_hist.clear();
                m_odom_vel.reset();
                m_odom = odom;
                m_odom_time = odom.time;
                return;
            }
            // EKF 更新: 体系速度观测.
            // ★ 2026-10-31: 体系速度必须用 odom 自己的朝向转, 与地图无关 (重定位不污染).
            // ★ 2026-11-23 修正: ROS 层送来的 odom 是 **IMU/雷达体**在 odom 系的位姿
            //   (composeRight(p, T_base<-imu)). 按雷达体朝向转回的是**雷达体系**速度;
            //   而传播 (R_blᵀ·v + ω×ρ) 与匹配位移观测都把 m_v 当 **base 系**速度 ——
            //   安装偏航 89.9° 下直行被观测成沿雷达 -y, 再被 R_blᵀ 转一次, 预测速度
            //   指向车尾偏左 (实车: 发布位姿落后匹配且方向偏 15~20°; 转弯每帧位置差
            //   0.414·Δθ). 有安装外参时换算到 base: 减掉雷达绕 base 的轨道位移,
            //   再用 base 在 odom 系的朝向转回体系. 这样也不再把轨道运动重复计入.
            // ---- 速度观测: 窗口差分 (2026-12-03, 见 odom_vel_window.h) ----
            // 这台车的 odom 位姿"一帧不动、下一帧走双倍": 单帧差分的 z 在 0 / 2v 之间交替,
            // 被打滑判据和卡方门控挡掉 (实机 50% 拒收, 速度状态停在 0)。只在"位置更新
            // 时刻"之间差分, 观测回到真实速度。窗口不够长时本样本不产生观测。
            // 坐标换算与原来一致: 有安装外参时先减掉雷达绕 base 的轨道位移, 取 base 原点
            // 在 odom 系的位置, 再用 base 在 odom 系的朝向转回体系 (窗口起点时刻的朝向)。
            Eigen::Vector2d z = Eigen::Vector2d::Zero();
            double z_span = 0.0;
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
                have_z = m_odom_vel.push(odom.time, p_b, psi, z, z_span);
            }
            if (have_z) {
            // 诊断: 观测与滤波速度的夹角 (正常行驶应≈0°; 稳定在 ±90° 说明两源不一致)
            {
                const double nz = z.norm(), nv = m_v.norm();
                if (nz > 0.02 && nv > 0.02) {
                    const double c = std::max(-1.0, std::min(1.0, z.dot(m_v) / (nz * nv)));
                    m_odom_z_vs_v_deg = std::acos(c) * 180.0 / M_PI;
                }
            }
            {
                // 打滑判据: 轮速推出来的加速度远大于车体实际加速度 => 打滑/抱死/编码器跳变.
                // 用 IMU 水平加速度做独立参照 (m_imu_acc_h, onImu 里更新).
                double a_win = 0.0;
                m_z_hist.emplace_back(odom.time, z);
                while (!m_z_hist.empty() && odom.time - m_z_hist.front().first > 0.45) {
                    m_z_hist.pop_front();
                }
                if (!m_z_hist.empty() && odom.time - m_z_hist.front().first >= 0.25) {
                    // 0.25~0.45s 滑窗内的平均加速度: 单帧差分会被轮速量化噪声放大
                    a_win = (z - m_z_hist.front().second).norm() /
                            (odom.time - m_z_hist.front().first);
                }
                const bool slip = fresh_imu && (a_win > 4.0 && m_imu_acc_h < 1.0);
                if (slip) {
                    ++m_odom_rejected;
                    ++m_odom_rejected_slip;
                } else if (velocityUpdate(z, m_cfg.ekf_r_odom * m_cfg.ekf_r_odom,
                                          /*use_gate=*/true, aid.weight)) {   // 2026-11-30: 曾写死 false, 导致 ekf_chi2 配置被忽略
                // (test_ekf_prior.ChiSquareGateRejectsAbruptJump 因此一直红)。
                // 配置 ekf_chi2=0 即可关闭, 不再由代码硬编码。
                    ++m_odom_accepted;
                } else {
                    ++m_odom_rejected;
                    ++m_odom_rejected_chi2;
                }
            }
            if (++m_odom_probe % 100 == 0) {
                std::cout << "[odom] acc=" << m_odom_accepted
                          << " rej(speed/yaw/slip/chi2)=" << m_odom_rejected_speed << "/"
                          << m_odom_rejected_yaw << "/" << m_odom_rejected_slip << "/"
                          << m_odom_rejected_chi2
                          << " z-v=" << m_odom_z_vs_v_deg << "deg"
                          << " v=(" << m_v.x() << "," << m_v.y() << ")"
                          << " z=(" << z.x() << "," << z.y() << ")"
                          << " map-odom=" << m_odom_offset_yaw_deg << "deg"
                          << std::endl;
            }
            }   // have_z
        }
    }
    if (aid.vo_time >= 0 && aid.vo_time >= m_last_vo + .39) {
        // Independent windows only. No cross-axis velocity constraint from VO.
        const double k = m_P(0,0) / (m_P(0,0) + .04);
        m_v.x() += k * (aid.vo_speed - m_v.x());
        m_P(0,0) = std::max(.02, (1-k)*m_P(0,0));
        m_last_vo = aid.vo_time;
    }
    m_odom = odom;
    m_odom_time = odom.time;
    m_have_odom = true;
}

bool EkfMotionPrior::velocityUpdate(const Eigen::Vector2d& z, double r_var, bool use_gate, double longitudinal_weight) {
    // H = I; S = P + R; 卡方门控 (2 自由度, 95% = 5.99)
    Eigen::Matrix2d S = m_P + Eigen::Matrix2d::Identity() * r_var;
    S(0,0) += r_var * (1.0 / std::max(1e-6, longitudinal_weight * longitudinal_weight) - 1);
    const Eigen::Vector2d nu = z - m_v;
    const double chi2 = nu.transpose() * S.ldlt().solve(nu);
    if (use_gate && m_cfg.ekf_chi2 > 0 && chi2 > m_cfg.ekf_chi2) {
        return false;   // 新息与协差不一致: 打滑/外力, 拒绝该观测 (计数由调用方区分来源)
    }
    const Eigen::Matrix2d K = m_P * S.inverse();
    m_v += K * nu;
    m_P = (Eigen::Matrix2d::Identity() - K) * m_P;
    // A: 协方差下限 —— 防止对"静止"过度自信, 否则真实起步会被门限当成异常永远进不来.
    const double kFloor = 0.02;   // (m/s)^2
    for (int i = 0; i < 2; ++i) {
        if (m_P(i, i) < kFloor) m_P(i, i) = kFloor;
    }
    return true;
}

bool EkfMotionPrior::gyroDelta(double t0, double t1, Eigen::Quaterniond& dq) {
    if (m_qhist.size() < 2 || t1 <= t0) return false;
    if (t0 < m_qhist.front().first || t1 > m_qhist.back().first) return false;
    auto interp = [&](double t, Eigen::Quaterniond& q) -> bool {
        size_t lo = 0, hi = m_qhist.size() - 1;
        while (hi - lo > 1) {
            const size_t mid = (lo + hi) / 2;
            if (m_qhist[mid].first <= t) lo = mid; else hi = mid;
        }
        const auto& a = m_qhist[lo];
        const auto& b = m_qhist[hi];
        const double d = b.first - a.first;
        const double u = (d > 1e-9) ? std::max(0.0, std::min(1.0, (t - a.first) / d)) : 0.0;
        q = a.second.slerp(u, b.second);
        return true;
    };
    Eigen::Quaterniond qa, qb;
    if (!interp(t0, qa) || !interp(t1, qb)) return false;
    dq = (qa.conjugate() * qb).normalized();
    return std::isfinite(dq.w()) && std::isfinite(dq.x()) && std::isfinite(dq.y()) &&
           std::isfinite(dq.z());
}

PoseStamped EkfMotionPrior::predict(double t) {
    // **过去时刻: 用历史插值** (雷达帧 end_time 比最新 IMU 早 0.1~0.2s).
    // 只做向前外推会把"未来姿态"当成帧末姿态: 转弯 45°/s 时超前 0.2s*45=9°,
    // 10m 处错 1.5m -> 匹配度 0.95 -> 0.4 (2026-11-23 根因).
    PoseStamped p;
    if (histAt(t, p)) return p;
    if (!m_hist.empty() && t <= m_hist.front().first) return m_hist.front().second;

    // 未来时刻: 从最新积分位姿外推 (两次 IMU 之间/之后; 接口契约是"t 时刻位姿";
    // 2026-10-17 单测抓到旧实现只返回最后积分位姿, 不外推)
    p = m_pose;
    const double dt = t - m_last_imu_time;
    // 前向外推同样要带杆臂轨道项 (与 onImu 一致), 否则转弯中外推位置脱离圆弧.
    const V3D v_sensor = m_cfg.lever_valid
                             ? m_cfg.r_base_lidar.transpose() * V3D(m_v.x(), m_v.y(), 0.0)
                             : V3D(m_v.x(), m_v.y(), 0.0);
    const double dt_ext = std::min(dt, 0.2);
    if (dt_ext > 0.0) {
        // 姿态也必须外推 (2026-11-23): 帧末比最新 IMU 晚几 ms~几十 ms 是常态,
        // 姿态原样返回 = 每帧固定落后 ω·dt (45°/s × 20ms ≈ 1°), 白白抬高 GICP 初值误差.
        // 外推有界 0.2s 且连续（与融合层同一约定）。
        const V3D dw = m_last_w * dt_ext;
        const double an = dw.norm();
        if (an > 1e-12)
            p.rot = m_pose.rot * Eigen::AngleAxisd(an, dw / an).toRotationMatrix();
        p.trans += bodyStep(m_pose.rot, p.rot, v_sensor, dt_ext, m_cfg.lever_valid, m_cfg.lever_arm);
    }
    p.time = t;
    p.vel = p.rot * v_sensor;
    return p;
}

bool EkfMotionPrior::histAt(double t, PoseStamped& out) const {
    if (m_hist.size() < 2) return false;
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

void EkfMotionPrior::reanchorHistory(const PoseStamped& pose) {
    // **延迟锚定必须补回 (t_a, now] 的相对运动** (2026-11-23 "一转弯就丢" 根因).
    // IMU 从回调线程实时积分; 一帧处理完 (0.1~0.4s) 再 onMatch 时, 最新 IMU 时刻
    // now 已晚于帧末 t_a. 旧实现直接 m_pose = pose, 等于丢掉这段陀螺积分 ->
    // 下一步预测缺 ω·(now - t_a): 回放逐帧对账 guess 每步只转 +2~4° 而真值
    // -9~-11° (35°/s × 0.3s ≈ 10°/帧), 滞后累积到 GICP 吞不下 -> 拒帧 ->
    // 之后恒差 18° 永久丢失. 处理越慢/转得越快越严重 —— 与现象完全一致.
    // 相对运动与锚点无关, 所以直接把旧链上 (t_a, now] 的相对位姿接到新锚点.
    if (m_hist.size() < 2 || pose.time >= m_hist.back().first) {
        // 观测晚于最新 IMU：不要直接把状态时钟推到未来（后续 IMU 会从旧时间再积分
        // 一遍）。用当前外推预测求修正量，并把修正施加在当前传播时刻。
        if (m_last_imu_time > 0.0 && pose.time > m_last_imu_time + 1e-6) {
            const PoseStamped pred = predict(pose.time);
            const M3D dR = pose.rot * pred.rot.transpose();   // 世界系旋转修正
            // 保留 IMU 到观测时刻的相对运动，旋转修正也要作用于外推段位移。
            const auto correct = [&](PoseStamped& p) {
                p.trans = (pose.trans + dR * (p.trans - pred.trans)).eval();
                p.rot = (dR * p.rot).eval();
            };
            correct(m_pose);
            if (!m_hist.empty()) correct(m_hist.back().second);
        } else {
            m_pose = pose;
            if (!m_hist.empty() && std::abs(m_hist.back().first - pose.time) <= 1e-6)
                m_hist.back().second = pose;
            else if (m_hist.empty() || pose.time > m_hist.back().first)
                m_hist.emplace_back(pose.time, pose);
            while (m_hist.size() > 500) m_hist.pop_front();
        }
        return;
    }
    PoseStamped ref;
    if (!histAt(pose.time, ref)) {
        m_pose = pose;
        return;
    }
    for (auto& e : m_hist) {
        if (e.first <= pose.time + 1e-6) continue;
        const M3D dR = ref.rot.transpose() * e.second.rot;                  // 旧链相对旋转
        const V3D dp = ref.rot.transpose() * (e.second.trans - ref.trans);  // 旧链相对位移
        e.second.rot = pose.rot * dR;
        e.second.trans = pose.trans + pose.rot * dp;
    }
    // t_a 之前的旧链条目与新链在 t_a 处不连续: 丢弃, 过去时刻一律夹到新锚点
    while (!m_hist.empty() && m_hist.front().first < pose.time - 1e-6) m_hist.pop_front();
    // 在锚点精确时刻插入/覆盖修正后的样本，避免重锚后 histAt 在旧条目与后续条目
    // 之间插值出不连续（旧条目仍在 t_a 附近）。
    if (!m_hist.empty() && std::fabs(m_hist.front().first - pose.time) <= 1e-6) {
        m_hist.front().second = pose;
        m_hist.front().second.time = pose.time;
    } else {
        PoseStamped h = pose;
        h.time = pose.time;
        m_hist.emplace_front(pose.time, h);
    }
    m_pose = m_hist.back().second;   // now 时刻 = 新锚点 + 已积入的相对运动
}

void EkfMotionPrior::onMatch(const PoseStamped& pose) {
    updateFromPose(pose, /*learn_bias=*/true);
}

void EkfMotionPrior::onWeakMatch(const PoseStamped& pose) {
    m_skip_velocity = true;
    updateFromPose(pose, true);
    m_last_match_time = -1;  // Don't train across a weak -> strong transition.
}

void EkfMotionPrior::onAnchor(const PoseStamped& pose) {
    m_skip_velocity = true;
    updateFromPose(pose, /*learn_bias=*/false);
    m_last_match_time = -1;
}

void EkfMotionPrior::updateFromPose(const PoseStamped& pose, bool learn_bias) {
    // 速度弱观测: 激光位移/间隔 -> 体系速度 (大测量噪声, 慢学习)
    if (m_last_match_time >= 0.0 && pose.time > m_last_match_time) {
        const double dt = pose.time - m_last_match_time;
        if (dt > 1e-3) {
            // 位移换算到 base 原点 (去杆臂): 雷达位移含绕 base 的轨道运动,
            // 转弯时高达 |ρ_xy|·ω ≈ 0.4m/s, 直接当体系速度会把位置往切向推歪.
            V3D dp_w = pose.trans - m_last_match_trans;
            if (m_cfg.lever_valid)
                dp_w -= pose.rot * m_cfg.lever_arm - m_last_match_rot * m_cfg.lever_arm;
            // 体系速度是 base 系的, 旋转也要用 base 的 yaw (雷达 yaw 差安装角).
            const M3D R_mb = m_cfg.lever_valid ? m_pose.rot * m_cfg.r_base_lidar.transpose()
                                               : m_pose.rot;
            const Eigen::Vector2d z =
                yawRot(std::atan2(R_mb(1, 0), R_mb(0, 0))).transpose() *
                dp_w.head<2>() / dt;
            if (!m_skip_velocity) velocityUpdate(z, m_cfg.ekf_r_match * m_cfg.ekf_r_match);

            // 陀螺零偏在线微调 (航向新息; 与 ImuMotionPrior 同款, 该部分实机验证过)
            // ★2026-11-25 修订: 只在"连续匹配流"里学习。长 coast/重定位后的第一帧,
            // dt 是整个丢失时长, dtb 被 clamp 到 0.5 -> 匹配相对先验的 yaw 修正量 δ
            // (种子重锚的单次位姿跳变) 被当成零偏注入 bg_z = δ/4: δ=8° -> 2°/s 的
            // 恒定幻影自旋 ("重定位明明对上了, 位姿原地旋转然后丢, 一段时间自愈"的
            // 根因; 实测自旋窗口内 raw gz 全程 ~0.000x, 传感器根本没转)。
            // 位姿单次跳变不是零偏 (零偏是持续的角速度误差) —— 跳过本次学习,
            // 等连续匹配流 (dt<0.15s) 恢复后再吸收, 那时的小新息才是零偏的真观测。
            // 绝对锚 (learn_bias=false) 不学: 2D 锚的航向分辨率只有 2~3deg 且是慢漂移,
            // 会被当成零偏学进去 (见 IMotionPrior::onAnchor)。
            if (learn_bias && dt < 0.15) {
                const double dtb = std::min(dt, 0.15);
                // 新息必须同时刻: 旧实现拿先验"现在"的姿态与 t_a 的匹配姿态比, 两者差
                // ω·(now - t_a) (回放 ~10°), 会被错记成零偏把真实转速吃掉.
                PoseStamped prior_at;
                const M3D R_prior = histAt(pose.time, prior_at) ? prior_at.rot : m_pose.rot;
                const M3D dR = R_prior.transpose() * pose.rot;
                Eigen::Quaterniond qe(dR);
                if (qe.w() < 0.0) qe.coeffs() *= -1.0;
                // ★只学习重力轴分量 (2026-11-26 根因: 静止自转 / 发布航向恒差 11°).
                // 平面锁定设计里 (planarizePose), 匹配与输出的 roll/pitch 是常数
                // (标称安装角), 不携带任何陀螺信息; 而先验内部姿态是重力对平的。
                // 两者只要差一个恒定倾角 δ (地面坡度 / 标称安装角误差, 实机 ~1°),
                // 旧实现就把 δ 当零偏沿水平轴积分: 零偏误差一直长到重力校正顶住
                // 才停 (|ê|≈10δ)。实机 bz 0 -> 0.103 rad/s 的一阶响应时间常数
                // 31.6s, 与本回路推算的 1/(0.5·(1-e⁻¹)/10) 逐点吻合。该误差的 z
                // 分量再经融合层泄漏成 yaw 幻影。倾角不是零偏的观测 —— 只取新息
                // 在重力轴上的投影 (yaw 分量的学习率与旧实现完全一致)。
                // ★学习方向固定为安装外参给出的重力轴 (2026-12-17 根因)。上面的 R_priorᵀẑ 会跟着
                // 锚点 (融合输出) 的倾斜走: 锚点每被带斜一次, up_sensor 就偏出重力面一分, 零偏被
                // 学到垂直重力轴的方向上 —— 那个分量对航向不可观 (重力校正把它吸收成姿态偏置,
                // 航向环纠正不了), 却经杆臂轨道项变成虚假平移速度 (14004361 停桩 7.5h:
                // 0.124 rad/s -> 预测位姿 0.09 m/s 漂出 8m)。安装重力轴是传感器系常量, 锚点怎么斜
                // 都带不偏。倾角新息 (标称安装角误差/坡度) 是把真实重力轴转到安装重力轴的那次
                // 旋转, 其转轴同时垂直于两者, 所以照样一点不漏进 yaw 分量 (2026-11-26 的结论
                // 不变)。没有安装外参时保持原样。
                V3D up_sensor = m_cfg.up_body_valid ? m_cfg.up_body
                                                    : (R_prior.transpose() * V3D::UnitZ());
                if (up_sensor.norm() < 1e-9) up_sensor = R_prior.transpose() * V3D::UnitZ();
                up_sensor.normalize();
                const double yaw_err = qe.w() * qe.vec().dot(up_sensor);
                m_gyro_bias -= dtb * m_cfg.gyro_bias_gain * (yaw_err * up_sensor);
                m_gyro_bias = m_gyro_bias.cwiseMax(-m_cfg.gyro_bias_max)
                                  .cwiseMin(m_cfg.gyro_bias_max);
            }
        }
    }
    // 锚定绝对位姿 (先验只管帧间预测, 绝对位姿归匹配层).
    // 延迟锚定: 补回 (t_a, now] 的相对运动, 见 reanchorHistory.
    m_skip_velocity = false;
    reanchorHistory(pose);
    m_pose.vel = m_pose.rot * (m_cfg.lever_valid
                                   ? m_cfg.r_base_lidar.transpose() * V3D(m_v.x(), m_v.y(), 0.0)
                                   : V3D(m_v.x(), m_v.y(), 0.0));
    m_last_match_time = pose.time;
    m_last_match_trans = pose.trans;
    m_last_match_rot = pose.rot;
    // 诊断用: map 与 odom 的朝向差 (本机应≈-90°)。只打印, 不参与计算 ——
    // odom 的体系速度用的是 odom 自己的 yaw, 与这个差值无关。
    if (m_cfg.use_odom && m_have_odom) {
        const double map_yaw = std::atan2(m_pose.rot(1, 0), m_pose.rot(0, 0));
        const double odom_yaw = std::atan2(m_odom.rot(1, 0), m_odom.rot(0, 0));
        double d = (map_yaw - odom_yaw) * 180.0 / M_PI;
        while (d > 180.0) d -= 360.0;
        while (d < -180.0) d += 360.0;
        m_odom_offset_yaw_deg = d;
    }
}

}   // namespace rosiwit_slam
