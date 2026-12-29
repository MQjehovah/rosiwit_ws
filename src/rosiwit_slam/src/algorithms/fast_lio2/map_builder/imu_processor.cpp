#include "slam_core/imu_timing.h"
#include "imu_processor.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace {
// 同步器保留 >= 帧末的第一个样本给下一包。这里保留区间左端，下一帧可接着积分。
const IMUData& lastSampleAtOrBefore(const Vec<IMUData>& samples, double end) {
    auto it = samples.rbegin();
    while (it + 1 != samples.rend() && it->time > end) ++it;
    return *it;
}
}

IMUProcessor::IMUProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_Q.setIdentity();
    m_Q.block<3, 3>(0, 0) = M3D::Identity() * m_config.ng;
    m_Q.block<3, 3>(3, 3) = M3D::Identity() * m_config.na;
    m_Q.block<3, 3>(6, 6) = M3D::Identity() * m_config.nbg;
    m_Q.block<3, 3>(9, 9) = M3D::Identity() * m_config.nba;
    m_last_acc.setZero();
    m_last_gyro.setZero();
    m_imu_cache.clear();
    m_poses_cache.clear();
}

bool IMUProcessor::initialize(SyncPackage &package)
{
    m_imu_cache.insert(m_imu_cache.end(), package.imus.begin(), package.imus.end());
    if (m_imu_cache.size() < static_cast<size_t>(m_config.imu_calib_samples))
        return false;

    // 鲁棒重力对齐: 录包 IMU 存在空洞/微动, 只用近似静止(角速度小)的样本
    // 估计重力方向和陀螺零偏, 避免空洞期间的运动加速度污染初始化。
    V3D acc_sum = V3D::Zero();
    V3D gyro_sum = V3D::Zero();
    int n_static = 0;
    const bool use_static = m_config.imu_static_init;
    for (const auto &imu : m_imu_cache)
    {
        if (!use_static || imu.gyro.norm() < 0.15)   // 官方: 用全部样本
        {
            acc_sum += imu.acc;
            gyro_sum += imu.gyro;
            n_static++;
        }
    }
    if (n_static < 3)
    {
        // 静态样本不足(全程在动), 退化为全样本均值
        for (const auto &imu : m_imu_cache)
        {
            acc_sum += imu.acc;
            gyro_sum += imu.gyro;
            n_static++;
        }
    }
    V3D acc_mean = acc_sum / n_static;
    V3D gyro_mean = gyro_sum / n_static;
    // 初始化诊断: ba 长期饱和 (实测 0.7~1.7 m/s^2) 的第一嫌疑是重力方向被运动样本污染.
    // 打印静止样本数、是否退化成全样本、重力方向相对雷达 -z 的夹角、陀螺零偏.
    {
        const bool fallback = (n_static < 3);
        const V3D g_dir = (-acc_mean).normalized();
        const double tilt_deg = std::acos(std::max(-1.0, std::min(1.0, -g_dir.z()))) * 180.0 / M_PI;
        const double yaw_deg = std::atan2(g_dir.y(), g_dir.x()) * 180.0 / M_PI;
        std::printf("[FLIO2] init diag: static=%d/%zu fallback=%d |a|=%.3f "
                    "g_tilt=%.2fdeg g_yaw=%.1fdeg gyro_bias=(%.4f,%.4f,%.4f)\n",
                    fallback ? 0 : n_static, m_imu_cache.size(), fallback ? 1 : 0,
                    acc_mean.norm(), tilt_deg, yaw_deg,
                    gyro_mean.x(), gyro_mean.y(), gyro_mean.z());
    }

    // 加速度动态尺度归一化 (legacy imu_processing.cpp:209):
    // 把均值幅值标到标准重力, 补偿加速度计尺度误差 (实测本车 |a|≈9.88 -> ×0.993)。
    // 无此补偿时退化帧(纯 IMU 积分)按帧累积漂移。
    // ⚠ 量纲守卫: 只对 |a_mean| 落在 [5,15] m/s² 的传感器生效。若换用 g 单位 IMU
    //    (Livox 内置, |a|≈1.0, 应由 config acc_scale=9.81 换算), 这里若照算会再放大
    //    9.81 倍(叠乘成 96 倍)直接发散 —— 宁可跳过归一化也不能错放大。
    {
        const double an = acc_mean.norm();
        // [修复] 归一化只在"初始化窗口足够静止"时可信: acc_mean 由低角速度子集求得,
        // 边走边起跑时子集仍含线加速度. 实测分段起点 static=10/103 时 |a|=8.09 ->
        // 尺度被放大 1.21 倍, 整段从第 1 秒开始掉 z (分段 990-1253 就是这样崩的).
        // 静止样本不过半时不做归一化, 直接信任配置里的 acc_scale(g 单位 IMU 已在此换算).
        const bool init_static_enough =
            (n_static * 2 >= static_cast<int>(m_imu_cache.size()));
        if (m_config.acc_scale_normalize && init_static_enough && an > 5.0 && an < 15.0)
        {
            m_acc_scale = 9.81 / an;
            std::printf("[FLIO2] acc scale normalized: |a_mean|=%.4f -> x%.5f\n",
                        an, m_acc_scale);
        }
        else
        {
            m_acc_scale = 1.0;
            std::printf("[FLIO2] skip acc normalization: static=%d/%zu |a_mean|=%.3f "
                        "(init not static enough, trust config acc_scale)\n",
                        n_static, m_imu_cache.size(), an);
        }
    }

    // 自由落体/传感器异常时加速度接近 0. 若继续做重力对齐, normalized()
    // 会对零向量做除法并触发 SIGFPE. 丢弃本批样本, 等机器人落地后重新初始化.
    const double acc_norm = acc_mean.norm();
    if (!std::isfinite(acc_norm) || acc_norm < 1.0) {
        m_imu_cache.clear();
        return false;
    }

    m_kf->x().r_il = m_config.r_il;
    m_kf->x().t_il = m_config.t_il;
    m_kf->x().bg = gyro_mean;
    // 世界 z 原点对齐地面 (约定地面在 z=0、footprint 坐标系): IMU body 初始 z = planar.z + planar.sensor_height,
    // 所有模式都一样 (取代旧键 init_z)。没有高度信息时两项都是 0, 从 z=0 起算。
    m_kf->x().t_wi.z() = planarBodyZ(m_config);
    if (m_config.gravity_align)
    {
        m_kf->x().r_wi = (Eigen::Quaterniond::FromTwoVectors((-acc_mean).normalized(), V3D(0.0, 0.0, -1.0)).matrix());
        m_kf->x().initGravityDir(V3D(0, 0, -1.0));
    }
    else
        m_kf->x().initGravityDir(-acc_mean);
    m_kf->P().setIdentity();
    m_kf->P().block<3, 3>(6, 6) = M3D::Identity() * 0.00001;
    m_kf->P().block<3, 3>(9, 9) = M3D::Identity() * 0.00001;
    if (m_config.esti_il)
    {
        // esti_il=true: 给 IMU-雷达外参一个**足够松**的先验, 否则 EKF 根本动不了它。
        // 背景: 这台车旧实现的 conf 里雷达装车 yaw=90°、IMU 装车 yaw=60°, 暗示两者之间
        // 可能有约 30° 的偏航差; 而实测现象正是"旋转时叠图"(平移时不显现)。
        // std=20° 让它有空间收敛到 30° 量级的偏差, 又不至于乱跑。
        m_kf->P().block<3, 3>(15, 15) = M3D::Identity() * 0.12;   // (0.35 rad)^2
        m_kf->P().block<3, 3>(18, 18) = M3D::Identity() * 0.04;   // 平移 0.2 m
    }
    else
    {
        m_kf->P().block<3, 3>(15, 15) = M3D::Identity() * 0.0001;
        m_kf->P().block<3, 3>(18, 18) = M3D::Identity() * 0.0001;
    }
    // IMU 有空洞, 初始化姿态存在不确定性, 放大初始姿态协方差让 lidar 校正
    m_kf->P().block<3, 3>(0, 0) = M3D::Identity() * m_config.init_rot_cov;

    m_last_imu = lastSampleAtOrBefore(m_imu_cache, package.cloud_end_time);
    m_last_propagate_end_time = package.cloud_end_time;
    return true;
}

void IMUProcessor::undistort(SyncPackage &package)
{

    m_imu_cache.clear();
    m_imu_cache.push_back(m_last_imu);
    m_imu_cache.insert(m_imu_cache.end(), package.imus.begin(), package.imus.end());

    // const double imu_time_begin = m_imu_cache.front().time;
    const double imu_time_end = m_imu_cache.back().time;

    const double cloud_time_begin = package.cloud_start_time;
    const double propagate_time_end = package.cloud_end_time;

    // 丢帧时上一包的前瞻样本可能已过期。找出最后一个缺口，
    // 从恢复后的真实样本继续传播，不跨越缺口积分。
    for (size_t i = 1; i < m_imu_cache.size(); ++i) {
        const double t = m_imu_cache[i].time;
        const double gap = t - m_imu_cache[i - 1].time;
        if (m_imu_cache[i - 1].time >= propagate_time_end) break;
        if (gap <= rosiwit_slam::kImuGapSeconds || t <= m_last_propagate_end_time) continue;
        m_last_propagate_end_time = std::min(t, propagate_time_end);
        m_last_acc.setZero();
        m_last_gyro.setZero();
        if (m_config.imu_gap_reset && gap > 0.3) {
            m_kf->x().v.setZero();
            m_kf->P().block<3, 3>(0, 0)  = M3D::Identity() * 0.01;
            m_kf->P().block<3, 3>(3, 3)  = M3D::Identity() * 1.0;
            m_kf->P().block<3, 3>(12,12) = M3D::Identity() * 1.0;
        }
    }

    m_poses_cache.clear();
    // [移植] 首项 offset 不能写死 0：
    //   丢帧后本帧点云起点晚于上一帧的传播结束时刻，首项应取
    //   (上一帧结束时刻 - 本帧点云起始时刻)，为负值，这样早于首个 IMU 的
    //   那些点仍能用外推量补偿；只有真正的首帧（无上一帧）才用 0。
    const double first_pose_offset =
        (m_last_propagate_end_time > 1e-6)
            ? (m_last_propagate_end_time - cloud_time_begin)
            : 0.0;
    m_poses_cache.emplace_back(first_pose_offset, m_last_acc, m_last_gyro,
                               m_kf->x().v, m_kf->x().t_wi, m_kf->x().r_wi);

    V3D acc_val, gyro_val;
    double dt = 0.0;
    Input inp;
    inp.acc = m_imu_cache.back().acc * m_acc_scale;   // 与传播循环同一尺度(见 initialize)
    inp.gyro = m_imu_cache.back().gyro;
    // IMU 数据存在周期性的数百毫秒丢帧时, 禁止用陈旧 IMU 长时间积分。
    // 超过 50ms 的间隔直接跳过该段, 由 scan-to-map 更新兜底; 不再"截断后继续积分"。
    const double max_prop_dt = (m_config.imu_max_prop_dt > 0.0) ? m_config.imu_max_prop_dt : 1e9;
    for (auto it_imu = m_imu_cache.begin(); it_imu < (m_imu_cache.end() - 1); it_imu++)
    {
        IMUData &head = *it_imu;
        IMUData &tail = *(it_imu + 1);
        // 前瞻样本只用于插值，滤波器和去畸变轨迹均止于本帧结束时间。
        const double start = std::max(head.time, m_last_propagate_end_time);
        const double end = std::min(tail.time, propagate_time_end);
        const double interval = tail.time - head.time;
        if (end <= start || interval > rosiwit_slam::kImuGapSeconds) continue;
        dt = end - start;
        const double alpha = ((start - head.time) + 0.5 * dt) / interval;
        gyro_val = head.gyro + alpha * (tail.gyro - head.gyro);
        acc_val = (head.acc + alpha * (tail.acc - head.acc)) * m_acc_scale;

        // 传感器级兜底: NaN/冲击尖峰不进入积分。节点层已过滤 20m/s²,
        // 这里再限制到 15m/s²(本车实际远小于此), 防止漏网样本把 v 推飞。
        const double an = acc_val.norm();
        if (!std::isfinite(an) || an > 15.0) {
            if (std::isfinite(an) && an > 1e-6) acc_val *= 15.0 / an;
            else acc_val.setZero();
        }
        const double gn = gyro_val.norm();
        if (!std::isfinite(gn) || gn > 3.0) {
            if (std::isfinite(gn) && gn > 1e-6) gyro_val *= 3.0 / gn;
            else gyro_val.setZero();
        }

        // 大间隔(丢帧): 用最后有效 IMU 补偿, 限制 dt 防止发散 (legacy 行为)。
        if (dt > max_prop_dt) dt = max_prop_dt;

        inp.acc = acc_val;
        inp.gyro = gyro_val;
        m_kf->predict(inp, dt, m_Q);
        m_kf->x().clampPhysical();

        m_last_gyro = gyro_val - m_kf->x().bg;
        m_last_acc = m_kf->x().r_wi * (acc_val - m_kf->x().ba) + m_kf->x().g;
        double offset = end - cloud_time_begin;
        m_poses_cache.emplace_back(offset, m_last_acc, m_last_gyro, m_kf->x().v, m_kf->x().t_wi, m_kf->x().r_wi);
    }

    dt = propagate_time_end - std::max(imu_time_end, m_last_propagate_end_time);
    if (dt > std::min(max_prop_dt, rosiwit_slam::kImuGapSeconds)) dt = 0.0;
    if (dt > 0.0) {
        m_kf->predict(inp, dt, m_Q);
        m_kf->x().clampPhysical();
        m_last_gyro = inp.gyro - m_kf->x().bg;
        m_last_acc = m_kf->x().r_wi * (inp.acc - m_kf->x().ba) + m_kf->x().g;
        m_poses_cache.emplace_back(propagate_time_end - cloud_time_begin,
                                   m_last_acc, m_last_gyro, m_kf->x().v,
                                   m_kf->x().t_wi, m_kf->x().r_wi);
    } else {
        m_kf->x().clampPhysical();
    }
    m_last_imu = lastSampleAtOrBefore(m_imu_cache, propagate_time_end);
    m_last_propagate_end_time = propagate_time_end;

    // 去畸变开关: 仿真雷达(如 Gazebo GPU ray)一帧是瞬时快照且没有逐点时间,
    // 强行按扫描周期摊开再补偿反而会引入假旋转. 关闭后仍保留上面的 IMU 传播.
    if (!m_config.undistort_enable || !package.cloud || package.cloud->empty() ||
        m_poses_cache.size() < 2) return;
    auto& points = package.cloud->points;
    const double duration = propagate_time_end - cloud_time_begin;
    if (!(duration > 0.) || std::none_of(points.begin(), points.end(), [duration](const PointType& p) {
            return p.curvature > 0.f && p.curvature <= 1000. * duration + .001;
        })) return;  // 全零时间的瞬时云不能整帧当作扫描起点。

    const auto& state = m_kf->x();
    const M3D end_from_world = state.r_il.transpose() * state.r_wi.transpose();
    const V3D end_origin = state.t_wi + state.r_wi * state.t_il;
    // 每个点只处理一次。时间有序时线性推进，乱序回波单独查找区间，不改变点序。
    size_t next = 1;
    for (auto& p : points) {
        const double t = p.curvature * .001;
        if (!std::isfinite(t) || t < 0. || t >= duration ||
            t < m_poses_cache.front().offset || t > m_poses_cache.back().offset) continue;
        if (t < m_poses_cache[next - 1].offset) {
            next = std::lower_bound(m_poses_cache.begin() + 1, m_poses_cache.end(), t,
                                    [](const Pose& pose, double time) { return pose.offset < time; })
                   - m_poses_cache.begin();
        }
        while (next + 1 < m_poses_cache.size() && m_poses_cache[next].offset < t) ++next;
        const auto& head = m_poses_cache[next - 1];
        const auto& tail = m_poses_cache[next];
        const double span = tail.offset - head.offset;
        if (!(span > 0.)) continue;
        const double u = (t - head.offset) / span;
        // 与 IESKF::predict 的位置增量一致，避免相邻积分段边界处平移不连续。
        const V3D pos = head.trans + u * (tail.trans - head.trans);
        const V3D point = state.r_il * V3D(p.x, p.y, p.z) + state.t_il;
        const V3D omega_dt = tail.gyro * (u * std::min(span, max_prop_dt));
        const V3D world = head.rot * (Sophus::SO3d::exp(omega_dt) * point) + pos;
        const V3D result = end_from_world * (world - end_origin);
        p.x = result.x();
        p.y = result.y();
        p.z = result.z();
    }
}
