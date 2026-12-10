#include "algorithms/fast_lio2/fast_lio2_frontend.h"
#include "lidar_processor.h"
#include "commons.h"

#include <cmath>
#include <iostream>
#include <cstdio>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

namespace rosiwit_slam {

// [诊断] 逐帧日志的时间戳. ROS 时间 ~1.8e9, cout 默认 6 位有效数字会把它打成
// 1.79631e+09 (所有帧一个值), 必须定点输出.
static std::string traceTime(double t) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.3f", t);
    return buf;
}

bool FastLio2Frontend::init(const std::string& config_path) {
    if (!parseFastLio2Config(config_path, m_config)) {
        return false;
    }
    // 回显地面/姿态约束的配置 (键名与定位的 localization.planar.* 一致); sensor_height 实机由 ROS 层按 TF 注入。
    std::cout << "[FLIO2] planar mode=" << m_config.planar_mode << " z=" << m_config.planar_z
              << " sensor_height=" << m_config.planar_sensor_height << std::endl;

    m_kf = std::make_shared<IESKF>();
    m_kf->setMaxIter(static_cast<size_t>(m_config.ieskf_max_iter));
    m_kf->setDegenerateEigenRatio(m_config.degenerate_eigen_ratio);
    m_kf->setOfficialPUpdate(m_config.official_p_update);
    m_kf->setDegenerateGain(m_config.degenerate_gain);   // [开关] 0 = 只检测, 不降权
    m_kf->setAccelBiasMax(m_config.accel_bias_max);
    m_kf->setMaxVel(m_config.max_state_velocity);   // 速度安全网 (见 IESKF::update)
    m_kf->setPhysicalClamp(m_config.physical_clamp_enable);   // [开关] 物理限幅总开关
    m_builder = std::make_shared<MapBuilder>(m_config, m_kf);
    m_inited = true;
    return true;
}

static long g_imu_reorder = 0;

void FastLio2Frontend::onImu(const IMUSample& s) {
    if (!m_inited) return;
    IMUSample scaled = s;
    scaled.acc = s.acc * m_config.acc_scale;
    scaled.gyro = s.gyro * m_config.gyro_scale;   // 陀螺尺度标定 (见 Config::gyro_scale)
    // 防御性上限: 正常 onLidar 会清空缓冲; 若雷达长时间不来 (或误在定位模式喂 IMU),
    // 也不能无界增长. 2000 帧 @200Hz ~= 10s, 足够覆盖任何正常帧间隔.
    constexpr size_t kMaxImuBuffer = 2000;
    std::lock_guard<std::mutex> lk(m_imu_mu);
    if (m_imu_buffer.size() >= kMaxImuBuffer) m_imu_buffer.erase(m_imu_buffer.begin());
    // [修复] Reentrant sensor 组下多条 IMU 回调可能乱序进入 (SlamBase 已按时间插入).
    // 前端以前直接 push_back, 乱序样本会让积分出现负 dt/顺序错位, 且结果取决于线程时序.
    if (!m_imu_buffer.empty() && scaled.time < m_imu_buffer.back().time) {
        auto it = std::upper_bound(m_imu_buffer.begin(), m_imu_buffer.end(), scaled.time,
            [](double t, const IMUSample& a) { return t < a.time; });
        m_imu_buffer.insert(it, scaled);
        ++g_imu_reorder;
    } else {
        m_imu_buffer.push_back(scaled);
    }
}

void FastLio2Frontend::onWheelOdom(const PoseStamped& odom) {
    // /odom 回调在 sensor 组线程, onLidar 在 work 线程: 必须加锁,
    // 否则 vector 扩容时与读端并发, 会 double free / 堆损坏。
    {
        std::lock_guard<std::mutex> lk(m_odom_mu);
        m_odom_buffer.push_back(odom);
        while (m_odom_buffer.size() > 600) m_odom_buffer.erase(m_odom_buffer.begin());
    }
    // 轮速量测 (mapping.odom_mode: fuse): 建图前端按位姿差分出速度标量进 EKF (LidarProcessor 内部加锁)
    if (m_builder && m_builder->lidar_processor())
        m_builder->lidar_processor()->pushWheelOdom(odom.time, odom.trans, odom.rot);
}


void FastLio2Frontend::onLidar(const LidarFrame& f) {
    if (!m_inited) return;

    // IMU 空洞帧: 直接跳过。此前虽然 SlamBase 会丢覆盖不足的帧，但仍有
    // 120~200ms 空洞帧漏进来；空洞期间 IMU 预测会把速度/零偏放大，
    // 随后一帧 LiDAR 把 ba 打到 1e0 量级，长航时直接发散。
    // 空洞帧不在这里硬丢: SlamBase 已按 IMU 覆盖度丢帧; 这里再丢会清空
    // 前端 IMU 缓冲, 让空洞后的第一帧缺少传播基准 (服务器实测 z 被带到 -15m)。
    // 只记录, 继续交给 IMUProcessor 的空洞重置逻辑。
    if (f.imu_gap) {
        static int gap_log = 0;
        if (++gap_log <= 10 || gap_log % 50 == 0) {
            std::cerr << "[FLIO2] lidar frame with IMU gap at " << f.end_time
                      << " (total=" << gap_log << ")" << std::endl;
        }
    }
    m_skip_output = false;


    ::Vec<::IMUData> fast_imus;
    {
        std::lock_guard<std::mutex> lk(m_imu_mu);
        // [修复] 只消费时间 <= 本帧结束时刻的 IMU, 其余留给下一帧.
        // 旧实现把缓冲区里"未来的" IMU 也一起积分, 会让滤波器传播到帧结束之后;
        // 多消费多少完全取决于线程时序 (200Hz IMU vs 10Hz 帧), 既是同包两次结果
        // 分叉的来源, 也等效于给每帧一个随机的 IMU-雷达时间偏移.
        fast_imus.reserve(m_imu_buffer.size());
        // 注意: 这里要消费整个包. SlamBase 的同步包特意多带 1 个 >= 帧结束时刻的
        // 前瞻样本, 保证 IMU 预积分覆盖到 cloud_end_time; 只吃到 end_time 会把它丢掉.
        while (!m_imu_buffer.empty()) {
            auto& s = m_imu_buffer.front();
            fast_imus.emplace_back(std::move(s.acc), std::move(s.gyro), s.time);
            m_imu_buffer.erase(m_imu_buffer.begin());
        }
        // [诊断] 旧实现会把这些"未来"IMU也一起积分; 量化其样本数与时间跨度.
        static int imu_dbg = 0;
        if (++imu_dbg % 200 == 1) {
            const double fut_span = m_imu_buffer.empty()
                ? 0.0 : (m_imu_buffer.back().time - f.end_time) * 1000.0;
            const double front_ahead = m_imu_buffer.empty()
                ? 0.0 : (m_imu_buffer.front().time - f.end_time) * 1000.0;
            const double last_used = fast_imus.empty()
                ? 0.0 : (f.end_time - fast_imus.back().time) * 1000.0;
            const double first_used = fast_imus.empty()
                ? 0.0 : (fast_imus.front().time - f.start_time) * 1000.0;
            std::cout << "[IMUDBG] t=" << f.end_time
                      << " used=" << fast_imus.size()
                      << " last_before_end=" << last_used << "ms"
                      << " first_minus_start=" << first_used << "ms"
                      << " future=" << m_imu_buffer.size()
                      << " future_span=" << fut_span << "ms"
                      << " front_ahead=" << front_ahead << "ms"
                      << " imu_reorder_total=" << g_imu_reorder << std::endl;
        }
    }

    ::SyncPackage fast_pkg;
    fast_pkg.cloud = f.cloud;
    fast_pkg.cloud_start_time = f.start_time;
    fast_pkg.cloud_end_time = f.end_time;
    fast_pkg.imus = std::move(fast_imus);

    m_builder->process(fast_pkg);

    m_current_cloud = f.cloud;
    m_last_lidar_time = f.end_time;
}

bool FastLio2Frontend::getOdometry(PoseStamped& out) {
    if (!m_inited || m_skip_output || m_builder->status() != BuilderStatus::MAPPING) return false;
    // 输出必须使用扫描时间, 而不是 0 + ROS 层 now(); 处理延迟/离线回放时
    // 否则 odom/TF/path 会被打上处理时刻, 造成 TF 外插和延迟统计错误.
    out.time = m_last_lidar_time;
    out.rot   = m_kf->x().r_wi;
    out.trans = m_kf->x().t_wi;
    out.vel   = m_kf->x().v;
    return true;
}

bool FastLio2Frontend::getClouds(CloudType::Ptr& body, CloudType::Ptr& world) {
    if (!m_inited || m_skip_output || m_builder->status() != BuilderStatus::MAPPING || !m_current_cloud) return false;
    auto lp = m_builder->lidar_processor();
    body  = LidarProcessor::transformCloud(m_current_cloud, m_kf->x().r_il, m_kf->x().t_il);
    world = LidarProcessor::transformCloud(m_current_cloud, lp->r_wl(), lp->t_wl());
    return true;
}

bool FastLio2Frontend::getKeyFrame(KeyFrame& out) {
    if (!m_inited || m_skip_output || m_builder->status() != BuilderStatus::MAPPING || !m_current_cloud) {
        if (m_config.trace_frames)
            std::cout << "[MAPTR] K early inited=" << (m_inited ? 1 : 0)
                      << " skip=" << (m_skip_output ? 1 : 0)
                      << " mapping=" << (m_builder && m_builder->status() == BuilderStatus::MAPPING ? 1 : 0)
                      << " cloud=" << (m_current_cloud ? 1 : 0) << std::endl;
        return false;
    }

    // 诊断: 打印**当前实际在用**的 IMU-雷达外参 (rpy 度)。esti_il=true 时这里是 EKF 在线
    // 估计出来的值 (会随运动收敛); false 时就是配置里的定值。约每 100 帧 (≈10s) 一条。
    // 用途: 实机"旋转时叠图"排查 —— 若这里收敛到明显的非 0 角度, 说明原来的 identity 是错的。
    {
        static int est_log_i = 0;
        if (++est_log_i % 100 == 0) {
            const auto& xe = m_kf->x();
            const Eigen::Vector3d rpy = xe.r_il.eulerAngles(2, 1, 0);   // yaw,pitch,roll
            std::cout << "[FLIO2] extrinsic(used) esti_il=" << (m_config.esti_il ? 1 : 0)
                      << " rpy_deg=[" << rpy.z() * 180.0 / M_PI << " "
                      << rpy.y() * 180.0 / M_PI << " " << rpy.x() * 180.0 / M_PI
                      << "] t_il=[" << xe.t_il.transpose() << "]" << std::endl;
        }
    }

    const auto& x = m_kf->x();
    double trace_dt = -1.0, trace_dr = -1.0;   // [诊断] 距上一个关键帧的平移 (m) / 旋转 (deg)
    if (m_has_last_kf) {
        double dt = (x.t_wi - m_last_kf_pose.trans).norm();
        // r_wi 经过多次 EKF 乘法更新后会累积 ~1e-8 的正交性误差,
        // 而 Sophus::SO3d(Matrix3d) 的 ensure 容差是 1e-12, 会直接 abort
        // (实机前倾 43 度的雷达外参下必现). 先转成归一化四元数再构造.
        Eigen::Quaterniond dq(x.r_wi * m_last_kf_pose.rot.transpose());
        dq.normalize();
        double drot = Sophus::SO3d(dq).log().norm();
        trace_dt = dt;
        trace_dr = drot * 180.0 / M_PI;
        if (dt < m_keyframe_trans_thresh && drot < m_keyframe_rot_thresh) {
            if (m_config.trace_frames)
                std::cout << "[MAPTR] K t=" << traceTime(m_last_lidar_time) << " id=- dt=" << trace_dt
                          << " dr=" << trace_dr << std::endl;
            return false;
        }
    }

    out.pose.time   = m_last_lidar_time;
    out.pose.rot    = x.r_wi;
    out.pose.trans  = x.t_wi;
    out.pose.vel    = x.v;
    out.cloud       = LidarProcessor::transformCloud(m_current_cloud, x.r_il, x.t_il);
    out.id          = "kf_" + std::to_string(m_frame_counter++);

    // [诊断] 逐帧日志: 关键帧产生时刻的 EKF 位姿 (与落盘的 xzmap 位姿逐个对照).
    // id 为 kf_N 时, xzmap 里的 key_frame_id = N+1.
    if (m_config.trace_frames) {
        const M3D &R = x.r_wi;
        const double r2d = 180.0 / M_PI;
        std::cout << "[MAPTR] K t=" << traceTime(m_last_lidar_time) << " id=" << out.id
                  << " dt=" << trace_dt << " dr=" << trace_dr
                  << " pose=" << x.t_wi.x() << "," << x.t_wi.y()
                  << "," << std::atan2(R(1, 0), R(0, 0)) * r2d
                  << "," << std::atan2(R(2, 1), R(2, 2)) * r2d
                  << "," << std::asin(std::max(-1.0, std::min(1.0, -R(2, 0)))) * r2d
                  << " npts=" << out.cloud->size()
                  << std::endl;
    }
    out.timestamp   = static_cast<int64_t>(m_last_lidar_time * 1e6);

    m_last_kf_pose = out.pose;

    // 附带关键帧时刻的轮速位姿: 前后两帧线性插值. 后端用它构造相邻关键帧的
    // 3-DoF 相对因子 (Δx, Δy, Δyaw), 只取相对量, 与 odom 的绝对坐标无关.
    {
        std::lock_guard<std::mutex> lk(m_odom_mu);
        const PoseStamped* a = nullptr;
        const PoseStamped* b = nullptr;
        for (const auto& o : m_odom_buffer) {
            if (o.time <= m_last_lidar_time) a = &o;
            else { b = &o; break; }
        }
        if (a && b && (b->time - a->time) > 1e-4) {
            const double alpha = (m_last_lidar_time - a->time) / (b->time - a->time);
            out.wheel_pose.time = m_last_lidar_time;
            out.wheel_pose.trans = a->trans + alpha * (b->trans - a->trans);
            const Eigen::Quaterniond qa(a->rot), qb(b->rot);
            out.wheel_pose.rot = qa.slerp(alpha, qb).normalized().toRotationMatrix();
            out.has_wheel_pose = true;
        } else if (a && !b && (m_last_lidar_time - a->time) < 0.5) {
            out.wheel_pose = *a;
            out.has_wheel_pose = true;
        }
    }
    m_has_last_kf = true;
    return true;
}

bool FastLio2Frontend::getGlobalMap(PointVec& out) {
    if (!m_builder || m_builder->status() != BuilderStatus::MAPPING) return false;
    m_builder->lidar_processor()->collectGlobalMap(out);
    return !out.empty();
}

bool FastLio2Frontend::isMapping() const {
    return m_inited && m_builder && m_builder->status() == BuilderStatus::MAPPING;
}

} // namespace rosiwit_slam
