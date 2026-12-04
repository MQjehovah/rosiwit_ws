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

    m_kf = std::make_shared<IESKF>();
    m_kf->setMaxIter(static_cast<size_t>(m_config.ieskf_max_iter));
    m_kf->setDegenerateEigenRatio(m_config.degenerate_eigen_ratio);
    m_kf->setOfficialPUpdate(m_config.official_p_update);
    m_kf->setDegenerateGain(m_config.degenerate_gain);   // [开关] 0 = 只检测, 不降权
    m_kf->setAccelBiasMax(m_config.accel_bias_max);
    m_kf->setMaxVel(m_config.max_state_velocity);   // 速度安全网 (见 IESKF::update)
    m_kf->setPhysicalClamp(m_config.physical_clamp_enable);   // [开关] 物理限幅总开关
    m_kf->setTrace(m_config.trace_frames);                    // [诊断] 轮速 yaw 约束逐帧日志
    m_builder = std::make_shared<MapBuilder>(m_config, m_kf);
    m_inited = true;
    return true;
}

bool FastLio2Frontend::estimateGroundNormal(const CloudType::Ptr& cloud, V3D& normal_world,
                                            double& plane_d) {
    if (!cloud || cloud->size() < 100) { m_ground_diag = "no-cloud"; return false; }

    // 选点用**重力方向**而不是位姿: 重力只随姿态变化, 不随位置漂移, 因此不会出现
    // "位姿掉了 -> 选点带跟着掉 -> 地面估计跟着掉" 的正反馈.
    // 同时这也自动处理雷达斜装 42deg: 地面点在 body 系里相对 -g_b 的下视角是稳定的.
    const M3D R = m_kf->x().r_wi;
    const V3D t = m_kf->x().t_wi;
    const V3D down_b = R.transpose() * V3D(0.0, 0.0, -1.0);

    std::vector<V3D> coarse;
    coarse.reserve(cloud->size() / 2);
    for (size_t i = 0; i < cloud->size(); i += 2) {
        const auto& p = cloud->points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const V3D pb(p.x, p.y, p.z);
        const double rng = pb.norm();
        if (rng < 1.0 || rng > 18.0) continue;
        const double depress = pb.dot(down_b) / rng;   // 与**天底**方向的余弦
        // 地面环取"地平线以下 6~30deg": 距天底 60~84deg, 即 cos84 <= depress <= cos60.
        // 注意这里曾经写成 cos(30)~cos(6), 选的是天底正下方 0.1~0.5m 那一小圈 ——
        // 永远被车体自身挡住. 实测每帧选中 0 个点 (日志 ground why=few-points npts=0),
        // 地面跟随从上线起就没生效过, z 实际上一直没有约束.
        if (depress < std::cos(84.0 * M_PI / 180.0) ||
            depress > std::cos(60.0 * M_PI / 180.0)) continue;
        coarse.push_back(pb);   // [修改] 车身系拟合, 平面与位姿无关
    }
    if (coarse.size() < 80) { m_ground_npts = coarse.size(); m_ground_diag = "few-points"; return false; }
    m_ground_npts = coarse.size();

    auto fit = [](const std::vector<V3D>& pts, V3D& n_out) -> bool {
        if (pts.size() < 50) return false;
        V3D mean = V3D::Zero();
        for (const auto& p : pts) mean += p;
        mean /= static_cast<double>(pts.size());
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto& p : pts) { V3D d = p - mean; cov += d * d.transpose(); }
        cov /= static_cast<double>(pts.size());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        if (es.info() != Eigen::Success) return false;
        n_out = es.eigenvectors().col(0);
        if (n_out.z() < 0.0) n_out = -n_out;
        if (es.eigenvalues()(0) > 0.10 * es.eigenvalues()(1) + 1e-6) return false;
        return n_out.allFinite();
    };

    V3D n0;
    if (!fit(coarse, n0)) { m_ground_diag = "not-planar"; return false; }
    V3D mean = V3D::Zero();
    for (const auto& p : coarse) mean += p;
    mean /= static_cast<double>(coarse.size());
    const double d0 = -n0.dot(mean);
    std::vector<V3D> inliers;
    inliers.reserve(coarse.size());
    for (const auto& p : coarse) {
        if (std::fabs(n0.dot(p) + d0) < 0.12) inliers.push_back(p);
    }
    V3D n1;
    const bool refined = (inliers.size() >= 50 && fit(inliers, n1));
    V3D n_body = refined ? n1 : n0;
    const std::vector<V3D>& src = refined ? inliers : coarse;
    V3D m2 = V3D::Zero();
    for (const auto& p : src) m2 += p;
    m2 /= static_cast<double>(src.size());
    double d_body = -n_body.dot(m2);
    normal_world = R * n_body;
    plane_d = d_body - normal_world.dot(t);
    if (normal_world.z() < 0.0) {
        normal_world = -normal_world; plane_d = -plane_d;
        n_body = -n_body; d_body = -d_body;
    }

    if (std::acos(std::max(-1.0, std::min(1.0, normal_world.z()))) > 40.0 * M_PI / 180.0)
    {
        m_ground_nz = normal_world.z();
        m_ground_diag = "too-tilted";
        return false;
    }
    if (!m_ground_z_anchor_valid) {
        m_ground_z_anchor = m_kf->x().t_wi.z() - 0.9;
        m_ground_z_anchor_valid = true;
    }
    m_ground_nz = normal_world.z();
    m_ground_diag = "ok";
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

    if (m_config.odom_consistency_gate) {
    // 轮速一致性检查: 每 0.5s 比较 LIO 与 /odom 的水平位移. 窄道里 LiDAR 沿轴滑移时
    // 实测 LIO 位移是轮速的 4~6 倍 (428s/446s). 超过 2 倍 + 0.5m 就暂停 LiDAR 更新
    // 1.5s, 让 IMU + fuse 顶住, 出了坏窗口再恢复.
    {
        if (m_consist_t < 0.0) {
            m_consist_t = f.end_time;
            m_consist_lio = m_kf->x().t_wi;
            std::lock_guard<std::mutex> lk(m_odom_mu);
            if (!m_odom_buffer.empty()) m_consist_odom = m_odom_buffer.back().trans;
        } else if (f.end_time - m_consist_t >= 0.5) {
            V3D odom_now = m_consist_odom;
            {
                std::lock_guard<std::mutex> lk(m_odom_mu);
                for (const auto& o : m_odom_buffer) {
                    if (o.time <= f.end_time) odom_now = o.trans;
                }
            }
            const V3D d_lio = m_kf->x().t_wi - m_consist_lio;
            const V3D d_odom = odom_now - m_consist_odom;
            const double dl = std::hypot(d_lio.x(), d_lio.y());
            const double dodo = std::hypot(d_odom.x(), d_odom.y());
            if (dodo > 0.3 && dl > 2.0 * dodo + 0.5) {
                if (f.end_time > m_consist_bad_until) {
                    std::cout << "[FLIO2] odom inconsistency: lio=" << dl
                              << "m odom=" << dodo << "m in 0.5s -> pause lidar 1.5s"
                              << std::endl;
                }
                m_consist_bad_until = f.end_time + 3.0;
            }
            // 10s 累计: 每 0.5s 的比值都合规但长期偏移, 同样判异常
            if (m_consist_cum_t < 0.0) m_consist_cum_t = f.end_time;
            m_consist_sum_lio += dl;
            m_consist_sum_odom += dodo;
            if (f.end_time - m_consist_cum_t >= 10.0) {
                if (m_consist_sum_odom > 3.0 &&
                    std::fabs(m_consist_sum_lio - m_consist_sum_odom) >
                        2.5 + 0.5 * m_consist_sum_odom) {
                    std::cout << "[FLIO2] odom cumulative drift: lio=" << m_consist_sum_lio
                              << "m odom=" << m_consist_sum_odom
                              << "m in 10s -> pause lidar 3s" << std::endl;
                    m_consist_bad_until = f.end_time + 3.0;
                }
                m_consist_cum_t = f.end_time;
                m_consist_sum_lio = 0.0;
                m_consist_sum_odom = 0.0;
            }
            m_consist_t = f.end_time;
            m_consist_lio = m_kf->x().t_wi;
            m_consist_odom = odom_now;
        }
        m_builder->lidar_processor()->setOdomConsistency(f.end_time > m_consist_bad_until);
    }
    } else {
        m_builder->lidar_processor()->setOdomConsistency(true);
    }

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

    // 轮式 odom 先验: 只用相邻两帧的相对位移/yaw 速度, 不依赖 TF 外参.
    if (m_builder && m_builder->lidar_processor()) {
        bool ok = false; double speed = 0.0, yaw_rate = 0.0, lat = 0.0;
        double px = 0.0, py = 0.0;   // odom 位姿 (odom 系; 仅用于相对位移约束)
        double yaw_odom = 0.0;       // odom 位姿的 yaw, 用于换算到世界系
        double odom_time = -1.0;     // 该 odom 样本自己的时间 (轮速速度观测的窗口按它去重)
        {
            std::lock_guard<std::mutex> lk(m_odom_mu);
            if (m_odom_buffer.size() >= 2) {
                auto pick = [&](double t) -> const PoseStamped* {
                    const PoseStamped* best = nullptr;
                    for (const auto& o : m_odom_buffer) {
                        if (o.time <= t) best = &o;
                    }
                    return best ? best : &m_odom_buffer.front();
                };
                const PoseStamped* b = pick(f.end_time);
                if (b && std::abs(b->time - f.end_time) < 0.5) {
                    speed = b->vel.x();        // 带符号: 倒车不再丢失
                    yaw_rate = b->vel.y();
                    lat = b->vel.z();          // twist.linear.y -> 侧向速度
                    px = b->trans.x();
                    py = b->trans.y();
                    yaw_odom = std::atan2(b->rot(1, 0), b->rot(0, 0));
                    odom_time = b->time;
                    ok = true;
                }
            }
        }
        m_builder->lidar_processor()->setOdomFuse(m_config.odom_fuse);
        m_builder->lidar_processor()->setOdomPrior(
            ok && (m_config.odom_fuse || m_config.odom_gate ||
                   m_config.odom_speed_sigma > 0.0 ||
                   m_config.odom_travel_sigma > 0.0 ||
                   m_config.odom_velocity_sigma > 0.0 ||
                   m_config.zupt_speed_thresh > 0.0),
            speed, yaw_rate, lat, px, py, yaw_odom, odom_time);
    }

    // 地面跟随: 世界系地面平面 (法向 + d). z 用"传感器正下方地面高度"这个绝对量测,
    // 不做 vz 积分 —— 积分在有坡度误估时会 20s 累积出几米 (实测 430s +3.9m)。
    {
        V3D n_world;
        double d = 0.0;
        if (estimateGroundNormal(f.cloud, n_world, d) && n_world.z() > 0.85) {
            const auto& xs = m_kf->x();
            const double ground_z = -(n_world.x() * xs.t_wi.x() +
                                      n_world.y() * xs.t_wi.y() + d) / n_world.z();
            if (!m_ground_h0_valid) {
                m_ground_h0 = xs.t_wi.z() - ground_z;
                m_ground_h0_valid = true;
                std::cout << "[FLIO2] ground h0=" << m_ground_h0
                          << " anchor_dt=" << m_config.ground_anchor_dt
                          << " drift_max=" << m_config.ground_drift_max << std::endl;
            }
            m_ground_normal_w = n_world;

            // ---- 锚定平面 (历史平面参数) ----
            // 原先 zt 由"本帧现拟合的平面"给出: 点云和平面随位姿一起平移, 残差恒等于
            // h0 的标定误差 (实测 -0.29..-0.59m 全程不变), 于是地面 z 约束变成一个只
            // 往下推的棘轮, 且 K_z 随 P_zz 增长 (1e-4 -> 1.8e-2), 推力越跑越大.
            // 现在: 平面在锚点时刻冻结, 本帧 z 目标由旧平面推出 -> z 一漂残差立刻非零.
            const double anchor_age = f.end_time - m_plane_anchor_t;
            const bool anchor_due =
                (!m_plane_anchor_valid) ||
                (m_config.ground_anchor_dt > 0.0 && anchor_age >= m_config.ground_anchor_dt);
            double zt = ground_z + m_ground_h0;
            bool gate = false;
            if (m_plane_anchor_valid && !anchor_due) {
                const V3D &na = m_plane_anchor_n;
                const V3D &pa = m_plane_anchor_p;
                zt = pa.z() + (na.x() * (pa.x() - xs.t_wi.x()) +
                               na.y() * (pa.y() - xs.t_wi.y())) / na.z();
                const double drift = zt - xs.t_wi.z();
                // [试验] 只有"法向明显变化(坡度/地形)"才重锚; 纯 z 漂移应由地面 z 约束修正,
                // 不能一到 0.3m 就重锚, 否则 z 目标永远跟着漂移走.
                const double cang = std::max(-1.0, std::min(1.0,
                    na.dot(n_world) / std::max(1e-9, na.norm() * n_world.norm())));
                const double ang = std::acos(cang);
                if (std::fabs(drift) > m_config.ground_drift_max && ang > 0.0873) {
                    gate = true;
                    ++m_ground_gate_hits;
                    if (m_ground_gate_hits <= 10 || m_ground_gate_hits % 50 == 0) {
                        std::cout << "[FLIO2] ground gate drift=" << drift
                                  << " thr=" << m_config.ground_drift_max
                                  << " z=" << xs.t_wi.z() << " ztarget=" << zt
                                  << " (total=" << m_ground_gate_hits << ")" << std::endl;
                    }
                }
            }
            if (gate) {
                // 平面假设被破坏 (坡度/地形变化, 或 z 已经大幅偏离): 本帧不施加 z 约束,
                // 立即重锚, 交给 vz 软约束 + LiDAR 自己跟 (GR-LIO 式回退).
                m_ground_valid = false;
                m_plane_anchor_p = xs.t_wi;
                m_plane_anchor_n = n_world;
                m_plane_anchor_t = f.end_time;
                m_plane_anchor_valid = true;
            } else {
                // 限速: 单帧跳变 >0.3m 视为坏估计, 直接丢弃本帧
                if (m_ground_valid && std::fabs(zt - m_ground_z_target) > 0.3) {
                    m_ground_last_ok = f.end_time;
                } else {
                    m_ground_z_target = zt;
                }
                m_ground_valid = true;
                m_ground_last_ok = f.end_time;
                if (!m_plane_anchor_valid || anchor_due) {
                    m_plane_anchor_p = xs.t_wi;
                    m_plane_anchor_n = n_world;
                    m_plane_anchor_t = f.end_time;
                    m_plane_anchor_valid = true;
                }
            }
        } else if (m_ground_valid && (f.end_time - m_ground_last_ok) < 1.0) {
            // hold: 沿用上一帧地面高度
        } else {
            m_ground_valid = false;
        }
        m_builder->lidar_processor()->setGroundPlane(m_ground_valid, m_ground_normal_w,
                                                     m_config.ground_follow_z,
                                                     m_ground_z_target);
        static int gp_log = 0;
        if (++gp_log % 100 == 0) {
            const double slope = std::acos(std::max(-1.0, std::min(1.0, m_ground_normal_w.z())));
            std::cout << "[FLIO2] ground " << (m_ground_valid ? "ok" : "hold")
                      << " why=" << m_ground_diag
                      << " npts=" << m_ground_npts
                      << " nz=" << m_ground_nz
                      << " slope=" << slope * 180.0 / M_PI
                      << "deg z=" << m_kf->x().t_wi.z()
                      << " z_target=" << m_ground_z_target << std::endl;
        }
    }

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
