#include "lidar_processor.h"
#include <cstdio>

LidarProcessor::LidarProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_ikdtree = std::make_shared<KD_TREE<PointType>>();
    m_ikdtree->set_downsample_param(m_config.map_resolution);
    m_cloud_down_lidar.reset(new CloudType);
    m_cloud_down_world.reset(new CloudType);
    m_norm_vec.reset(new CloudType);
    m_effect_cloud_lidar.reset(new CloudType);
    m_effect_norm_vec.reset(new CloudType);
    m_effect_nearest.reset(new CloudType);
    // 缓冲区将在 process() 中根据实际点云大小动态调整

    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setLeafSize(m_config.scan_resolution, m_config.scan_resolution, m_config.scan_resolution);
    }

    m_kf->setLossFunction([&](State &s, SharedState &d)
                          { updateLossFunc(s, d); });
    m_kf->setStopFunction([this](const V21D &delta) -> bool {
        if (!m_config.convergence_check) return false;
        const V3D rot_delta = delta.block<3, 1>(0, 0);
        const V3D t_delta = delta.block<3, 1>(3, 0);
        const double rot_deg = rot_delta.norm() * 57.29577951308232;
        return rot_deg < m_config.rot_std_threshold &&
               t_delta.norm() < m_config.pos_std_threshold;
    });

    // 轮速速度观测: 行驶/停车噪声、停车阈值、轮距尺度 (odom_velocity_sigma=0 时 process() 不施加)
    rosiwit_slam::WheelVelocityObs::Config wv;
    wv.sigma_move = m_config.odom_velocity_sigma;
    wv.sigma_stop = m_config.zupt_sigma;
    wv.stop_thresh = m_config.zupt_speed_thresh;
    wv.dist_scale = m_config.odom_calib_dist_scale;
    m_wheel_vel.configure(wv);
}

void LidarProcessor::trimCloudMap()
{
    m_local_map.cub_to_rm.clear();
    const State &state = m_kf->x();
    Eigen::Vector3d pos_lidar = state.t_wi + state.r_wi * state.t_il;

    if (!m_local_map.initialed)
    {
        for (int i = 0; i < 3; i++)
        {
            m_local_map.local_map_corner.vertex_min[i] = pos_lidar[i] - m_config.cube_len / 2.0;
            m_local_map.local_map_corner.vertex_max[i] = pos_lidar[i] + m_config.cube_len / 2.0;
        }
        m_local_map.initialed = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    double det_thresh = m_config.move_thresh * m_config.det_range;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_max[i]);

        if (dist_to_map_edge[i][0] <= det_thresh || dist_to_map_edge[i][1] <= det_thresh)
            need_move = true;
    }
    if (!need_move)
        return;
    BoxPointType new_corner, temp_corner;
    new_corner = m_local_map.local_map_corner;
    float mov_dist = std::max((m_config.cube_len - 2.0 * m_config.move_thresh * m_config.det_range) * 0.5 * 0.9, double(m_config.det_range * (m_config.move_thresh - 1)));

    for (int i = 0; i < 3; i++)
    {
        temp_corner = m_local_map.local_map_corner;
        if (dist_to_map_edge[i][0] <= det_thresh)
        {
            new_corner.vertex_max[i] -= mov_dist;
            new_corner.vertex_min[i] -= mov_dist;
            temp_corner.vertex_min[i] = m_local_map.local_map_corner.vertex_max[i] - mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
        else if (dist_to_map_edge[i][1] <= det_thresh)
        {
            new_corner.vertex_max[i] += mov_dist;
            new_corner.vertex_min[i] += mov_dist;
            temp_corner.vertex_max[i] = m_local_map.local_map_corner.vertex_min[i] + mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
    }
    m_local_map.local_map_corner = new_corner;

    PointVec points_history;
    m_ikdtree->acquire_removed_points(points_history);

    // 删除局部地图之外的点云
    if (m_local_map.cub_to_rm.size() > 0)
        m_ikdtree->Delete_Point_Boxes(m_local_map.cub_to_rm);
    return;
}

long LidarProcessor::voxelKey(const PointType &p, double voxel_size)
{
    const long ix = static_cast<long>(std::floor(p.x / voxel_size));
    const long iy = static_cast<long>(std::floor(p.y / voxel_size));
    const long iz = static_cast<long>(std::floor(p.z / voxel_size));
    const long M = (1L << 21) - 1;
    return ((ix & M) << 42) | ((iy & M) << 21) | (iz & M);
}

void LidarProcessor::incrCloudMap()
{
    if (m_cloud_down_lidar->empty())
        return;
    const State &state = m_kf->x();
    int size = m_cloud_down_lidar->size();
    PointVec point_to_add;
    PointVec point_no_need_downsample;

    // 入图距离上限: 自转/低速时收紧, 避免远端点被角度误差扫成扇形
    double insert_range = 0.0;
    if (m_config.map_insert_max_range > 0.0) {
        const double spd = std::hypot(state.v.x(), state.v.y());
        const bool spinning = (m_cur_yaw_rate_dps > m_config.map_insert_spin_yaw_rate) ||
                              (spd < m_config.map_insert_spin_speed);
        insert_range = m_config.map_insert_max_range;
        if (spinning && m_config.map_insert_spin_range > 0.0)
            insert_range = std::min(insert_range, m_config.map_insert_spin_range);
    }

    for (int i = 0; i < size; i++)
    {
        const PointType &p = m_cloud_down_lidar->points[i];
        Eigen::Vector3d point(p.x, p.y, p.z);
        point = state.r_wi * (state.r_il * point + state.t_il) + state.t_wi;
        m_cloud_down_world->points[i].x = point(0);
        m_cloud_down_world->points[i].y = point(1);
        m_cloud_down_world->points[i].z = point(2);
        m_cloud_down_world->points[i].intensity = m_cloud_down_lidar->points[i].intensity;

        if (insert_range > 0.0) {
            const Eigen::Vector3d d = point - state.t_wi;
            if (d.norm() > insert_range) continue;   // 超距离不入图 (仍参与匹配)
        }

        // 动态一致性门控：与地图重叠但未被稳定观测的点视为动态，不入图
        if (m_config.dynamic_removal && m_config.persist_thresh > 1)
        {
            const long key = voxelKey(m_cloud_down_world->points[i], m_config.map_resolution);
            auto it = m_voxel_last_frame.find(key);
            if (it == m_voxel_last_frame.end() || m_frame_idx - it->second > m_config.persist_window)
            {
                m_voxel_last_frame[key] = m_frame_idx;
                m_voxel_count[key] = 1;
            }
            else
            {
                m_voxel_last_frame[key] = m_frame_idx;
                m_voxel_count[key]++;
            }
            const bool has_near = !m_nearest_points[i].empty() &&
                                  sq_dist(m_nearest_points[i][0], m_cloud_down_world->points[i]) <= 5.0;
            if (has_near && std::fabs(m_point_residual[i]) > m_config.dynamic_residual_thresh)
                continue;
            if (has_near && m_voxel_count[key] < m_config.persist_thresh)
                continue;
        }

        // 如果该点附近没有近邻点则需要添加到地图中
        if (m_nearest_points[i].empty())
        {
            point_to_add.push_back(m_cloud_down_world->points[i]);
            continue;
        }

        const PointVec &points_near = m_nearest_points[i];
        bool need_add = true;
        PointType downsample_result, mid_point;
        mid_point.x = std::floor(m_cloud_down_world->points[i].x / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.y = std::floor(m_cloud_down_world->points[i].y / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.z = std::floor(m_cloud_down_world->points[i].z / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;

        // 如果该点所在的voxel没有点，则直接加入地图，且不需要降采样
        if (fabs(points_near[0].x - mid_point.x) > 0.5 * m_config.map_resolution && fabs(points_near[0].y - mid_point.y) > 0.5 * m_config.map_resolution && fabs(points_near[0].z - mid_point.z) > 0.5 * m_config.map_resolution)
        {
            point_no_need_downsample.push_back(m_cloud_down_world->points[i]);
            continue;
        }
        float dist = sq_dist(m_cloud_down_world->points[i], mid_point);

        for (int readd_i = 0; readd_i < m_config.near_search_num; readd_i++)
        {
            // 如果该点的近邻点较少，则需要加入到地图中
            if (points_near.size() < static_cast<size_t>(m_config.near_search_num))
                break;
            // 如果该点的近邻点距离voxel中心点的距离比该点距离voxel中心点更近，则不需要加入该点
            if (sq_dist(points_near[readd_i], mid_point) < dist)
            {
                need_add = false;
                break;
            }
        }
        if (need_add)
            point_to_add.push_back(m_cloud_down_world->points[i]);
    }
    m_ikdtree->Add_Points(point_to_add, true);
    m_ikdtree->Add_Points(point_no_need_downsample, false);

    // L3a: 在线自由空间雕刻 (开关) —— 删除"已被移除物体"的残留地图点
    if (m_config.free_space_carving)
        carveFreeSpace(state);
}

void LidarProcessor::carveFreeSpace(const State &state)
{
    if (m_cloud_down_world->empty())
        return;
    const V3D origin = state.t_wi;
    const double res = m_config.map_resolution;
    const double step = std::max(0.05, res * 0.5);
    const int n = static_cast<int>(m_cloud_down_world->size());
    const int stride = std::max(1, m_config.carve_stride);

    PointVec del;
    for (int i = 0; i < n; i += stride)
    {
        const PointType &e = m_cloud_down_world->points[i];
        const V3D d(e.x - origin(0), e.y - origin(1), e.z - origin(2));
        const double len = d.norm();
        if (len < step * 2.0)
            continue;
        const V3D u = d / len;
        for (double t = step; t < len - res; t += step)
        {
            const V3D q = origin + u * t;
            PointType qp;
            qp.x = static_cast<float>(q(0));
            qp.y = static_cast<float>(q(1));
            qp.z = static_cast<float>(q(2));
            const long key = voxelKey(qp, res);
            // 仅当该体素此前有占据点时才计"空"
            if (m_voxel_last_frame.find(key) == m_voxel_last_frame.end())
                continue;
            int &fc = m_voxel_free[key];
            if (++fc < m_config.carve_free_thresh)
                continue;
            // 该体素判为已移除: 收集并删除其地图点
            PointType center;
            center.x = static_cast<float>((std::floor(q(0) / res) + 0.5) * res);
            center.y = static_cast<float>((std::floor(q(1) / res) + 0.5) * res);
            center.z = static_cast<float>((std::floor(q(2) / res) + 0.5) * res);
            PointVec near;
            m_ikdtree->Radius_Search(center, static_cast<float>(res), near);
            for (auto &p : near)
                del.push_back(p);
            m_voxel_last_frame.erase(key);
            m_voxel_count.erase(key);
            m_voxel_free.erase(key);
        }
    }
    if (!del.empty())
        m_ikdtree->Delete_Points(del);
}

void LidarProcessor::collectGlobalMap(std::vector<PointType, Eigen::aligned_allocator<PointType>> &points)
{
    if (m_ikdtree->Root_Node != nullptr)
        m_ikdtree->flatten(m_ikdtree->Root_Node, points, NOT_RECORD);
}

void LidarProcessor::initCloudMap(PointVec &point_vec)
{
    m_ikdtree->Build(point_vec);
}

void LidarProcessor::process(SyncPackage &package)
{
    m_frame_idx++;

    // 定期清理过期的体素观测，避免内存无界增长
    if (m_config.persist_window > 0 && m_frame_idx % (m_config.persist_window * 10) == 0)
    {
        for (auto it = m_voxel_last_frame.begin(); it != m_voxel_last_frame.end();)
        {
            if (m_frame_idx - it->second > m_config.persist_window)
            {
                m_voxel_count.erase(it->first);
                m_voxel_free.erase(it->first);
                it = m_voxel_last_frame.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }

    // m_kf->setLossFunction([&](State &s, SharedState &d)
    //                       { updateLossFunc(s, d); });
    // m_kf->setStopFunction([&](const V21D &delta) -> bool
    //                       { V3D rot_delta = delta.block<3, 1>(0, 0);
    //                         V3D t_delta = delta.block<3, 1>(3, 0);
    //                         return (rot_delta.norm() * 57.3 < 0.01) && (t_delta.norm() * 100 < 0.015); });
    // 先剔除 NaN/Inf/超大坐标, 再进 PCL VoxelGrid。坏点会让 VoxelGrid
    // 的整数索引溢出并破坏堆 (服务器实测 free(): unaligned chunk)。
    CloudType::Ptr finite(new CloudType);
    if (package.cloud) {
        finite->reserve(package.cloud->size());
        for (const auto& p : package.cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (std::fabs(p.x) > 1e4 || std::fabs(p.y) > 1e4 || std::fabs(p.z) > 1e4) continue;
            finite->push_back(p);
        }
    }
    finite->width = static_cast<uint32_t>(finite->size());
    finite->height = 1;
    finite->is_dense = false;
    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setInputCloud(finite);
        m_scan_filter.filter(*m_cloud_down_lidar);
    }
    else
    {
        pcl::copyPointCloud(*finite, *m_cloud_down_lidar);
    }

    // 根据实际点云大小动态调整缓冲区，避免硬编码 10000 点限制导致的越界
    {
        size_t n = m_cloud_down_lidar->size();
        if (m_cloud_down_world->size() != n)
            m_cloud_down_world->resize(n);
        if (m_norm_vec->size() != n)
            m_norm_vec->resize(n);
        if (m_effect_cloud_lidar->size() != n)
            m_effect_cloud_lidar->resize(n);
        if (m_effect_norm_vec->size() != n)
            m_effect_norm_vec->resize(n);
        if (m_nearest_points.size() != n)
            m_nearest_points.resize(n);
        if (m_point_selected_flag.size() != n)
            m_point_selected_flag.resize(n, false);
        if (m_point_planar.size() != n) m_point_planar.resize(n, 0);
        if (m_effect_planar.size() != n) m_effect_planar.resize(n, 0);
        if (m_effect_nearest->size() != n) m_effect_nearest->resize(n);
        if (m_robust_weight.size() != n)
            m_robust_weight.resize(n, 1.0);
        if (m_effect_weight.size() != n)
            m_effect_weight.resize(n, 1.0);
        if (m_point_residual.size() != n)
            m_point_residual.resize(n, 0.0);
    }

    trimCloudMap();

    // 单帧更新门限: 空地/重复走廊里点到面最近邻可能关联到错误平面,
    // 一次 IEKF 更新就能把 v 从 0.5m/s 推到 10m/s (实测 430s 转角处).
    // 单帧位置/速度/姿态修正超过物理可能范围时, 丢弃本次更新, 保留 IMU 预测,
    // 等下一帧重新关联, 避免一次误匹配把整张图带飞.
    // 帧间角速度 (deg/s), 供入图距离限制判断"是否在自转"
    {
        const double yaw_now = std::atan2(m_kf->x().r_wi(1, 0), m_kf->x().r_wi(0, 0));
        const double t_now = package.cloud_end_time;
        if (m_prev_yaw_valid && t_now > m_prev_yaw_t + 1e-4) {
            double dy = yaw_now - m_prev_yaw;
            while (dy > M_PI) dy -= 2.0 * M_PI;
            while (dy < -M_PI) dy += 2.0 * M_PI;
            m_cur_yaw_rate_dps = std::fabs(dy) * 180.0 / M_PI / (t_now - m_prev_yaw_t);
        }
        m_prev_yaw = yaw_now;
        m_prev_yaw_t = t_now;
        m_prev_yaw_valid = true;
    }

    const State before = m_kf->x();
    const M21D P_before = m_kf->P();
    m_kf->update();
    bool trace_rejected = false;   // [诊断] 本帧更新是否被下面的门限整帧回滚
    State after_upd = m_kf->x();   // [诊断] 逐帧日志: LiDAR 更新 (含门限回滚) 之后的状态
    if (m_config.update_gate_enable) {
        const State &after = m_kf->x();
        // 门限只看水平: 垂直修正不能因为 z 误差大就被拒, 否则 z 永远回不来。
        const double dv = std::hypot(after.v.x() - before.v.x(),
                                     after.v.y() - before.v.y());
        const double dt = std::hypot(after.t_wi.x() - before.t_wi.x(),
                                     after.t_wi.y() - before.t_wi.y());
        const double dz = std::fabs(after.t_wi.z() - before.t_wi.z());
        const double dvz = std::fabs(after.v.z() - before.v.z());
        const double dr = Sophus::SO3d(after.r_wi * before.r_wi.transpose()).log().norm();
        const double dba = (after.ba - before.ba).norm();
        const double dbg = (after.bg - before.bg).norm();
        // 有轮式 odom 时用它的速度/yaw 速度收紧门限; 没有时退回固定门限.
        // 门限按**实际帧间隔**收紧: 旧实现按固定 0.1s 且系数 2.0, 在 1m/s 时允许
        // 0.35m/帧 (=3.5m/s), 窄道沿轴滑移每帧 0.3m 全部合规, 累计 0.5s 就 6.8m
        // (实测 428s LIO 位移是轮速的 6.8 倍). 这里用实测 dt 和 1.5 倍余量.
        const double frame_dt = (m_last_cloud_end > 0.0)
                                    ? std::max(0.02, std::min(0.3, package.cloud_end_time - m_last_cloud_end))
                                    : 0.1;
        // 速度门限同样收紧: 旧值在 0.5m/s 时允许 1.4m/s 误差, IMU 按错速度积分
        // 2s 就是 3m (实测 436-450s LIO 位移是轮速的 5 倍).
        double kMaxDv = m_odom_prior ? std::max(0.35, 1.2 * m_odom_speed + 0.25) : 2.0;
        double kMaxDt = m_odom_prior
                            ? std::max(0.06, 1.5 * m_odom_speed * frame_dt + 0.04)
                            : 0.5;
        double kMaxDr = m_odom_prior
                            ? std::max(0.12, 1.5 * m_odom_yaw_rate * frame_dt + 0.06)
                            : 0.35;
        // 偏置门控不能只在轮式 odom 模式生效; 阈值放宽, 避免把正常
        // 空洞后重新收敛的 LiDAR 更新全部拒掉, 只拦真正的坏帧。
        // 偏置门控同样改成"只有把偏置推得更大才拒": 偏置已经跑偏时, 想把它拉回
        // 的更新 (dba 必然大) 不能被当成坏帧丢掉, 否则和旧的 dv 门控一样死锁.
        const bool bad_bias =
            (dba > 0.50 && after.ba.norm() > before.ba.norm() + 0.01) ||
            (dbg > 0.10 && after.bg.norm() > before.bg.norm() + 0.005);
        // 速度门控: 只拒绝"把速度推得更离谱"的更新.
        // 原来是无条件 |dv| > 门限就拒, 于是当速度已经跑飞(实测 430s 附近
        // |v|=2.5~3.0m/s, 真值 ~0.9)时, 想把它拉回 0.9 的正确更新 (dv≈2.0~3.6)
        // 反而被当成坏帧整帧丢弃 -> 速度永远回不来, 位姿只靠 IMU 积分,
        // x 从 -100 一路跑到 -125 (1.8 m/s), 这就是"430s 必飘"的机制.
        const double v_before = std::hypot(before.v.x(), before.v.y());
        const double v_after = std::hypot(after.v.x(), after.v.y());
        const bool dv_worse = (dv > kMaxDv) && (v_after > v_before + 0.05);
        // 竖直速度同理: 只拒"把 |v.z| 推得更大"的更新.
        const bool dvz_worse =
            (dvz > 1.0) && (std::fabs(after.v.z()) > std::fabs(before.v.z()) + 0.05);
        if (dv_worse || dt > kMaxDt || dz > 1.0 || dvz_worse ||
            dr > kMaxDr || bad_bias) {
            m_kf->x() = before;
            m_kf->P() = P_before;
            trace_rejected = true;
            static int reject_cnt = 0;
            if (++reject_cnt <= 20 || reject_cnt % 20 == 0) {
                std::cout << "[FLIO2] reject update dv=" << dv << " dt=" << dt
                          << " dz=" << dz << " dvz=" << dvz
                          << " vbefore=" << v_before << " vafter=" << v_after
                          << " dr=" << dr << " dba=" << dba << " dbg=" << dbg
                          << " (total=" << reject_cnt << ")" << std::endl;
            }
        }
        // 无论门控是否通过, 都对状态做物理限幅。正常帧几乎不触发;
        // 坏帧/空洞帧即使漏过门控也不会把 v/ba/bg/z 带到发散区。
        m_kf->x().clampPhysical();
    }
    after_upd = m_kf->x();
    // 沿车头速度标量约束: 只钉"车头方向走了多快", 用轮速的里程, 不用它的 yaw.
    // 长走廊沿轴无观测时位姿会沿走廊滑 (实测静止段仍以 0.3m/s 前滑).
    if (m_config.odom_speed_sigma > 0.0 && m_odom_prior) {
        m_kf->updateForwardSpeed(m_odom_v_fwd, m_config.odom_speed_sigma);
        m_kf->x().clampPhysical();
    }

    // ---- 行进方向 (世界系) + 沿行进方向的标量速度约束 ----
    {
        const V2D p_now(m_kf->x().t_wi.x(), m_kf->x().t_wi.y());
        if (m_prev_pos_valid) {
            const V2D dp = p_now - m_prev_pos;
            const double n = dp.norm();
            if (n > 0.03) {
                const V2D u = dp / n;
                if (!m_travel_valid) { m_travel_dir = u; m_travel_valid = true; }
                else {
                    V2D b = m_travel_dir * 0.7 + u * 0.3;
                    if (b.norm() > 1e-6) m_travel_dir = b / b.norm();
                }
            }
        }
        m_prev_pos = p_now;
        m_prev_pos_valid = true;
    }
    if (m_config.odom_travel_sigma > 0.0 && m_odom_prior && m_travel_valid) {
        const double v = m_odom_v_fwd;   // 外部标量速度 (如 2D 建图速度)
        if (std::fabs(v) > 0.10) {
            const V2D h = (v >= 0.0) ? m_travel_dir
                                     : V2D(-m_travel_dir.x(), -m_travel_dir.y());
            m_kf->updateSpeedAlong(h, std::fabs(v), m_config.odom_travel_sigma);
            m_kf->x().clampPhysical();
        }
    }

    // 坡道感知的垂直速度软先验: 轮速沿车体 x, 世界 z 分量 = R(2,0)*v_fwd.
    // 没有这个约束时, IMU z 零偏会以 0.8m/s 上限把 z 积分到 -100;
    // 有了它, 平地 v.z≈0, 坡道 v.z≈speed*sin(pitch), 坡度仍然保留.
    // 地面 3-DoF 量测: roll/pitch 由地面法向约束, z 由地面高度约束.
    // 不再直接写状态, 也不再积分 vz; 地面丢失时只用很松的 z 先验兜底.
    // [开关] 平面约束: 锁 z + roll/pitch, 保留 yaw. 首帧姿态作为平地参考,
    // 之后每帧把 z 固定到 planar_lock_z (<=0 用 init_z). 平地假设, 坡道会压平.
    if (m_config.planar_lock_enable) {
        if (!m_planar_r_valid) {
            m_planar_r_flat = m_kf->x().r_wi;
            m_planar_r_valid = true;
        }
        const double zref = (m_config.planar_lock_z > 0.0)
                                ? m_config.planar_lock_z : m_config.init_z;
        m_kf->updatePlanar(zref, m_planar_r_flat, m_config.planar_lock_roll_pitch);
    }

    if (m_ground_follow) {
        const auto &xs = m_kf->x();
        // [通用] 只做坡度感知的 vz 软约束: 用世界系地面法向把 v.z 钉到
        //   vz = -(n_x v_x + n_y v_y)/n_z
        // 平地 vz≈0, 坡道 vz=速度×坡度. 不做任何 z 锚定/平地假设, 因此
        // 多层地面/1m 下坡会自然跟随; 地面法向只随姿态变化, 不随 z 漂移.
        if (m_ground_valid && m_ground_normal.z() > 0.85) {
            const double nz = m_ground_normal.z();
            const double vz = std::max(-1.0, std::min(1.0,
                -(m_ground_normal.x() * xs.v.x() +
                  m_ground_normal.y() * xs.v.y()) / nz));
            m_kf->updateVerticalVelocity(vz, m_config.ground_vz_sigma);
        }
        m_kf->x().clampPhysical();
    }
    else if (m_config.ground_tilt_only && m_ground_valid && m_ground_normal.z() > 0.85) {
        // [开关] ground_follow_z=false 时是否仍用地面法向约束 roll/pitch
        m_kf->updateTilt(m_ground_normal, 0.02);
        m_kf->x().clampPhysical();
    }

    // [新增] 平地 z 安全边界: 现场基本平地, |z| 超过 flat_z_max 直接拉回并清零 v.z.
    if (m_config.flat_z_max > 0.0) {
        auto &xs = m_kf->x();
        if (std::fabs(xs.t_wi.z()) > m_config.flat_z_max) {
            xs.t_wi.z() = std::copysign(m_config.flat_z_max, xs.t_wi.z());
            xs.v.z() = 0.0;
        }
    }

    // 轮式 odom 紧耦合 (每帧, 和 IMU 一样): 用"上一帧->本帧"的位姿增量
    //   Δp_ekf ≡ Δp_odom   (旋到世界系后可标定尺度)
    //   Δyaw_ekf ≡ Δyaw_odom
    // 不用 twist (它是位姿微分出来的, 50Hz 抖 ±8deg/s), 也不用窗口
    // (窗口会把 10Hz 的约束降成 1Hz, 打不过 10Hz 的雷达更新).
    if (m_odom_fuse && m_odom_prior) {
        const double t = package.cloud_end_time;
        const auto &xs = m_kf->x();
        const double yaw_ekf = std::atan2(xs.r_wi(1, 0), xs.r_wi(0, 0));
        const V2D p_ekf(xs.t_wi.x(), xs.t_wi.y());
        if (!m_pos_init) {
            m_pos_init = true;
            m_odom_t_prev = t;
            m_odom_pos_prev = V2D(m_odom_pos_x, m_odom_pos_y);
            m_ekf_pos_prev = p_ekf;
            m_odom_yaw_prev = m_odom_yaw_abs;
            m_ekf_yaw_prev = yaw_ekf;
        } else {
            const double dt = t - m_odom_t_prev;
            if (dt > 1e-3 && dt < 1.0) {
                // 两系 yaw 偏置 (每帧重估, 跟随缓慢漂移)
                const double psi = std::atan2(std::sin(yaw_ekf - m_odom_yaw_abs),
                                              std::cos(yaw_ekf - m_odom_yaw_abs));
                const double dpsi = std::atan2(
                    std::sin(m_odom_yaw_abs - m_odom_yaw_prev),
                    std::cos(m_odom_yaw_abs - m_odom_yaw_prev));
                const V2D d_raw(m_odom_pos_x - m_odom_pos_prev.x(),
                                m_odom_pos_y - m_odom_pos_prev.y());
                // odom 源可能比雷达慢 (如 /laser_odom 6Hz vs 雷达 10Hz):
                // 位姿没变就跳过本帧, 否则会被误当成"这一帧没有位移"而把位姿钉住.
                if (d_raw.norm() > 1e-9 || std::fabs(dpsi) > 1e-12) {
                    const double c = std::cos(psi), s = std::sin(psi);
                    const double ds = m_config.odom_calib_dist_scale;
                    const V2D d_meas(ds * (c * d_raw.x() - s * d_raw.y()),
                                     ds * (s * d_raw.x() + c * d_raw.y()));
                    m_kf->updateOdomPos(d_meas, m_ekf_pos_prev,
                                        m_config.odom_sigma_pos,
                                        m_config.odom_sigma_pos_p_floor);
                    m_kf->updateYawDelta(dpsi * m_config.odom_calib_yaw_scale,
                                         m_ekf_yaw_prev, m_config.odom_sigma_yaw,
                                         m_config.odom_sigma_yaw_p_floor);
                    static int fuse_log = 0;
                    if (++fuse_log % 100 == 0) {
                        const V2D d_ekf(m_kf->x().t_wi.x() - m_ekf_pos_prev.x(),
                                        m_kf->x().t_wi.y() - m_ekf_pos_prev.y());
                        std::cout << "[FLIO2] odom fuse |d_odom|=" << d_meas.norm()
                                  << " |d_ekf|=" << d_ekf.norm()
                                  << " dyaw=" << dpsi * 180.0 / M_PI
                                  << " dt=" << dt << std::endl;
                    }
                }
            }
            m_odom_t_prev = t;
            m_odom_pos_prev = V2D(m_odom_pos_x, m_odom_pos_y);
            m_odom_yaw_prev = m_odom_yaw_abs;
            m_ekf_pos_prev = V2D(m_kf->x().t_wi.x(), m_kf->x().t_wi.y());
            m_ekf_yaw_prev = std::atan2(m_kf->x().r_wi(1, 0), m_kf->x().r_wi(0, 0));
        }
    }

    // 轮速速度观测 (2026-12-04, 每帧; odom_velocity_sigma>0 且有轮速先验): 里程计位姿在窗口内
    // 差分出的车体速度, 旋到世界系后作为水平速度的 2 维量测; 车停时是零速观测 (ZUPT).
    // 速度原本没有任何量测: 激光只观测位姿, 上面的 fuse 只约束位置/转角增量. 电梯里 (有效点
    // 50~100, yaw 退化) 速度被激光更新带偏到 1 m/s 以上没人拉回, 车静止位姿 4 s 滑了 1.0 m,
    // 去畸变也用了这个错速度 (remap_20261203 逐帧日志). 与位置融合同一个 yaw 对齐:
    // v_world = R(yaw_ekf)·v_body = R(yaw_ekf - yaw_odom)·R(yaw_odom)·v_body.
    if (m_config.odom_velocity_sigma > 0.0 && m_odom_prior) {
        V2D v_meas = V2D::Zero();
        double sigma = 0.0;
        const double yaw_ekf = std::atan2(m_kf->x().r_wi(1, 0), m_kf->x().r_wi(0, 0));
        if (m_wheel_vel.push(m_odom_time > 0.0 ? m_odom_time : package.cloud_end_time,
                             V2D(m_odom_pos_x, m_odom_pos_y), m_odom_yaw_abs, yaw_ekf,
                             v_meas, sigma)) {
            m_kf->updateHorizontalVelocity(v_meas, sigma, m_config.odom_velocity_p_floor);
        }
    }

    // [诊断] 逐帧日志 (mapping.frontend.trace_frames): 每帧一行, 角度单位 deg.
    //   pre = IMU 传播到帧尾 (LiDAR 更新前)   upd = LiDAR 更新之后 (含门限回滚)
    //   fin = 轮速/地面等约束全部施加之后     odo = 本帧使用的轮速里程计位姿与速度
    //   rot = LiDAR 信息矩阵旋转块的 λmin/λmax (几何可观测性), wy = 最弱方向的竖直轴分量
    //   res = 有效点到面平均残差 (m)
    if (m_config.trace_frames) {
        auto yawDeg = [](const M3D &R) { return std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI; };
        const State &fin = m_kf->x();
        const M21D P_now = m_kf->P();   // (诊断快照)
        // ROS 时间 ~1.8e9, cout 默认 6 位有效数字会把它打成 1.79631e+09 (所有帧一个值), 必须定点输出
        char tbuf[32];
        std::snprintf(tbuf, sizeof(tbuf), "%.3f", package.cloud_end_time);
        std::cout << "[MAPTR] F t=" << tbuf
                  << " eff=" << m_trace_eff << "/" << m_trace_size
                  << " valid=" << (m_trace_valid ? 1 : 0)
                  << " rej=" << (trace_rejected ? 1 : 0)
                  << " res=" << m_trace_res
                  << " rot=" << m_kf->lastRotRatio()
                  << " wy=" << m_kf->lastWeakYaw()
                  << " pre=" << before.t_wi.x() << "," << before.t_wi.y() << "," << yawDeg(before.r_wi)
                  << "," << before.v.x() << "," << before.v.y()
                  << " upd=" << after_upd.t_wi.x() << "," << after_upd.t_wi.y() << ","
                  << yawDeg(after_upd.r_wi) << "," << after_upd.v.x() << "," << after_upd.v.y()
                  << "," << after_upd.bg.z()
                  << " fin=" << fin.t_wi.x() << "," << fin.t_wi.y() << "," << yawDeg(fin.r_wi)
                  << "," << fin.v.x() << "," << fin.v.y() << "," << fin.bg.z()
                  << " odo=" << m_odom_pos_x << "," << m_odom_pos_y << "," << m_odom_yaw_abs * 180.0 / M_PI
                  << "," << m_odom_v_fwd << "," << m_odom_yaw_rate * 180.0 / M_PI
                  // P = 更新后协方差对角元 (世界系 x,y,z 位置方差; x,y,z 速度方差), 一致性核对用
                  << " P=" << P_now(3, 3) << "," << P_now(4, 4) << "," << P_now(5, 5)
                  << "," << P_now(12, 12) << "," << P_now(13, 13) << "," << P_now(14, 14)
                  << std::endl;
    }

    m_last_cloud_end = package.cloud_end_time;
    incrCloudMap();
}

double LidarProcessor::robustWeight(double residual) const
{
    double w = 1.0;
    if (m_config.robust_scale > 0.0)
    {
        const double s2 = m_config.robust_scale * m_config.robust_scale;
        if (m_config.robust_kernel == "tukey")
        {
            const double ratio = residual * residual / s2;
            if (ratio >= 1.0)
                w = 0.0;
            else
            {
                const double t = 1.0 - ratio;
                w = t * t;
            }
        }
        else if (m_config.robust_kernel == "cauchy")
        {
            w = 1.0 / (1.0 + residual * residual / s2);
        }
        else if (m_config.robust_kernel == "huber")
        {
            const double a = std::fabs(residual);
            w = (a <= m_config.robust_scale) ? 1.0 : m_config.robust_scale / a;
        }
    }
    if (m_config.robust_floor > 0.0)
        w = std::max(w, m_config.robust_floor);
    return w;
}

void LidarProcessor::updateLossFunc(State &state, SharedState &share_data)
{
    m_trace_valid = true;   // [诊断] 本帧是否产生有效的 LiDAR 约束 (见 process 末尾的逐帧日志)
    share_data.chi2 = 0.0;  // [D2] 本次线性化点上的加权威残差平方和 (与 H/b 同一次求值)
    share_data.rows = 0;
    int size = m_cloud_down_lidar->size();
#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < size; i++)
    {
        PointType &point_body = m_cloud_down_lidar->points[i];
        PointType &point_world = m_cloud_down_world->points[i];
        Eigen::Vector3d point_body_vec(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d point_world_vec = state.r_wi * (state.r_il * point_body_vec + state.t_il) + state.t_wi;
        point_world.x = point_world_vec(0);
        point_world.y = point_world_vec(1);
        point_world.z = point_world_vec(2);
        point_world.intensity = point_body.intensity;
        m_point_residual[i] = 0.0;
        m_point_planar[i] = 0;
        std::vector<float> point_sq_dist(m_config.near_search_num);
        auto &points_near = m_nearest_points[i];
        m_ikdtree->Nearest_Search(point_world, m_config.near_search_num, points_near, point_sq_dist);
        const double near_thr = m_config.enable_genz_weight
                                    ? m_config.genz_near_dist_sq : 5.0;
        if (points_near.size() >= static_cast<size_t>(m_config.near_search_num) &&
            point_sq_dist[m_config.near_search_num - 1] <= near_thr)
            m_point_selected_flag[i] = true;
        else
            m_point_selected_flag[i] = false;
        if (!m_point_selected_flag[i])
            continue;

        if (!m_config.enable_genz_weight)
        {
            // ---- 原 FAST-LIO 路径: 平面拟合 + s>0.9 门限 (+ 现有鲁棒核) ----
            m_point_selected_flag[i] = false;
            Eigen::Vector4d pabcd;
            if (esti_plane(points_near, 0.1, pabcd))
            {
                double pd2 = pabcd(0) * point_world_vec(0) + pabcd(1) * point_world_vec(1) + pabcd(2) * point_world_vec(2) + pabcd(3);
                m_point_residual[i] = pd2;
                double s = 1 - 0.9 * std::fabs(pd2) / std::sqrt(point_body_vec.norm());
                if (s > 0.9)
                {
                    m_point_selected_flag[i] = true;
                    m_point_planar[i] = 1;
                    m_norm_vec->points[i].x = pabcd(0);
                    m_norm_vec->points[i].y = pabcd(1);
                    m_norm_vec->points[i].z = pabcd(2);
                    m_norm_vec->points[i].intensity = pd2;
                    m_robust_weight[i] = robustWeight(pd2);
                }
            }
            continue;
        }

        // ---- GenZ-ICP: 邻域协方差 -> planarity -> 平面/非平面 ----
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        for (const auto &p : points_near) centroid += Eigen::Vector3d(p.x, p.y, p.z);
        centroid /= static_cast<double>(points_near.size());
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto &p : points_near)
        {
            Eigen::Vector3d d = Eigen::Vector3d(p.x, p.y, p.z) - centroid;
            cov += d * d.transpose();
        }
        cov /= static_cast<double>(points_near.size());
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        if (es.info() != Eigen::Success) { m_point_selected_flag[i] = false; continue; }
        const double l1 = es.eigenvalues()(2);
        const double l2 = es.eigenvalues()(1);
        const double l3 = es.eigenvalues()(0);
        const double planarity = l3 / (l1 + l2 + l3 + 1e-12);
        const Eigen::Vector3d nearest(points_near[0].x, points_near[0].y, points_near[0].z);

        if (planarity < m_config.genz_planarity_threshold)
        {
            Eigen::Vector3d normal = es.eigenvectors().col(0).normalized();
            double pd2 = normal.dot(point_world_vec - nearest);
            double s_ratio = 1 - 0.9 * std::fabs(pd2) / std::max(1e-6, point_body_vec.norm());
            if (s_ratio > 0.9)
            {
                m_point_planar[i] = 1;
                m_norm_vec->points[i].x = normal(0);
                m_norm_vec->points[i].y = normal(1);
                m_norm_vec->points[i].z = normal(2);
                m_norm_vec->points[i].intensity = pd2;
                m_point_residual[i] = pd2;
            }
            else
            {
                // 平面结构但距离超限 -> 降级为 point-to-point
                m_point_planar[i] = 0;
                Eigen::Vector3d dir = point_world_vec - nearest;
                double dist = std::max(1e-6, dir.norm());
                m_norm_vec->points[i].x = dir.x() / dist;
                m_norm_vec->points[i].y = dir.y() / dist;
                m_norm_vec->points[i].z = dir.z() / dist;
                m_norm_vec->points[i].intensity = dist;
                m_point_residual[i] = dist;
            }
        }
        else
        {
            m_point_planar[i] = 0;
            Eigen::Vector3d dir = point_world_vec - nearest;
            double dist = std::max(1e-6, dir.norm());
            m_norm_vec->points[i].x = dir.x() / dist;
            m_norm_vec->points[i].y = dir.y() / dist;
            m_norm_vec->points[i].z = dir.z() / dist;
            m_norm_vec->points[i].intensity = dist;
            m_point_residual[i] = dist;
        }
    }

    // 轮速一致性门控: LIO 短窗口位移远超轮速 -> 本帧不更新 (只保留 IMU 预测).
    if (!m_odom_consistency_ok) {
        share_data.valid = false;
        m_trace_valid = false;
        return;
    }

    int effect_feat_num = 0;
    int planar_count = 0;
    for (int i = 0; i < size; i++)
    {
        if (!m_point_selected_flag[i])
            continue;
        m_effect_cloud_lidar->points[effect_feat_num] = m_cloud_down_lidar->points[i];
        m_effect_norm_vec->points[effect_feat_num] = m_norm_vec->points[i];
        m_effect_weight[effect_feat_num] = m_robust_weight[i];
        m_effect_planar[effect_feat_num] = m_point_planar[i];
        if (!m_point_planar[i])
        {
            const auto &pn = m_nearest_points[i][0];
            m_effect_nearest->points[effect_feat_num].x = pn.x;
            m_effect_nearest->points[effect_feat_num].y = pn.y;
            m_effect_nearest->points[effect_feat_num].z = pn.z;
        }
        if (m_point_planar[i]) planar_count++;
        effect_feat_num++;
    }
    // [诊断] 逐帧日志 (trace_frames) 用: 有效点数与平均残差, 以最后一次迭代为准.
    m_trace_eff = effect_feat_num;
    m_trace_size = size;
    {
        double rsum = 0.0;
        for (int i = 0; i < size; ++i)
            if (m_point_selected_flag[i]) rsum += std::fabs(m_point_residual[i]);
        m_trace_res = effect_feat_num > 0 ? rsum / effect_feat_num : -1.0;
    }
    // 诊断: 有效点数 + IEKF 状态, 每 ~1s 一行.
    {
        static int diag_cnt = 0;
        if (++diag_cnt % 50 == 0) {
            const State &xs = m_kf->x();
            const M3D &Rw = xs.r_wi;
            const double yaw_d   = std::atan2(Rw(1, 0), Rw(0, 0)) * 180.0 / M_PI;
            const double pitch_d = std::asin(std::max(-1.0, std::min(1.0, -Rw(2, 0)))) * 180.0 / M_PI;
            const double roll_d  = std::atan2(Rw(2, 1), Rw(2, 2)) * 180.0 / M_PI;
            std::cout << "[FLIO2] eff=" << effect_feat_num << "/" << size
                      << " planar=" << planar_count
                      << " min=" << m_config.min_effective_points
                      << " v=" << xs.v.transpose()
                      << " bg=" << xs.bg.transpose()
                      << " ba=" << xs.ba.transpose()
                      << " t=" << xs.t_wi.transpose()
                      << " rpy_deg=" << roll_d << " " << pitch_d << " " << yaw_d
                      << std::endl;
        }
    }
    if (effect_feat_num < m_config.min_effective_points)
    {
        share_data.valid = false;
        m_trace_valid = false;
        if (effect_feat_num == 0)
            std::cerr << "NO Effective Points!" << std::endl;
        return;
    }
    // [开关] 退化跳过 (默认关 = 官方语义): 有效点过少或占比过低时,
    // 本帧不更新 LiDAR (只走 IMU 预测), 避免近秩亏 H 把位姿拉偏.
    if (m_config.degenerate_skip)
    {
        const double ratio = size > 0 ? static_cast<double>(effect_feat_num) / size : 0.0;
        const bool few = effect_feat_num < m_config.degenerate_min_effective_points;
        const bool low_ratio = ratio < m_config.degenerate_ratio;
        if (few || low_ratio) {
            ++m_degenerate_count;
            share_data.valid = false;
            m_trace_valid = false;
            static int deg_log = 0;
            if (++deg_log % 20 == 0) {
                std::cout << "[FLIO2] degenerate skip eff=" << effect_feat_num
                          << " (" << ratio * 100.0 << "%) consecutive="
                          << m_degenerate_count << std::endl;
            }
            return;
        }
    }
    m_degenerate_count = 0;
    share_data.valid = true;
    share_data.H.setZero();
    share_data.b.setZero();

    const double alpha = static_cast<double>(planar_count) / static_cast<double>(effect_feat_num);
    const double sqrt_alpha = std::sqrt(alpha);
    const double sqrt_one_minus_alpha = std::sqrt(std::max(0.0, 1.0 - alpha));
    const double k2 = m_config.genz_kernel * m_config.genz_kernel;
    auto geman = [&](double r2) { return k2 / ((k2 + r2) * (k2 + r2)); };

    if (!m_config.enable_genz_weight)
    {
        // 原路径: 单行 point-to-plane
        Eigen::Matrix<double, 1, 12> J;
        for (int i = 0; i < effect_feat_num; i++)
        {
            J.setZero();
            const PointType &laser_p = m_effect_cloud_lidar->points[i];
            const PointType &norm_p = m_effect_norm_vec->points[i];
            Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);
            Eigen::Matrix<double, 1, 3> B = -norm_vec.transpose() * state.r_wi * Sophus::SO3d::hat(state.r_il * laser_p_vec + state.t_il);
            J.block<1, 3>(0, 0) = B;
            J.block<1, 3>(0, 3) = norm_vec.transpose();
            if (m_config.esti_il)
            {
                Eigen::Matrix<double, 1, 3> C = -norm_vec.transpose() * state.r_wi * state.r_il * Sophus::SO3d::hat(laser_p_vec);
                Eigen::Matrix<double, 1, 3> D = norm_vec.transpose() * state.r_wi;
                J.block<1, 3>(0, 6) = C;
                J.block<1, 3>(0, 9) = D;
            }
            share_data.H += J.transpose() * m_config.lidar_cov_inv * m_effect_weight[i] * J;
            share_data.b += J.transpose() * m_config.lidar_cov_inv * m_effect_weight[i] * norm_p.intensity;
            share_data.chi2 += m_config.lidar_cov_inv * m_effect_weight[i] *
                                norm_p.intensity * norm_p.intensity;
            ++share_data.rows;
        }
        return;
    }

    // GenZ: 平面点 1 行 + 非平面点 3 行
    for (int i = 0; i < effect_feat_num; i++)
    {
        const PointType &laser_p = m_effect_cloud_lidar->points[i];
        Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
        if (m_effect_planar[i])
        {
            const PointType &norm_p = m_effect_norm_vec->points[i];
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);
            const double residual = norm_p.intensity;
            const double w = sqrt_alpha * std::sqrt(geman(residual * residual));
            Eigen::Matrix<double, 1, 12> J;
            J.setZero();
            Eigen::Matrix<double, 1, 3> B = -norm_vec.transpose() * state.r_wi * Sophus::SO3d::hat(state.r_il * laser_p_vec + state.t_il);
            J.block<1, 3>(0, 0) = B;
            J.block<1, 3>(0, 3) = norm_vec.transpose();
            if (m_config.esti_il)
            {
                Eigen::Matrix<double, 1, 3> C = -norm_vec.transpose() * state.r_wi * state.r_il * Sophus::SO3d::hat(laser_p_vec);
                Eigen::Matrix<double, 1, 3> D = norm_vec.transpose() * state.r_wi;
                J.block<1, 3>(0, 6) = C;
                J.block<1, 3>(0, 9) = D;
            }
            share_data.H += J.transpose() * m_config.lidar_cov_inv * w * J;
            share_data.b += J.transpose() * m_config.lidar_cov_inv * w * residual;
            share_data.chi2 += m_config.lidar_cov_inv * w * residual * residual;
            ++share_data.rows;
        }
        else
        {
            const auto &near_p = m_effect_nearest->points[i];
            Eigen::Vector3d src = state.r_wi * (state.r_il * laser_p_vec + state.t_il) + state.t_wi;
            Eigen::Vector3d tgt(near_p.x, near_p.y, near_p.z);
            Eigen::Vector3d r3 = src - tgt;
            const double w = sqrt_one_minus_alpha * std::sqrt(geman(r3.squaredNorm()));
            Eigen::Matrix<double, 3, 12> J3;
            J3.setZero();
            J3.block<3, 3>(0, 0) = -state.r_wi * Sophus::SO3d::hat(state.r_il * laser_p_vec + state.t_il);
            J3.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
            if (m_config.esti_il)
            {
                J3.block<3, 3>(0, 6) = -state.r_wi * state.r_il * Sophus::SO3d::hat(laser_p_vec);
                J3.block<3, 3>(0, 9) = state.r_wi;
            }
            share_data.H += J3.transpose() * m_config.lidar_cov_inv * w * J3;
            share_data.b += J3.transpose() * m_config.lidar_cov_inv * w * r3;
            share_data.chi2 += m_config.lidar_cov_inv * w * r3.squaredNorm();
            share_data.rows += 3;
        }
    }
}

CloudType::Ptr LidarProcessor::transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = r.cast<float>();
    transform.block<3, 1>(0, 3) = t.cast<float>();
    CloudType::Ptr ret(new CloudType);
    pcl::transformPointCloud(*inp, *ret, transform);
    return ret;
}