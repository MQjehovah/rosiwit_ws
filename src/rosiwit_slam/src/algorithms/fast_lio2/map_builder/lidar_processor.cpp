#include "lidar_processor.h"
#include <cstdio>
#include <limits>

LidarProcessor::LidarProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_ikdtree = std::make_shared<KD_TREE<PointType>>();
    m_ikdtree->set_downsample_param(m_config.map_resolution);
    m_cloud_down_lidar.reset(new CloudType);
    m_finite_cloud.reset(new CloudType);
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

    // 轮速量测 (mapping.odom_mode: fuse): 里程计位姿 -> 沿行进方向的速度标量 / 停车零速 (wheel_odometry.h)
    rosiwit_slam::WheelOdometry::Config wo;
    wo.min_span = m_config.odom_vel_min_span;
    wo.max_span = m_config.odom_vel_max_span;
    wo.stop_span = m_config.wheel_stop_span;
    wo.min_speed = m_config.wheel_min_speed;
    m_wheel_odometry.configure(wo);
    // [D2] 激光量测噪声按后验方差因子定标 (IESKF::update)
    m_kf->setScaleLidarNoiseByResiduals(m_config.scale_lidar_noise_by_residuals);
}

void LidarProcessor::pushWheelOdom(double t, const V3D &trans_odom, const M3D &rot_odom_imu) {
    // 里程计线程调用; process() 在跟踪线程读. 两个线程会并发进入, 这里加锁.
    std::lock_guard<std::mutex> lk(m_wheel_mu);
    m_wheel_odometry.push(t, trans_odom, rot_odom_imu);
}

void LidarProcessor::applyWheelOdometry(double t) {
    // 轮速量测 (mapping.odom_mode: fuse): 每帧在激光更新**之后**、入图之前施加 (process 里的顺序).
    // 为什么不是激光更新之前: 速度量测通过 P 的位置-速度协方差也会推位置. 放在激光更新前, 每帧位置
    // 先被往前推, 再被激光拉回到地图的沿轴结构上, 而地图正是按拉回后的位姿入图的 —— 回拉被记进地图,
    // 前推不被记, 长走廊里 (激光沿轴约束弱) 成了只朝后转的棘轮: 2026-12-05 回放 120-130s 位移比 0.81,
    // 130.3s 单帧沿车头回拉 -2.3 cm. 放到激光更新之后, 下一帧的先验与地图一致, 新息无偏 (同一段 0.94,
    // 30-50s 的 0.93/0.96 也消失). IMU 传播 0.1s 的位置误差只有毫米级, 激光更新不需要轮速来改善初值.
    // 没有轮速数据时不出任何量测.
    m_trace_wheel_kind = 0;
    m_trace_wheel_speed = 0.0;
    if (!m_config.odom_fuse ||
        (m_config.wheel_speed_sigma <= 0.0 && m_config.wheel_zero_sigma <= 0.0)) {
        return;
    }
    rosiwit_slam::WheelOdometry::Observation obs;
    {
        std::lock_guard<std::mutex> lk(m_wheel_mu);
        obs = m_wheel_odometry.at(t);
    }
    if (obs.kind == rosiwit_slam::WheelOdometry::Kind::Stopped && m_config.wheel_zero_sigma > 0.0) {
        m_kf->updateHorizontalVelocityZero(m_config.wheel_zero_sigma);
        m_trace_wheel_kind = 1;
    } else if (obs.kind == rosiwit_slam::WheelOdometry::Kind::Speed && m_config.wheel_speed_sigma > 0.0) {
        m_kf->updateSpeedAlong(obs.dir_imu, obs.speed, m_config.wheel_speed_sigma);
        m_trace_wheel_kind = 2;
        m_trace_wheel_speed = obs.speed;
    }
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

void LidarProcessor::applyGround(const CloudType::Ptr &cloud)
{
    const State &xs = m_kf->x();
    m_ground_result = GroundEstimator::Result();
    m_ground_valid = false;
    // 在世界系 (重力对齐) 里估计脚下地面: 法向与位姿平移、与地图都无关.
    if (!m_ground_estimator.estimate(cloud, xs.r_wi * xs.r_il, xs.t_wi + xs.r_wi * xs.t_il, xs.t_wi, m_config,
                                     m_ground_result))
        return;   // 这一帧看不到足够的地: 没有量测
    m_ground_valid = true;
    m_ground_normal = m_ground_result.normal_w;
    // 运动学约束: 传感器沿地面平行移动, n·v = 0. 平地即 v.z ≈ 0, 坡道自动是 v·tan(坡度); 与位姿平移、与地图
    // 都无关, 没有会积累的参考量. 开/关的实测代价见 Config::planar_mode 上方的记录.
    // (试过"地面高度参考 + 沿坡度积分"的 z 量测: 参考一圈下来积累 0.28 m 误差, 持续残差通过 P 的交叉项
    //  给速度注入偏差, none 模式直接卡住 —— 2026-12-07 实测, 已放弃.)
    m_kf->updateFloorVelocity(m_ground_normal, m_config.ground_vz_sigma);

    // 诊断: 每 100 帧一行 (trace_frames 时每 10 帧)
    static int g_log = 0;
    if (++g_log % 100 == 0 || (m_config.trace_frames && g_log % 10 == 0)) {
        const GroundEstimator::Result &g = m_ground_result;
        std::cout << "[FLIO2] ground n_inl=" << g.n_inliers << " sec=" << g.n_sectors << " rms=" << g.rms
                  << " slope_deg=" << std::acos(std::min(1.0, m_ground_normal.z())) * 180.0 / M_PI
                  << " height=" << g.height << " v.n=" << m_ground_normal.dot(xs.v) << std::endl;
    }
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
    m_trace_dumped = false;   // [诊断] 逐点落盘每帧只做第一次求值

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
    // 2026-12-08: 每帧 new 一个 12k 点的 cloud 是纯开销, 改成员复用 (clear 保留容量)。
    CloudType::Ptr &finite = m_finite_cloud;
    finite->clear();
    if (package.cloud) {
        if (finite->points.capacity() < package.cloud->size()) finite->points.reserve(package.cloud->size());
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
        if (m_p2p_spacing.size() != n)
            m_p2p_spacing.assign(n, 0.0f);
        if (m_effect_spacing.size() != n)
            m_effect_spacing.resize(n, 0.0f);
        if (m_point_selected_flag.size() != n)
            m_point_selected_flag.resize(n, 0);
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

    // 轮速量测在激光更新之后、入图之前施加 (顺序的原因见 applyWheelOdometry)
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
        // 单帧门限 (固定值, 与轮速无关: 这里不再用轮速去卡激光更新).
        const double kMaxDv = 2.0;   // m/s
        const double kMaxDt = 0.5;   // m
        const double kMaxDr = 0.35;  // rad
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
    // 轮速量测: 激光更新之后、入图之前 (顺序的原因见 applyWheelOdometry)
    applyWheelOdometry(package.cloud_end_time);

    // 坡道感知的垂直速度软先验: 轮速沿车体 x, 世界 z 分量 = R(2,0)*v_fwd.
    // 没有这个约束时, IMU z 零偏会以 0.8m/s 上限把 z 积分到 -100;
    // 有了它, 平地 v.z≈0, 坡道 v.z≈speed*sin(pitch), 坡度仍然保留.
    // 地面 3-DoF 量测: roll/pitch 由地面法向约束, z 由地面高度约束.
    // 不再直接写状态, 也不再积分 vz; 地面丢失时只用很松的 z 先验兜底.
    // 地面/姿态约束 mapping.frontend.planar.mode (2026-12-10; 键名与定位的 localization.planar.* 一致):
    //   lock_zrp:     锁 z + roll/pitch, 保留 yaw。首帧姿态作为平地参考, 之后每帧把 IMU body 的世界 z
    //                 固定到 planar.z + planar.sensor_height (footprint 在 planar.z, 地面在 z=0)。
    //                 平地假设, 坡道会压平。
    //   ground_plane: 见下面的地面量测 (n·v = 0)。
    //   none:         两者都不做。
    if (m_config.planar_mode == "lock_zrp") {
        if (!m_planar_r_valid) {
            m_planar_r_flat = m_kf->x().r_wi;
            m_planar_r_valid = true;
        }
        m_kf->updatePlanar(planarBodyZ(m_config), m_planar_r_flat, /*lock_roll_pitch=*/true);
    }

    // 地面量测 (设计文档 D7): 激光更新、轮速之后, 入图之前 —— 与轮速量测同一个位置, 入图的点用的是
    // 施加过全部量测的位姿.
    if (m_config.planar_mode == "ground_plane")
        applyGround(package.cloud);

    // [新增] 平地 z 安全边界: 现场基本平地, |z| 超过 flat_z_max 直接拉回并清零 v.z.
    if (m_config.flat_z_max > 0.0) {
        auto &xs = m_kf->x();
        if (std::fabs(xs.t_wi.z()) > m_config.flat_z_max) {
            xs.t_wi.z() = std::copysign(m_config.flat_z_max, xs.t_wi.z());
            xs.v.z() = 0.0;
        }
    }


    // [诊断] 逐帧日志 (mapping.frontend.trace_frames): 每帧一行, 角度单位 deg.
    //   pre = LiDAR 更新之前 (IMU 传播的结果)  upd = LiDAR 更新之后 (含门限回滚)
    //   fin = 轮速量测与地面等约束全部施加之后  w = 本帧轮速量测 (0 无, 1 停车零速, 2 速度 + 速度大小)
    //   rot = LiDAR 信息矩阵旋转块的 λmin/λmax (几何可观测性), wy = 最弱方向的竖直轴分量
    //   res = 有效点到面平均残差 (m)
    if (m_config.trace_frames) {
        auto yawDeg = [](const M3D &R) { return std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI; };
        auto pitchDeg = [](const M3D &R) { return std::asin(std::max(-1.0, std::min(1.0, -R(2, 0)))) * 180.0 / M_PI; };
        auto rollDeg = [](const M3D &R) { return std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI; };
        const State &fin = m_kf->x();
        const M21D P_now = m_kf->P();   // (诊断快照)
        const M3D TI = m_kf->lastLidarTransInfo();
        const double inv = (m_config.lidar_cov_inv > 0.0) ? m_config.lidar_cov_inv : 1.0;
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
                  << " w=" << m_trace_wheel_kind << "," << m_trace_wheel_speed
                  // P = 更新后协方差对角元 (世界系 x,y,z 位置方差; x,y,z 速度方差), 一致性核对用
                  << " P=" << P_now(3, 3) << "," << P_now(4, 4) << "," << P_now(5, 5)
                  << "," << P_now(12, 12) << "," << P_now(13, 13) << "," << P_now(14, 14)
                  // TI = LiDAR 信息矩阵平移块 (世界系 xx,xy,xz,yy,yz,zz) 换算成"有效点数" (除以 lidar_cov_inv)
                  // Ppre = LiDAR 更新前的先验协方差 (IMU 传播后, 未含轮速量测): 位置水平块 xx,xy,yy 与速度水平块 xx,xy,yy
                  << " TI=" << TI(0, 0) / inv << "," << TI(0, 1) / inv << "," << TI(0, 2) / inv
                  << "," << TI(1, 1) / inv << "," << TI(1, 2) / inv << "," << TI(2, 2) / inv
                  << " Ppre=" << P_before(3, 3) << "," << P_before(3, 4) << "," << P_before(4, 4)
                  << "," << P_before(12, 12) << "," << P_before(12, 13) << "," << P_before(13, 13)
                  // PT = 点到面/点到点 点数; I = 两者各自沿车头的信息量 (不含 lidar_cov_inv);
                  // D = 两者各自"想要"的沿车头位移 (cm, = -rhs/info, 最后一次线性化点上)
                  << " PT=" << m_trace_n_planar << "," << m_trace_n_p2p
                  << " I=" << m_trace_info_planar << "," << m_trace_info_p2p
                  << " D=" << (m_trace_info_planar > 1e-12 ? -100.0 * m_trace_rhs_planar / m_trace_info_planar : 0.0)
                  << "," << (m_trace_info_p2p > 1e-12 ? -100.0 * m_trace_rhs_p2p / m_trace_info_p2p : 0.0)
                  // Z = 竖直方向 (世界系 z) 点到面/点到点 各自的信息量与"想要"的 z 位移 (cm)
                  << " Z=" << m_trace_info_planar_z << "," << m_trace_info_p2p_z
                  << "," << (m_trace_info_planar_z > 1e-12 ? -100.0 * m_trace_rhs_planar_z / m_trace_info_planar_z : 0.0)
                  << "," << (m_trace_info_p2p_z > 1e-12 ? -100.0 * m_trace_rhs_p2p_z / m_trace_info_p2p_z : 0.0)
                  // A = 竖直通道: z / v.z / ba.z 在 LiDAR 更新前后 (pre, upd), 以及 pitch/roll (deg) 更新前后
                  << " A=" << before.t_wi.z() << "," << after_upd.t_wi.z()
                  << "," << before.v.z() << "," << after_upd.v.z()
                  << "," << after_upd.ba.z()
                  << "," << pitchDeg(before.r_wi) << "," << pitchDeg(after_upd.r_wi)
                  << "," << rollDeg(before.r_wi) << "," << rollDeg(after_upd.r_wi)
                  // S = [D2] 方差因子 (激光信息整体按 1/S 缩放)
                  << " S=" << m_kf->lastNoiseScale()
                  // G = 地面量测: 本帧地面是否有效, 内点数, 离地高度, 法向 z 分量
                  << " G=" << (m_ground_valid ? 1 : 0) << "," << m_ground_result.n_inliers
                  << "," << m_ground_result.height << "," << m_ground_normal.z()
                  << std::endl;
    }

    incrCloudMap();
}

namespace {
// 地图离散化尺度 (GenZ-LIO §V-D 的 σ_disc 用): 一个查询点的地图邻居两两之间最短间距的平均.
// "最近的地图点"与扫描点不是同一个物理点, 这个间距决定点到点残差里有多少是地图采样而不是测距误差.
// 只有 1 个邻居时间距未知, 退回地图体素尺寸 (一个体素只留一个点时的间距上界).
template <typename PointVecT>
double neighborSpacing(const PointVecT &pts, double fallback)
{
    if (pts.size() < 2) return fallback;
    double sum = 0.0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        double dmin = std::numeric_limits<double>::max();
        for (size_t j = 0; j < pts.size(); ++j)
        {
            if (i == j) continue;
            const double d = std::sqrt(sq_dist(pts[i], pts[j]));
            if (d < dmin) dmin = d;
        }
        sum += dmin;
    }
    return sum / static_cast<double>(pts.size());
}
}  // namespace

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
    // [诊断] 车头方向 (世界系水平单位向量): 雷达系 -y, 与逐帧日志里 parse_trace 的约定一致
    const bool tr_on = m_config.trace_frames;
    const bool dump_now = tr_on && m_frame_idx % 10 == 0 && !m_trace_dumped;   // [诊断] 本帧是否落盘逐点信息
    V3D tr_h = V3D::Zero();
    if (tr_on) {
        // 车头 = 与 IMU x 轴 (雷达 x 轴, 水平) 垂直的水平方向; 与 parse_trace 的 yaw-90deg 同一约定
        const V3D hb(state.r_wi(1, 0), -state.r_wi(0, 0), 0.0);
        const double hn = hb.norm();
        if (hn > 1e-6) tr_h = hb / hn;
    }
    m_trace_n_planar = m_trace_n_p2p = 0;
    m_trace_info_planar = m_trace_info_p2p = m_trace_rhs_planar = m_trace_rhs_p2p = 0.0;
    m_trace_info_planar_z = m_trace_info_p2p_z = m_trace_rhs_planar_z = m_trace_rhs_p2p_z = 0.0;
    int size = m_cloud_down_lidar->size();
    int diag_pc_n = 0;   // [诊断] 每 10 帧落盘的点到点点数上限 (见下面的 [MAPTR] PC)
    // 2026-12-08: 同一帧的第 2..N 轮迭代复用第 0 轮的对应关系 (kNN 邻居 / 平面度 / 选点),
    // 只按当前位姿重算残差。迭代之间状态只差几毫米, 重做搜索+特征分解是纯浪费
    // (14003AO3 回放: 前端单帧 ~107ms 的最大单项)。
    const bool reuse_corr = m_config.reuse_correspondences && share_data.iter_num > 0;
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
        if (reuse_corr)
        {
            // 选点/法向/最近地图点都沿用第 0 轮; 残差按当前位姿重算。
            if (!m_point_selected_flag[i] || m_nearest_points[i].empty()) continue;
            const auto &nn = m_nearest_points[i][0];
            const Eigen::Vector3d nearest(nn.x, nn.y, nn.z);
            if (m_point_planar[i])
            {
                const Eigen::Vector3d n(m_norm_vec->points[i].x, m_norm_vec->points[i].y,
                                        m_norm_vec->points[i].z);
                const double pd2 = n.dot(point_world_vec - nearest);
                m_norm_vec->points[i].intensity = pd2;
                m_point_residual[i] = pd2;
                if (!m_config.enable_genz_weight) m_robust_weight[i] = robustWeight(pd2);
            }
            else
            {
                const Eigen::Vector3d dir = point_world_vec - nearest;
                const double dist = std::max(1e-6, dir.norm());
                m_norm_vec->points[i].x = dir.x() / dist;
                m_norm_vec->points[i].y = dir.y() / dist;
                m_norm_vec->points[i].z = dir.z() / dist;
                m_norm_vec->points[i].intensity = dist;
                m_point_residual[i] = dist;
                if (!m_config.enable_genz_weight) m_robust_weight[i] = robustWeight(dist);
            }
            continue;
        }
        m_point_residual[i] = 0.0;
        m_point_planar[i] = 0;
        // 2026-12-08 性能: 这两个临时容器以前每点每次迭代都 malloc/free (5k 点 x 5 次迭代
        // = 2.5 万次/帧), 在 M_ARENA_MAX=2 下直接和前端抢 malloc 锁。改成 thread_local
        // 复用缓冲, 每线程只分配一次; near_pts 每点 clear 保留容量。
        static thread_local std::vector<float> point_sq_dist;
        point_sq_dist.resize(m_config.near_search_num);
        auto &points_near = m_nearest_points[i];
        m_ikdtree->Nearest_Search(point_world, m_config.near_search_num, points_near, point_sq_dist);
        const double near_thr = m_config.enable_genz_weight
                                    ? m_config.genz_near_dist_sq : 5.0;
        const bool enough_neighbors =
            points_near.size() >= static_cast<size_t>(m_config.near_search_num) &&
            point_sq_dist[m_config.near_search_num - 1] <= near_thr;
        if (!m_config.enable_genz_weight)
        {
            // ---- 原 FAST-LIO 路径: 平面拟合 + s>0.9 门限 (+ 现有鲁棒核) ----
            m_point_selected_flag[i] = false;
            if (!enough_neighbors) continue;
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

        // ---- GenZ (Lee et al., RA-L 2025, III-B): 邻域协方差 → 平面度 → 平面 (点到面) / 非平面 (点到点) ----
        // 邻居不足 (5 近邻里靠得够近的不足 5 个) 时法向估不准: 论文判为非平面, 走点到点, 不丢点.
        if (points_near.empty())
        {
            m_point_selected_flag[i] = false;
            continue;
        }
        const Eigen::Vector3d nearest(points_near[0].x, points_near[0].y, points_near[0].z);
        bool is_planar = false;
        Eigen::Vector3d normal = Eigen::Vector3d::Zero();
        double pd2 = 0.0;
        double diag_planarity = -1.0;
        if (enough_neighbors)
        {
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
            diag_planarity = planarity;
            normal = es.eigenvectors().col(0).normalized();
            pd2 = normal.dot(point_world_vec - nearest);
            // FAST-LIO 原有的离面距离门限 (|残差| < 距离/9): 超过说明这个法向不可信, 按非平面处理
            const double s_ratio = 1 - 0.9 * std::fabs(pd2) / std::max(1e-6, point_body_vec.norm());
            is_planar = planarity < m_config.genz_planarity_threshold && s_ratio > 0.9;
        }
        if (is_planar)
        {
            m_point_selected_flag[i] = true;
            m_point_planar[i] = 1;
            m_norm_vec->points[i].x = normal(0);
            m_norm_vec->points[i].y = normal(1);
            m_norm_vec->points[i].z = normal(2);
            m_norm_vec->points[i].intensity = pd2;
            m_point_residual[i] = pd2;
            continue;
        }
        // 非平面: 点到点兜底 (GenZ 自适应切换的一半, 不设开关). 至少要有一个够近的地图点
        // (与 GenZ-ICP 的最大对应距离同一个门限), 没有就丢点.
        if (point_sq_dist[0] > near_thr)
        {
            m_point_selected_flag[i] = false;
            continue;
        }
        m_point_selected_flag[i] = true;
        m_point_planar[i] = 0;
        {
            // 离散化尺度只看真正在近邻门限内的地图邻居 (ikd-tree 的 k 近邻不受距离限制, 远处的点不算)
            static thread_local PointVec near_pts;
            near_pts.clear();
            for (size_t k = 0; k < points_near.size() && k < point_sq_dist.size(); ++k)
            {
                if (point_sq_dist[k] <= near_thr) near_pts.push_back(points_near[k]);
            }
            m_p2p_spacing[i] = static_cast<float>(neighborSpacing(near_pts, m_config.map_resolution));
            // [诊断] 每 10 帧落盘本帧前 24 个点到点点的分类依据: 雷达系位置, 平面度, 到最近地图点的距离,
            // 门限内的邻居数, 邻居间距
            int diag_k = 0;
            if (dump_now)
            {
#ifdef MP_EN
#pragma omp atomic capture
                diag_k = ++diag_pc_n;
#else
                diag_k = ++diag_pc_n;
#endif
            }
            if (diag_k >= 1 && diag_k <= 24)
            {
                char buf[320];
                std::snprintf(buf, sizeof(buf), "[MAPTR] PC i=%ld k=%d b=%.2f,%.2f,%.2f pl=%.3f d=%.3f nn=%d sp=%.3f\n",
                              m_frame_idx, i, point_body_vec.x(), point_body_vec.y(), point_body_vec.z(),
                              diag_planarity, std::sqrt(point_sq_dist[0]), static_cast<int>(near_pts.size()),
                              m_p2p_spacing[i]);
#pragma omp critical
                std::cout << buf;
            }
        }
        {
            // [诊断] 法向槽位存 (残差方向, 距离), 供逐帧日志与入图时的残差统计使用
            Eigen::Vector3d dir = point_world_vec - nearest;
            double dist = std::max(1e-6, dir.norm());
            m_norm_vec->points[i].x = dir.x() / dist;
            m_norm_vec->points[i].y = dir.y() / dist;
            m_norm_vec->points[i].z = dir.z() / dist;
            m_norm_vec->points[i].intensity = dist;
            m_point_residual[i] = dist;
        }
    }

    if (!reuse_corr)
        m_knn_points += static_cast<unsigned long>(size);   // 诊断: 本轮为每个点做了 kNN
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
            m_effect_spacing[effect_feat_num] = m_p2p_spacing[i];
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

    // 两类残差的平衡靠各自的协方差 (GenZ-LIO §V-E, 卡尔曼滤波里的做法): 点到面每行 lidar_cov_inv·ρ(r²),
    // 点到点每行 1/R_po. 不再用 GenZ-ICP 里按点数比例的 α 权重 —— 那是纯激光里程计里两类残差同噪声时
    // 在最小二乘代价函数里做平衡的办法 (作者自己的 LIO 版本也已改为协方差加权).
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
            if (tr_on) {
                const double nh = norm_vec.dot(tr_h);
                m_trace_info_planar += m_effect_weight[i] * nh * nh;
                m_trace_rhs_planar += m_effect_weight[i] * nh * norm_p.intensity;
                ++m_trace_n_planar;
            }
            share_data.H += J.transpose() * m_config.lidar_cov_inv * m_effect_weight[i] * J;
            share_data.b += J.transpose() * m_config.lidar_cov_inv * m_effect_weight[i] * norm_p.intensity;
            share_data.chi2 += m_config.lidar_cov_inv * m_effect_weight[i] *
                                norm_p.intensity * norm_p.intensity;
            ++share_data.rows;
        }
        return;
    }

    // GenZ: 平面点 1 行点到面 + 非平面点 1 行点到点 (标量范数)
    for (int i = 0; i < effect_feat_num; i++)
    {
        const PointType &laser_p = m_effect_cloud_lidar->points[i];
        Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
        if (m_effect_planar[i])
        {
            const PointType &norm_p = m_effect_norm_vec->points[i];
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);
            const double residual = norm_p.intensity;
            // Geman-McClure 权重, k²/(k²+r²)²: 移植时的形状 (只去掉了此前多开的平方根). 官方 GenZ-ICP
            // (Registration.cpp:108-111) 是 k²/(k+r²)², 等价于这里的 k=sqrt(0.5); 实测 (2026-12-07, 同一二进制
            // A/B) 官方形状、sqrt、k=1/2、不用核都不行: 要么把 38 m 长、0.7% 的真实坡道压平 (官方形状还让
            // none 模式卡 4 段), 要么在平地漂出 0.3~0.9 m 的假平台. k=0.5 是唯一两者都对的选择 (设计文档 D6/6.1).
            const double w = geman(residual * residual);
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
            if (tr_on) {
                const double nh = norm_vec.dot(tr_h);
                m_trace_info_planar += w * nh * nh;
                m_trace_rhs_planar += w * nh * residual;
                ++m_trace_n_planar;
                m_trace_info_planar_z += w * norm_vec.z() * norm_vec.z();
                m_trace_rhs_planar_z += w * norm_vec.z() * residual;
            }
            share_data.H += J.transpose() * m_config.lidar_cov_inv * w * J;
            share_data.b += J.transpose() * m_config.lidar_cov_inv * w * residual;
            share_data.chi2 += m_config.lidar_cov_inv * w * residual * residual;
            ++share_data.rows;
        }
        else
        {
            // 点到点 (GenZ-LIO §V-D): 标量残差 z = ‖src − tgt‖, 雅可比 = uᵀ J₃ (u = 残差方向的单位向量),
            //   R_po = λ_po · (σ_norm + σ_disc)
            //   σ_norm = 扫描点与地图点两个测距噪声沿 u 的投影 (各向同性 σ² = 1/lidar_cov_inv, 共 2σ²)
            //   σ_disc = 地图离散化方差 = (邻居最短间距)²; 邻居越稀, "最近的地图点"离真实对应点越远
            //   λ_po = genz_p2p_cov_scale (论文默认 0.05, 补偿单条对应与多点拟合平面之间的协方差尺度差)
            const auto &near_p = m_effect_nearest->points[i];
            const Eigen::Vector3d src = state.r_wi * (state.r_il * laser_p_vec + state.t_il) + state.t_wi;
            const Eigen::Vector3d tgt(near_p.x, near_p.y, near_p.z);
            const Eigen::Vector3d r3 = src - tgt;
            const double residual = r3.norm();
            // 重合点没有残差方向 (0/0): 已对齐, 不提供修正信息 (GenZ-LIO: ‖z_po‖ < ε 时去掉这一行)
            if (!(residual > 1e-6)) continue;
            const Eigen::Vector3d u = r3 / residual;
            Eigen::Matrix<double, 3, 12> J3;
            J3.setZero();
            J3.block<3, 3>(0, 0) = -state.r_wi * Sophus::SO3d::hat(state.r_il * laser_p_vec + state.t_il);
            J3.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
            if (m_config.esti_il)
            {
                J3.block<3, 3>(0, 6) = -state.r_wi * state.r_il * Sophus::SO3d::hat(laser_p_vec);
                J3.block<3, 3>(0, 9) = state.r_wi;
            }
            const Eigen::Matrix<double, 1, 12> J = u.transpose() * J3;
            const double spacing = m_effect_spacing[i];
            const double r_po = m_config.genz_p2p_cov_scale *
                                (2.0 / m_config.lidar_cov_inv + spacing * spacing);
            const double w = geman(residual * residual) / r_po;
            if (tr_on) {
                const double uh = u.dot(tr_h);
                m_trace_info_p2p += w * uh * uh;
                m_trace_rhs_p2p += w * uh * residual;
                ++m_trace_n_p2p;
                m_trace_info_p2p_z += w * u.z() * u.z();
                m_trace_rhs_p2p_z += w * u.z() * residual;
                // [诊断] 每 10 帧落盘本帧前 24 个点到点点的残差 (世界系), 看方向 / 大小 / 权重
                if (dump_now && m_trace_n_p2p <= 24) {
                    std::cout << "[MAPTR] PD i=" << m_frame_idx << " k=" << i
                              << " s=" << src.x() << "," << src.y() << "," << src.z()
                              << " q=" << tgt.x() << "," << tgt.y() << "," << tgt.z()
                              << " rho=" << residual << " sp=" << spacing << " w=" << w << std::endl;
                }
            }
            share_data.H += J.transpose() * w * J;
            share_data.b += J.transpose() * w * residual;
            share_data.chi2 += w * residual * residual;
            ++share_data.rows;
        }
    }
    if (dump_now) m_trace_dumped = true;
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