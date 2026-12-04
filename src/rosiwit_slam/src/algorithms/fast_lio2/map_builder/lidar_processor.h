#pragma once
#include "commons.h"
#include "ieskf.h"
#include "wheel_velocity_obs.h"
#include "ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <unordered_map>
#include <cmath>

struct LocalMap
{
    bool initialed = false;
    BoxPointType local_map_corner;
    Vec<BoxPointType> cub_to_rm;
};

class LidarProcessor
{
public:
    LidarProcessor(Config &config, std::shared_ptr<IESKF> kf);

    /// odom_time: 本帧所用里程计样本自己的时间 (s); 轮速速度观测的窗口按它去重 (<=0 时用帧尾时间).
    void setOdomPrior(bool valid, double v_fwd, double yaw_rate, double v_lat = 0.0,
                      double pos_x = 0.0, double pos_y = 0.0, double yaw_odom = 0.0,
                      double odom_time = -1.0) {
        m_odom_prior = valid;
        m_odom_speed = std::fabs(v_fwd);   // 门限用速度模长
        m_odom_v_fwd = v_fwd;
        m_odom_v_lat = v_lat;
        m_odom_yaw_rate = yaw_rate;
        m_odom_pos_x = pos_x;
        m_odom_pos_y = pos_y;
        m_odom_yaw_abs = yaw_odom;
        m_odom_time = odom_time;
    }
    void setOdomFuse(bool fuse) { m_odom_fuse = fuse; }
    /// 轮速一致性: false 时本帧不做 LiDAR 更新 (位姿交给 IMU + fuse 顶住),
    /// 用于窄道里 LiDAR 沿轴滑移 (实测位移是轮速的 4~6 倍) 的时刻.
    void setOdomConsistency(bool ok) { m_odom_consistency_ok = ok; }
    /// 地面跟随: n_world 是**世界系**地面法向 (朝上). 用它把 v.z 软约束到
    /// v_h 在坡面上的垂直分量, 从而 z 真实跟随坡面而不积分漂移.
    void setGroundPlane(bool valid, const V3D &n_world, bool enabled = true,
                        double z_target = 0.0) {
        m_ground_follow = enabled;
        m_ground_z_target = z_target;
        m_ground_valid = valid;
        if (valid) m_ground_normal = n_world;
    }

    void trimCloudMap();

    void incrCloudMap();

    void carveFreeSpace(const State &state);

    void initCloudMap(PointVec &point_vec);

    void process(SyncPackage &package);

    void updateLossFunc(State &state, SharedState &share_data);

    double robustWeight(double residual) const;

    static long voxelKey(const PointType &p, double voxel_size);

    static CloudType::Ptr transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t);
    M3D r_wl() { return m_kf->x().r_wi * m_kf->x().r_il; }
    V3D t_wl() { return m_kf->x().t_wi + m_kf->x().r_wi * m_kf->x().t_il; }

    void collectGlobalMap(std::vector<PointType, Eigen::aligned_allocator<PointType>> &points);

private:
    Config m_config;
    LocalMap m_local_map;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<KD_TREE<PointType>> m_ikdtree;
    CloudType::Ptr m_cloud_lidar;
    CloudType::Ptr m_cloud_down_lidar;
    CloudType::Ptr m_cloud_down_world;
    std::vector<bool> m_point_selected_flag;
    std::vector<uint8_t> m_point_planar;      // 1=planar, 0=non-planar
    std::vector<uint8_t> m_effect_planar;
    CloudType::Ptr m_effect_nearest;          // 非平面点的最近邻 (world)
    CloudType::Ptr m_norm_vec;
    CloudType::Ptr m_effect_cloud_lidar;
    CloudType::Ptr m_effect_norm_vec;
    std::vector<PointVec> m_nearest_points;
    std::vector<double> m_robust_weight;
    std::vector<double> m_effect_weight;
    std::vector<double> m_point_residual;
    pcl::VoxelGrid<PointType> m_scan_filter;
    std::unordered_map<long, int> m_voxel_count;
    std::unordered_map<long, long> m_voxel_last_frame;
    std::unordered_map<long, int> m_voxel_free;   // L3a: 体素"被穿过"计数
    long m_frame_idx = 0;
    double m_last_cloud_end = -1.0;   // 上一帧已处理点云结束时间, 用于识别空洞后首帧
    bool m_odom_consistency_ok = true;
    bool m_odom_prior = false;
    double m_odom_speed = 0.0;
    double m_odom_v_fwd = 0.0;
    // 行进方向 (世界系单位向量, 由 LIO 位移低通) —— 用于标量速度约束
    V2D m_travel_dir = V2D(1.0, 0.0);
    bool m_travel_valid = false;
    V2D m_prev_pos = V2D::Zero();
    bool m_prev_pos_valid = false;
    // 帧间角速度 (deg/s), 供入图距离限制判断是否在自转
    double m_prev_yaw = 0.0;
    double m_prev_yaw_t = -1.0;
    bool m_prev_yaw_valid = false;
    double m_cur_yaw_rate_dps = 0.0;
    double m_odom_v_lat = 0.0;
    double m_odom_yaw_rate = 0.0;
    bool m_odom_fuse = false;
    // 轮速 odom 每帧增量约束: 记住上一帧的 odom 位姿与 EKF 位姿
    double m_odom_pos_x = 0.0;
    double m_odom_pos_y = 0.0;
    double m_odom_yaw_abs = 0.0;   // odom 位姿的绝对 yaw (用于换算到世界系)
    bool   m_pos_init = false;
    V2D    m_odom_pos_prev = V2D::Zero();
    V2D    m_ekf_pos_prev = V2D::Zero();
    double m_odom_yaw_prev = 0.0;
    double m_ekf_yaw_prev = 0.0;
    double m_odom_t_prev = -1.0;
    // 轮速速度观测 (2026-12-04): 里程计位姿窗口差分 -> 世界系水平速度 (wheel_velocity_obs.h).
    rosiwit_slam::WheelVelocityObs m_wheel_vel;
    double m_odom_time = -1.0;      // 本帧所用里程计样本自己的时间
    // 坡地 z 安全先验: 2D SLAM 的 base z 是平地基准, 只作为"防跑飞"参考,
    // 用 50m 死区, 正常坡道 (实测 450s 内 z 约 -6..13m) 完全不受影响。
    bool m_z_ref_valid = false;
    double m_z_ref_offset = 0.0;
    // 地面跟随: 世界系地面法向, 用来把 v.z 软约束到坡面分量 (不锁 z/roll/pitch)
    bool m_ground_follow = false;
    int m_degenerate_count = 0;   // 连续退化帧数 (degenerate_skip 开启时统计)
    bool m_ground_valid = false;
    V3D m_ground_normal = V3D::UnitZ();
    V3D m_ground_normal_prev = V3D::UnitZ();
    bool m_ground_z_init = false;
    double m_ground_z_ref = 0.0;   // 兼容旧字段
    double m_ground_z_target = 0.0; // 传感器正下方地面高度 + h0
    M3D m_planar_r_flat = M3D::Identity();  // 平面约束的 roll/pitch 参考
    bool m_planar_r_valid = false;
    // [诊断] trace_frames: 本帧 LiDAR 更新的结果 (updateLossFunc 写, process 末尾打印)
    int    m_trace_eff = -1;      // 有效点到面约束数
    int    m_trace_size = 0;      // 降采样后的扫描点数
    bool   m_trace_valid = true;  // false = 本帧更新被一致性/点数/退化判据跳过
    double m_trace_res = -1.0;    // 有效点的平均 |残差| (m)
};
