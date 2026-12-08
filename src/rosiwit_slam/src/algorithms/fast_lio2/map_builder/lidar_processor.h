#pragma once
#include "commons.h"
#include "ground_estimator.h"
#include "ieskf.h"
#include "wheel_odometry.h"
#include "ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <unordered_map>
#include <cmath>
#include <mutex>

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

    /// 轮式里程计位姿: IMU 原点在 odom 系的位置, IMU 系在 odom 系的旋转 (rosiwit_slam::PoseStamped 的字段).
    /// 里程计线程调用; process() 在跟踪线程取用 (mapping.odom_mode: fuse), 内部加锁.
    void pushWheelOdom(double t, const V3D &trans_odom, const M3D &rot_odom_imu);

    void trimCloudMap();

    void incrCloudMap();

    void carveFreeSpace(const State &state);

    void initCloudMap(PointVec &point_vec);

    void process(SyncPackage &package);

    void updateLossFunc(State &state, SharedState &share_data);

    double robustWeight(double residual) const;

/// 测试/诊断: 累计做过 kNN 的点数 (每轮迭代 O(size)); 复用命中的迭代不增加。
unsigned long knnSearchPoints() const { return m_knn_points; }
void resetKnnSearchPoints() { m_knn_points = 0; }

    static long voxelKey(const PointType &p, double voxel_size);

    static CloudType::Ptr transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t);
    M3D r_wl() { return m_kf->x().r_wi * m_kf->x().r_il; }
    V3D t_wl() { return m_kf->x().t_wi + m_kf->x().r_wi * m_kf->x().t_il; }

    void collectGlobalMap(std::vector<PointType, Eigen::aligned_allocator<PointType>> &points);

    /// [诊断] 最近一帧的地面是否有效, 以及地面法向 (世界系, 朝上).
    bool groundValid() const { return m_ground_valid; }
    const V3D &groundNormal() const { return m_ground_normal; }

private:
    /// 地面量测 (设计文档 D7): 用本帧扫描估计脚下地面, 施加"沿地面平行移动"的速度约束.
    void applyGround(const CloudType::Ptr &cloud);
    Config m_config;
    LocalMap m_local_map;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<KD_TREE<PointType>> m_ikdtree;
    CloudType::Ptr m_cloud_lidar;
    CloudType::Ptr m_finite_cloud;             // 每帧 NaN/Inf 过滤的输出, 复用避免每帧 new
    CloudType::Ptr m_cloud_down_lidar;
    CloudType::Ptr m_cloud_down_world;
    std::vector<uint8_t> m_point_selected_flag;   // 1=选中; 不能用 vector<bool>: 位压缩下并行写相邻下标是数据竞争
    std::vector<uint8_t> m_point_planar;      // 1=planar, 0=non-planar
    std::vector<uint8_t> m_effect_planar;
    CloudType::Ptr m_effect_nearest;          // 非平面点的最近邻 (world)
    CloudType::Ptr m_norm_vec;
    CloudType::Ptr m_effect_cloud_lidar;
    CloudType::Ptr m_effect_norm_vec;
    std::vector<PointVec> m_nearest_points;
    unsigned long m_knn_points = 0;   // 只在跟踪线程写 (诊断/测试)
    std::vector<double> m_robust_weight;
    std::vector<double> m_effect_weight;
    std::vector<double> m_point_residual;
    // GenZ: 点到点残差用的地图离散化尺度 (该点地图邻居之间的最短间距, m)
    std::vector<float> m_p2p_spacing;
    std::vector<float> m_effect_spacing;
    pcl::VoxelGrid<PointType> m_scan_filter;
    std::unordered_map<long, int> m_voxel_count;
    std::unordered_map<long, long> m_voxel_last_frame;
    std::unordered_map<long, int> m_voxel_free;   // L3a: 体素"被穿过"计数
    long m_frame_idx = 0;
    // 轮速量测 (mapping.odom_mode: fuse, 见 wheel_odometry.h): push 在里程计线程, at 在跟踪线程
    std::mutex m_wheel_mu;
    rosiwit_slam::WheelOdometry m_wheel_odometry;
    // 帧间角速度 (deg/s), 供入图距离限制判断是否在自转
    double m_prev_yaw = 0.0;
    double m_prev_yaw_t = -1.0;
    bool m_prev_yaw_valid = false;
    double m_cur_yaw_rate_dps = 0.0;
    // 坡地 z 安全先验: 2D SLAM 的 base z 是平地基准, 只作为"防跑飞"参考,
    // 用 50m 死区, 正常坡道 (实测 450s 内 z 约 -6..13m) 完全不受影响。
    bool m_z_ref_valid = false;
    double m_z_ref_offset = 0.0;
    // 地面量测 (设计文档 D7): 最近一帧地面是否有效与法向 (世界系). 见 applyGround.
    bool m_ground_valid = false;
    V3D m_ground_normal = V3D::UnitZ();
    GroundEstimator m_ground_estimator;
    GroundEstimator::Result m_ground_result;
    int m_degenerate_count = 0;   // 连续退化帧数 (degenerate_skip 开启时统计)
    M3D m_planar_r_flat = M3D::Identity();  // 平面约束的 roll/pitch 参考
    bool m_planar_r_valid = false;
    // [诊断] trace_frames: 本帧 LiDAR 更新的结果 (updateLossFunc 写, process 末尾打印)
    int    m_trace_eff = -1;      // 有效点到面约束数
    int    m_trace_size = 0;      // 降采样后的扫描点数
    bool   m_trace_valid = true;  // false = 本帧没有产生有效的 LiDAR 约束 (有效点不足 / 退化跳过); 门限回滚另见 rej=
    double m_trace_res = -1.0;    // 有效点的平均 |残差| (m)
    int m_trace_wheel_kind = 0;   // 本帧轮速量测: 0 无, 1 停车零速, 2 速度
    double m_trace_wheel_speed = 0.0;   // 本帧轮速量测的速度大小 (m/s)
    // [诊断] 沿车头方向把 LiDAR 信息拆成 点到面 / 点到点 两部分 (不含 lidar_cov_inv): 点数,
    // 信息量 sum w (n.h)^2 (点到点为 sum w), 右端 sum w (n.h) r (点到点为 sum w r.h)
    int m_trace_n_planar = 0, m_trace_n_p2p = 0;
    double m_trace_info_planar = 0.0, m_trace_info_p2p = 0.0;
    double m_trace_rhs_planar = 0.0, m_trace_rhs_p2p = 0.0;
    // [诊断] 竖直方向 (世界系 z) 同样的拆分: 点到面 sum w n_z^2 / sum w n_z r, 点到点 sum w u_z^2 / sum w u_z r
    // (点到点这里是绝对信息量 1/R_po, 点到面不含 lidar_cov_inv)
    double m_trace_info_planar_z = 0.0, m_trace_info_p2p_z = 0.0;
    double m_trace_rhs_planar_z = 0.0, m_trace_rhs_p2p_z = 0.0;
    // [诊断] 本帧的逐点落盘 ([MAPTR] PC/PD, 每 10 帧一次, 只在第一次求值时) 是否已经做过
    bool m_trace_dumped = false;

    // 轮速量测: 取 t 时刻的观测 (停车零速 / 沿行进方向的速度标量) 施加进 EKF.
    // 由 process() 在激光更新之后、入图之前调用 (顺序的原因见 applyWheelOdometry).
    void applyWheelOdometry(double t);
};
