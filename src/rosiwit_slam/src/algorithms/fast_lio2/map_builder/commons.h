#pragma once
#include <Eigen/Eigen>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <string>

using PointType = pcl::PointXYZINormal;
using CloudType = pcl::PointCloud<PointType>;
using PointVec = std::vector<PointType, Eigen::aligned_allocator<PointType>>;

using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;
using M3F = Eigen::Matrix3f;
using V3F = Eigen::Vector3f;
using M2D = Eigen::Matrix2d;
using V2D = Eigen::Vector2d;
using M2F = Eigen::Matrix2f;
using V2F = Eigen::Vector2f;
using M4D = Eigen::Matrix4d;
using V4D = Eigen::Vector4d;


template <typename T>
using Vec = std::vector<T>;


bool esti_plane(PointVec &points, const double &thresh, V4D &out);

float sq_dist(const PointType &p1, const PointType &p2);

struct Config
{
    int lidar_filter_num = 3;
    double lidar_min_range = 0.5;
    double lidar_max_range = 60.0;
    double scan_resolution = 0.15;
    double map_resolution = 0.3;

    double cube_len = 10000.0;
    double det_range = 60;
    double move_thresh = 1.5;

    double na = 0.05;
    double ng = 0.05;
    double nba = 0.001;
    double nbg = 0.001;
    double acc_scale = 9.81; // 加速度单位转换: 传感器若以 g 为单位(如 Livox 内置 IMU), 设 9.81
    // 陀螺尺度因子: 校准 IMU 角速度标度误差 (实测本车万集 IMU 偏航角速度低估 3.5%,
    // 即实测/真值≈0.965 -> gyro_scale=1.036)。大角度累计旋转(掉头/绕圈)时航向误差
    // 随累计转角逐帧放大, 是窄区"转过就发散"的关键因素。1.0 = 不校准。
    double gyro_scale = 1.0;
    // 状态速度物理上限(m/s): 坏配准把速度打爆后的最后一道刹车(IEKF 内部限幅)。
    // 清洁机器人实际 ~1m/s, 默认 3.0 留 3 倍余量。<=0 关闭。
    double max_state_velocity = 0.0;  // 0=官方语义: 不做速度/单帧步长限幅
    int imu_init_num = 20;
    // [开关] 以下四项默认关闭 = 官方 FAST-LIO2 语义
    bool imu_static_init = false;      // true: 只用 |gyro|<0.15 的样本初始化
    bool acc_scale_normalize = false;  // true: |a_mean| 归一化到 9.81
    bool imu_gap_reset = false;        // true: IMU 空洞>0.3s 时重置 v/ba/bg
    double imu_max_prop_dt = 0.0;      // >0: 单段传播 dt 截断 (官方不截断)

    int near_search_num = 5;
    int ieskf_max_iter = 5;
    // 有效平面点下限: 少于此数不做 EKF 更新(退化为纯预测)。
    // legacy(mapping_interface.cpp:2292) 是 50 —— 几何退化场景(窄区/视野受限)下
    // 只有几个有效点, 用它们做更新会让近秩亏的 H 把状态拖向不可观测方向(实测窄区漂移)。
    int min_effective_points = 1;
    // [诊断] 逐帧日志 [MAPTR]: 每帧一行 (IMU 预测位姿 -> LiDAR 更新后 -> 轮速约束后),
    // 外加关键帧判定与轮速 yaw 约束的增益. 只打印, 不改任何行为; 默认关,
    // 排查建图漂移 / 关键帧异常时在现场 yaml 的 mapping.frontend 下打开.
    bool trace_frames = false;
    // 退化诊断阈值: H 的 λmin/λmax 低于此值的方向记为退化 (检测始终执行).
    double degenerate_eigen_ratio = 0.02;
    // [开关] 退化保护, 默认关 = 官方语义:
    //   degenerate_skip: 有效点过少/占比过低时跳过本帧 LiDAR 更新 (官方无);
    //   degenerate_gain: (0,1] 时沿弱方向自适应降权, 0 = 只检测不处理.
    bool degenerate_skip = false;
    int degenerate_min_effective_points = 0;   // 0=不用点数判据
    double degenerate_ratio = 0.0;             // 0=不用占比判据
    double degenerate_gain = 0.0;              // 0=关闭降权 (只保留检测/日志)
    bool gravity_align = true;
    double init_z = 0.0;  // IMU body 世界 z 初值; 设成 IMU 离地高度使 footprint z=0
    bool undistort_enable = true;
    bool esti_il = false;
    // 建图 odom 使用方式: none | gate | fuse (来自 mapping.odom_mode)
    bool odom_fuse = false;
    bool odom_gate = false;

    // ---- 轮速 odom 量测 (odom_mode=fuse): 每帧更新, 和 IMU 一样 ----
    // 用"上一帧到本帧"的位姿增量: Δp_ekf ≡ Δp_odom, Δyaw_ekf ≡ Δyaw_odom.
    // 不用 twist (位姿微分噪声), 不用窗口 (窗口会把 10Hz 的约束降成 1Hz).
    double odom_sigma_pos = 0.02;        // m, 每帧位移噪声
    double odom_sigma_pos_p_floor = 0.05;  // m, 位置协方差下限 (否则增益只有 1e-4)
    double odom_sigma_yaw = 0.002;       // rad, 每帧转角噪声 (~0.11deg)
    double odom_sigma_yaw_p_floor = 0.01;  // rad, 姿态协方差下限

    // ---- 轮速速度观测 (2026-12-04, 见 wheel_velocity_obs.h): 里程计位姿窗口差分 -> 世界系水平速度 ----
    // 速度原本没有任何量测 (激光只观测位姿, 上面的 fuse 只约束位置/转角增量), 电梯里实测
    // 车静止速度错到 1.3 m/s、位姿 4 s 滑 1.0 m. 有轮速先验时每帧施加; 0 = 关闭.
    double odom_velocity_sigma = 0.0;      // m/s, 行驶时速度观测噪声
    double odom_velocity_p_floor = 0.1;    // m/s, 速度协方差下限 (P_vv 稳态 ~1e-9, 不抬高则量测无效)

    // ---- 轮速标定 (尺度, 默认 1.0 = 不改动) ----
    double odom_calib_yaw_scale = 1.0;      // 陀螺净转角 / 轮速净转角
    double odom_calib_dist_scale = 1.0;     // 已知长度 / 该段轮速位移

    // 地面跟随: 不锁 z/roll/pitch, 只用世界系地面法向把 v.z 软约束到坡面分量.
    bool ground_follow_z = false;
    // [开关] 平面约束 (锁 z + roll/pitch): 调用 IESKF::updatePlanar,
    // z 固定到 planar_lock_z (<=0 时用 init_z), roll/pitch 对齐到首帧平地姿态,
    // 保留 yaw. 默认 false; 平地/无坡度场景用.
    bool planar_lock_enable = false;
    double planar_lock_z = 0.0;
    // true = 同时锁 roll/pitch (移动底盘); false = 只锁 z (保留坡道姿态)
    bool planar_lock_roll_pitch = true;
    // 轮速一致性门控 (LIO 位移远超轮速时暂停 LiDAR). 实测对窄道错层无效,
    // 默认关闭; 保留给'轮速可信但 LIO 会滑'的场合.
    bool odom_consistency_gate = false;
    // 轮速位置硬钳位: 0.5s 窗口内 LIO 位移 > 1.5x轮速+0.3m 时把位置钳回,
    // 并同步压速度. 实测窄道 7s 内滑 22m, 暂停 LiDAR 无效, 必须钳位置.
    // 注: 旧的 odom_position_clamp / odom_scale_xy 已删除 —— 硬钳位实测会把正常段
    // 也钳弯 (300-435m 偏差 16.9->22.2), 现在的 odom_win_pos_* 窗口位移约束是它的替代.
    double ground_vz_sigma = 0.30;   // v.z 软约束标准差 (m/s)
    double flat_z_max = 0.0;   // [安全开关] |z| 硬钳位上限 (m), 0=关
    // 地面 z 约束改成"锚定平面"(历史平面参数): 平面在锚点时刻冻结, 本帧 z 目标由
    // 旧平面 + 传感器离地高度推出. 若用本帧现拟合的平面, 点云与平面随位姿一起平移,
    // 残差恒等于标定误差 (实测全程 -0.29..-0.59m), 约束退化成一个只往下推的棘轮.
    double ground_anchor_dt = 1.0;    // 重锚间隔 (s), <=0 表示只在首次/门控时锚定
    double ground_drift_max = 0.15;   // 平面一致性门控 (m): 偏离超过即判为坡度/地形变化
    // 加计零偏限幅 (m/s^2). MEMS 实测零偏在 0.02~0.1 量级; 放到 1.0 会让它变成
    // 误差吸收器 (实测 450-550s |ba| 顶到 1.0, 同时速度虚报 1.5~1.9 m/s).
    // 默认 1.0 = 保持原有行为, 收紧需显式配置.
    double accel_bias_max = 1.0;
    // [开关] 物理限幅 / 整帧更新门控 / 地面 tilt-only / 初始姿态协方差
    bool physical_clamp_enable = false;
    bool update_gate_enable = false;
    bool ground_tilt_only = false;
    double init_rot_cov = 1.0;
    // 沿车头速度标量约束 (m/s, 0=关): v·ĥ = 轮速里程/Δt.
    // 只用 odom 的里程, 不用它的 yaw. 针对长走廊沿轴无观测的滑行.
    double odom_speed_sigma = 0.0;
    // 沿"行进方向"的速度标量约束 (m/s, 0=关). 行进方向由 LIO 自身位移的低通给出,
    // 不用车体轴(安装外参未标定), 也不用轮速 yaw; 只取轮速的标量速度(里程可信).
    double odom_travel_sigma = 0.0;
    // 入图距离限制 (m, 0=不限制). 自转/低速时只把近处点入图, 避免远端点被角度
    // 误差扫成扇形 (实测原地自转 |w|~60deg/s 时 60m 外扫出大片拖影).
    double map_insert_max_range = 0.0;        // 正常行驶时的入图距离上限 (0=不限)
    double map_insert_spin_range = 0.0;       // 自转/低速时的入图距离上限 (0=同 max)
    double map_insert_spin_speed = 0.20;      // m/s, 低于此视为"低速"
    double map_insert_spin_yaw_rate = 15.0;   // deg/s, 高于此视为"自转"
    // 静止检测 (ZUPT). 2026-12-04 起由轮速速度观测使用 (需 odom_velocity_sigma > 0): 里程计位姿
    // 窗口差分出的车速低于该阈值时按停车处理 —— 观测取 0, 噪声用 zupt_sigma. 0 = 关 (停车也用行驶噪声).
    // zupt_frames 已不使用: 停车判据由 OdomVelWindow 按里程计更新周期给出 (连续两个周期位置不变).
    double zupt_speed_thresh = 0.0;   // m/s, 0=关
    int    zupt_frames = 5;
    double zupt_sigma = 0.03;         // m/s
    // [开关] 无有效点时的协方差更新方式:
    //   true  = 官方语义: 即使本帧没有有效约束也按 H/b 更新 P (H=I, b=0)
    //   false = rosiwit 旧行为: 直接 return, 不重写 P
    bool official_p_update = true;
    // IEKF 收敛早停: 不要用 0.2m/0.5deg 这种过松阈值, 否则一次更新就停.
    bool convergence_check = true;
    double pos_std_threshold = 0.00015;   // m
    double rot_std_threshold = 0.01;   // deg
    M3D r_il = M3D::Identity();
    V3D t_il = V3D::Zero();

    double lidar_cov_inv = 5000.0;
    // GenZ-ICP 自适应权重: 平面点走 point-to-plane, 非平面点走 point-to-point(3行),
    // 用 sqrt(alpha) 混合. 长走廊退化时比单纯点面更稳.
    bool enable_genz_weight = false;
    double genz_planarity_threshold = 0.1;
    double genz_kernel = 0.5;
    double genz_near_dist_sq = 1.0;   // GenZ 近邻平方距离门限 (m^2); 官方非GenZ=5.0
    std::string robust_kernel = "none";
    double robust_scale = 0.5;
    double robust_floor = 0.1;
    bool dynamic_removal = false;
    int persist_thresh = 2;
    int persist_window = 20;
    double dynamic_residual_thresh = 1.0;
    // 在线自由空间雕刻 (L3a): 射线穿过已占据体素达阈值 -> 判该处物体已移除, 删除地图点
    bool free_space_carving = false;
    int carve_free_thresh = 3;    // 同一体素被"看到空"的次数阈值
    int carve_stride = 10;        // 射线行进时的扫描点抽样步长
};

/// 从 YAML 配置文件中解析 FastLIO2 公共配置字段。
/// 返回 true 表示成功; false 表示解析失败。
/// @note 此函数消除 FastLio2Algorithm 和 FastLio2Frontend 之间的配置解析重复。
bool parseFastLio2Config(const std::string& config_path, Config& out_cfg);

struct IMUData
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    V3D acc;
    V3D gyro;
    double time;
    IMUData() = default;
    IMUData(const V3D &a, const V3D &g, double &t) : acc(a), gyro(g), time(t) {}
};

struct Pose
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double offset;
    V3D acc;
    V3D gyro;
    V3D vel;
    V3D trans;
    M3D rot;
    Pose() = default;
    Pose(double t, const V3D &a, const V3D &g, const V3D &v, const V3D &p, const M3D &r) : offset(t), acc(a), gyro(g), vel(v), trans(p), rot(r) {}
};

struct SyncPackage
{
    Vec<IMUData> imus;
    CloudType::Ptr cloud;
    double cloud_start_time = 0.0;
    double cloud_end_time = 0.0;
};