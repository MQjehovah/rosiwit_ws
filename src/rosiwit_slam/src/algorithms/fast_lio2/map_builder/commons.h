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
    // IMU 静止初始化 (重力对齐 / 陀螺零偏估计) 的样本数. 键名与定位的 motion_prior.imu_calib_samples
    // 对齐 (2026-12-10); 旧键 imu_init_samples / imu_init_num 不读 (解析时只告警).
    int imu_calib_samples = 20;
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
    // [诊断] 逐帧日志 [MAPTR]: 每帧一行 (IMU 预测位姿 -> LiDAR 更新后 -> 轮速量测与地面约束后),
    // 外加本帧激光信息矩阵平移块 / 更新前后协方差对角元. 只打印, 不改任何行为; 默认关,
    // 排查建图漂移 / 走廊停滞时在现场 yaml 的 mapping.frontend 下打开.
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
    bool undistort_enable = true;
    bool esti_il = false;
    // 建图链路的轮速用法 (mapping.odom_mode): none | fuse | factor. gate 已删除 -> none.
    std::string odom_mode = "none";
    bool odom_fuse = false;          // odom_mode == fuse: 轮速速度量测进 EKF (wheel_odometry.h)

    // ---- 轮速速度量测 (odom_mode=fuse, 见 wheel_odometry.h): 沿行进方向的速度标量进 EKF ----
    double wheel_speed_sigma = 0.05;   // m/s, 行驶时轮速量测噪声 (0 = 不出行驶速度量测; 停车零速另由 wheel_zero_sigma 控制, 全部关闭用 mapping.odom_mode: none)
    double wheel_zero_sigma = 0.03;    // m/s, 停车零速观测噪声
    // 差分窗口的两个键名与定位的 motion_prior.odom_vel_min_span / odom_vel_max_span 对齐 (2026-12-10);
    // 旧键 wheel_min_span / wheel_max_span 不读 (解析时只告警).
    double odom_vel_min_span = 0.10;   // s, 差分窗口最短时距 (>= 2 个编码器周期)
    double odom_vel_max_span = 0.20;   // s, 差分窗口最长时距
    double wheel_stop_span = 0.25;     // s, 距最近一次位置更新超过它判停车
    double wheel_min_speed = 0.05;     // m/s, 低于它行进方向没有意义, 不出速度

    // ---- 激光量测噪声按后验方差因子定标 (IESKF::setScaleLidarNoiseByResiduals) ----
    bool scale_lidar_noise_by_residuals = true;

    // ---- 地面量测 (GroundEstimator + LidarProcessor::applyGround, 设计文档 D7): planar.mode = ground_plane 时施加 ----
    // 用本帧扫描估计脚下地面 (法向 + 离地高度), 施加运动学约束"传感器沿地面平行移动" n·v = 0:
    // 平地即 v.z ≈ 0, 坡道自动是 v·tan(坡度). 与位姿、与地图都无关, 没有会积累的参考量.
    // 旧开关 ground_follow_z 出厂 false 的实测记录 (2026-12-07 同一二进制 A/B): 稠密扫描下激光自己的 z
    // 已经对 (那个 0.37 m 是真坡道), 开着后坡道上的 z 变成"坡度 x 路程"的积分, 坡度里 0.3~0.5° 的姿态误差
    // 在 38 m 坡道上就是 0.2~0.3 m (fuse 坡道深度 0.375 -> 0.64 m); 稀疏扫描下 z 的漂移来自姿态误差 (1~3°),
    // 开关两种都是 +2.1 m.
    double ground_vz_sigma = 0.02;   // 沿地面法向的速度量测噪声 (m/s): 法向 0.3~1° 的误差 x 车速
    double ground_min_range = 1.2;   // 参与地面拟合的最近距离 (m): 要超过车体自身在扫描里的范围
    double ground_max_range = 12.0;  // 最远距离 (m): 更远的地面点入射角小、入图位姿误差大
    double ground_min_height = 0.3;  // 传感器离地至少这么高 (m): 更近的"平面"是车体自身, 不是地面
    // ---- 地面/姿态约束 (2026-12-10): mapping.frontend.planar.{mode, z, sensor_height} ----
    // 键名与定位的 localization.planar.* 一致, 便于对照; 两边分别配置 (同一个意思, 值可以不同)。
    // 取代旧的 planar_lock_enable / planar_lock_z / planar_lock_roll_pitch / ground_follow_z / init_z。
    //   "none":         不约束。手持建图用这个 (设备会俯仰、离地高度会变), 保存地图时由后端的
    //                   map_manager.ground_posegraph_enable 把地面锁到 z=0。
    //   "lock_zrp":     每帧把 IMU body 的世界 z 固定到 z + sensor_height、v.z 清零, roll/pitch 锁到首帧
    //                   平地姿态 (保留 yaw)。平地假设, 坡道会被压平。需要 z + sensor_height > 0; 没有可用的
    //                   离地高度时 (没有 TF、配置里也没给) 告警并按 none 处理, 不挡启动 (见 parseFastLio2Config)。
    //   "ground_plane": 跟地面走 —— 估计脚下地面法向, 约束"沿地面平行移动" n·v = 0 (软量测, 见上面的
    //                   地面量测); 保留坡度, 不锁高度。
    // 枚举外的值 (含定位侧的 mount_lock / scan_plane) 解析报错, 建图前端 init 失败。
    std::string planar_mode = "none";
    // footprint 相对脚下地面的目标高度 (m)。约定地面在 z = 0、footprint 坐标系, 一般保持 0。
    double planar_z = 0.0;
    // IMU body (状态原点) 的离地高度 (m) = TF base_footprint <- 传感器的平移 z, 随机型变, 不能写成常量:
    // 实机由 ROS 层按 TF 推导后写进配置 (优先于 yaml 里的值), 只有在没有 TF 时 (离线回放) 才用配置值。
    // IMU body 的初始世界 z = z + sensor_height (planarBodyZ), 所有模式都一样。
    double planar_sensor_height = 0.0;
    double flat_z_max = 0.0;   // [安全开关] |z| 硬钳位上限 (m), 0=关
    // 加计零偏限幅 (m/s^2). MEMS 实测零偏在 0.02~0.1 量级; 放到 1.0 会让它变成
    // 误差吸收器 (实测 450-550s |ba| 顶到 1.0, 同时速度虚报 1.5~1.9 m/s).
    // 默认 1.0 = 保持原有行为, 收紧需显式配置.
    double accel_bias_max = 1.0;
    // [开关] 物理限幅 / 整帧更新门控 / 初始姿态协方差
    bool physical_clamp_enable = false;
    bool update_gate_enable = false;
    double init_rot_cov = 1.0;
    // 入图距离限制 (m, 0=不限制). 自转/低速时只把近处点入图, 避免远端点被角度
    // 误差扫成扇形 (实测原地自转 |w|~60deg/s 时 60m 外扫出大片拖影).
    double map_insert_max_range = 0.0;        // 正常行驶时的入图距离上限 (0=不限)
    double map_insert_spin_range = 0.0;       // 自转/低速时的入图距离上限 (0=同 max)
    double map_insert_spin_speed = 0.20;      // m/s, 低于此视为"低速"
    double map_insert_spin_yaw_rate = 15.0;   // deg/s, 高于此视为"自转"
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
    // GenZ-ICP 加权 (Lee, Lim, Han, RA-L 2025): 按邻域协方差的平面度分类, 平面点走 point-to-plane, 非平面点走
    // point-to-point. 协方差平面度是尺度无关的, 稀疏扫描里共面的 5 近邻也能当平面用 —— 关掉它 (原始 FAST-LIO
    // 的 5 点共面拟合) 稀疏扫描直接发散 (实测), 所以它必须开着.
    bool enable_genz_weight = false;
    double genz_planarity_threshold = 0.1;
    // 2026-12-08 性能: 同一帧的 IEKF 多次迭代复用第 0 轮的对应关系 (kNN 邻居 + 平面度 + 选点)。
    // 迭代间状态只差几毫米, 每轮重做 5k 点 x k=5 的 kNN + 3x3 特征分解是纯浪费
    // (14003AO3 回放: 前端单帧 ~107ms, 这是最大单项)。残差仍按当前位姿重算
    // (点-面 n·(p-nearest), 点-点 |p-nearest|), 只省掉搜索/拟合;
    // 轨迹差 (全 bag 同时间戳 8820 点) 见 test_lidar_reuse_correspondences.cpp 的等价性用例。
    bool reuse_correspondences = false;
    double genz_kernel = 0.5;
    double genz_near_dist_sq = 1.0;   // GenZ 近邻平方距离门限 (m^2); 官方非GenZ=5.0
    // 非平面点 (邻域不够 5 个点 / 平面度不够 / 离面太远) 走 point-to-point 残差 (GenZ 论文 III-B: 邻居不足
    // 判非平面, 用点到点). 这是 GenZ 自适应切换的一半, 不设开关; 要退回原始 FAST-LIO 的"丢点"语义用
    // enable_genz_weight=false.
    // 残差的形式与权重按作者自己的 LIO 版本 GenZ-LIO (Lee et al., IEEE T-FR 2026, §V-D) 的混合量测更新:
    //   - 标量: 沿残差方向的范数 ‖R p + t − q‖ (1 行), 不是 3 行向量;
    //   - 协方差 R_po = λ_po · (R_norm + R_disc) (式 (26)-(30)): R_norm 是扫描点与地图点两个测距噪声沿残差
    //     方向的投影, R_disc 是地图离散化方差 (邻居间距的平方) —— "最近的地图点"和扫描点不是同一个物理点,
    //     这部分误差由地图采样决定, 不随测距精度变小. 邻居越稀, 点到点残差越不可信.
    // 这里是卡尔曼滤波, 两类残差的平衡靠各自的协方差 (GenZ-LIO), 不再用 GenZ-ICP 里按点数比例的 α 权重
    // (那是两类残差同噪声时在最小二乘代价里做平衡的办法).
    double genz_p2p_cov_scale = 0.05;   // λ_po, GenZ-LIO 式 (30) / 表 8 的默认值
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

/// IMU body 的世界 z 应有的高度 (m): footprint 在 planar.z, 地面在 z = 0 (见 Config::planar_mode)。
/// 初始化和 lock_zrp 的逐帧约束都用它。
inline double planarBodyZ(const Config& c) { return c.planar_z + c.planar_sensor_height; }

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