// include/slam_core/localization_stage_types.h
// 定位流水线各阶段共享的数据结构 / 配置 / 小工具.
// 设计目标与建图侧一致: 每个阶段(运动先验/局部地图/配准/全局重定位/健康监测)
// 都是可插拔策略, 由配置选择, 便于对同一阶段的不同算法做横向性能验证.
#pragma once
#include <string>
#include <vector>
#include <memory>
#include <array>
#include <cmath>
#include <cstdint>
#include <Eigen/Eigen>
#include "slam_core/slam_types.h"
#include "slam_core/map_evidence.h"
#include "algorithms/descriptor/triangle_descriptor.h"

namespace rosiwit_slam {

// ==================== 鲁棒核 ====================
enum class RobustKernel { NONE, HUBER, CAUCHY, TUKEY, GNC };
inline double robustWeight(RobustKernel k, double residual, double delta) {
    const double ar = std::fabs(residual);
    if (delta <= 1e-12) return 1.0;
    switch (k) {
        case RobustKernel::HUBER:  return ar <= delta ? 1.0 : delta / ar;
        case RobustKernel::CAUCHY: { const double t = ar / delta; return 1.0 / (1.0 + t * t); }
        case RobustKernel::TUKEY:  { const double t = ar / delta; return t <= 1.0 ? (1.0 - t * t) * (1.0 - t * t) : 0.0; }
        case RobustKernel::NONE:
        default: return 1.0;
    }
}
// GNC (渐进非凸, Geman-McClure 对偶): mu 由大到小, 早期近似 L2(凸)、后期逼近非凸.
// 高外点比(人/叉车多)下比固定鲁棒核更接近全局最优.
inline double gncWeight(double residual, double delta, double mu) {
    if (delta <= 1e-12) return 1.0;
    const double t = (residual / delta) * (residual / delta);
    const double s = mu / (mu + t);
    return s * s;
}

// ==================== SE(3) 位姿小工具 ====================
// poseMul(a, b) = 先 b 后 a (a ∘ b)
inline PoseStamped poseMul(const PoseStamped& a, const PoseStamped& b) {
    PoseStamped c;
    c.time = b.time;
    c.rot = a.rot * b.rot;
    c.trans = a.rot * b.trans + a.trans;
    c.vel = a.rot * b.vel;
    return c;
}
inline PoseStamped poseInv(const PoseStamped& p) {
    PoseStamped q;
    q.time = p.time;
    q.rot = p.rot.transpose();
    q.trans = -q.rot * p.trans;
    q.vel = q.rot * p.vel;
    return q;
}
inline Eigen::Matrix4d poseToMatrix(const PoseStamped& p) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3,3>(0,0) = p.rot;
    T.block<3,1>(0,3) = p.trans;
    return T;
}
inline PoseStamped matrixToPose(const Eigen::Matrix4d& T, double time = -1.0) {
    PoseStamped p;
    p.time = time;
    p.rot = T.block<3,3>(0,0);
    p.trans = T.block<3,1>(0,3);
    return p;
}

// ==================== 配准结果 ====================
struct MatchResult {
    bool   converged = false;      // 求解器收敛
    PoseStamped pose;              // 配准得到的全局位姿 (rot/trans 为 world<-body)
    double fitness = 0.0;          // 覆盖率/内点率 [0,1] (跨配准器统一口径)
    double residual = -1.0;        // 平均点到面残差(m), <0=未计算
    double rmse = -1.0;            // 平均最近邻距离(m)
    int    correspondences = 0;    // 有效对应数
    int    inliers = 0;            // 内点数
    int    visible = 0;            // 匹配前可见点数(降采样后, 未做动态滤除); 0=配准器未填
    // 诚实覆盖率: 分母用**未做动态剔除**的全部降采样点, 阈值同 inlier_dist。
    // 动态剔除会让"位姿自己偏了的结构"在评分前消失(2026-11-22 实机: 删后 152 点
    // fitness 0.92, 不删 168 点只有 0.47) —— 判丢/锚点应该看这个数。<0=未计算。
    double fitness_all = -1.0;
    int    iterations = 0;         // 实际迭代次数
    // 诊断 (2026-11-27 帧耗时分解): 求解器 (对齐) 与 覆盖率评估 各自的墙钟耗时; 0 = 该配准器未填
    double ms_solver = 0.0;
    double ms_eval = 0.0;
    // 求解时间预算 (2026-11-28): 到点停止外层迭代 (第一轮总会执行)。0=不设预算。
    // 只截断"没收敛的长尾", 不改代价函数/源点; time_limited 标记这次是否因此停下。
    bool   time_limited = false;
    bool   degenerate = false;     // 是否检测到退化方向
    int    degenerate_dirs = 0;    // 被门控的退化方向数
    double smallest_eig_ratio = 1.0; // 最小/最大特征值比 (可观测性)
    // P4: 位姿被"已确认结构(w>=128)"支撑的比例 [0,1] —— 加权锚定判据 (2026-11-26)
    double w_support = -1.0;       // <0 = 配准器未填
    // 变化学习 (2026-12-27, 任务书 5.2; P3) 的两个旁算诊断, 不参与配准和写门。与 w_support 同口径:
    // 对每个参与评估的扫描点取最近的目标点, 累加它的量。
    //   q_support       = Σ Q(内点落的目标点) / Σ Q(全部落点), Q = W·(1−V)², 未学习的点 Q = 0;
    //   stable_coverage = 落在学习锚候选 (可匹配、W >= 锚门、V <= exit、连续占据、非易变、无冲突) 上的内点 / 参与评估的扫描点数。
    // 目标里没有已学习的点、分母为零、或没有旁算通道 (联合目标) 时都是 −1: 报告未知, 不能当作授权成功。
    double q_support = -1.0;
    double stable_coverage = -1.0;
    // ---- JtJ 6x6 Hessian 的特征分解 (order: [rot(3), trans(3)]): 供上层做
    // 退化方向的部分更新 (弱观测方向保留先验). 小配准器可能不填.
    bool   has_hessian = false;
    Eigen::Matrix<double, 6, 1> hess_eigvals = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> hess_eigvecs = Eigen::Matrix<double, 6, 6>::Identity();
    // 平移可观测性 (2026-11-30 长走廊): 3x3 平移信息矩阵的最小特征向量 (世界系)
    // 和该方向的 λmin/λmax。长走廊里弱方向≈沿廊方向, 上层据此做"沿廊重锁"。
    // trans_ratio=1 表示各向同性/未计算; 越小越退化。
    Eigen::Vector3d trans_weak_dir = Eigen::Vector3d::UnitX();
    double trans_ratio = 1.0;
    // 平移可观测性是否真的算过: 默认 false, 避免未填写时把默认 ratio=1 当成"已恢复".
    // GICP 在成功计算平移块信息矩阵后置 true; 消费方 (走廊状态机/重锁) 必须先看它.
    bool trans_observability_valid = false;
    // 沿弱轴的绝对不确定度 (m): sqrt(弱方向方差)。<0 = 未计算。
    // ratio 是无量纲比值, 墙很密时 λmin 也不小; 判"还知不知道自己在哪"必须看这个。
    double trans_sigma_axis = -1.0;
    // 位姿协方差 (order: [rot(3), trans(3)]); 默认大不确定度
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e3;
    // 匹配姿态里绕地图水平轴两个分量的边缘协方差 (rad²): 雷达中心参数化, 偏航/位置都边缘化掉, 取自求解器
    // 最后一次线性化的 Hessian。它是"这一帧的匹配对横滚/俯仰有多大约束力"的度量 —— 实测行驶帧 (3000+ 点,
    // 40m+ 远点) σ≈0.07°, 被近处物体包围的静止帧 (280 点, 3.6m 内) σ≈1° 且解沿"倾斜+高度"斜沟偏离真值。
    // 全 -1 = 求解器没有给出 (非 fast_gicp 引擎)。
    Eigen::Matrix2d tilt_cov = Eigen::Matrix2d::Constant(-1.0);
};

/// 匹配目标的旁算通道 (2026-12-27, 任务书 5.2; P3): 与目标的 w 数组同下标, 不参与配准, 只算诊断量。
/// 由维护器在建目标时填写 (keepMatchable), 与 w 一起裁剪、过滤、交给配准器。
struct TargetQual {
    std::vector<float> q;         // Q = W·(1−V)², 未学习的点为 0 (不计入学习锚统计)
    std::vector<uint8_t> anchor;  // 1 = 学习锚候选
};

// ==================== 配准器配置 ====================
struct ScanMatcherConfig {
    double voxel_resolution = 0.3;          // 配准前降采样体素 (scan/target 未单独指定时共用)
    // 2026-12-02: 扫描与目标分开指定。走廊实验要"目标用关键帧原始点云(不降采样)、
    // 源扫描仍按 0.3m 保持帧耗时"。<0 = 回退到 voxel_resolution (旧行为)。
    // 0 = 明确不降采样 (原始点云)。
    double scan_voxel = -1.0;               // 源扫描降采样
    double target_voxel = -1.0;             // 目标(局部地图)降采样
    double scanVoxel() const { return scan_voxel >= 0.0 ? scan_voxel : voxel_resolution; }
    double targetVoxel() const { return target_voxel >= 0.0 ? target_voxel : voxel_resolution; }
    int    max_iterations = 32;             // 最大迭代
    double max_correspondence_dist = 2.0;   // 初始最近邻门限(m)
    double transformation_epsilon = 1e-6;   // 收敛阈值
    // 单帧求解时间预算(ms): 到点停止外层迭代 (第一轮总会执行), 0=关闭。
    // 目的: 把"没收敛也硬跑满 max_iterations"的 100~400ms 长尾压到预算内;
    // 不影响代价函数/源点, 触发时 MatchResult.time_limited=true。
    double time_limit_ms = 0.0;
    // 目标协方差按点位置复用 (2026-11-27): 重建目标时位置和近邻都没变的点沿用上次算的协方差, 只算新来的点
    // 和近邻变了的点。结果与全量计算一致 (只有裁剪窗口边缘一圈例外, 见 fast_gicp 的 detail::TargetCovCache)。
    // 账本每提交一次目标就重建一次, 全量重算 9 万点 (0.8s CPU) 是提交密集区跟踪线程被拖慢的主因。
    bool   target_cov_reuse = true;
    bool   correspondence_reuse = true;    // 单次 FastGICP 配准内按最近/次近距离差复用近邻
    int    num_threads = 4;                // fast_gicp 的 OpenMP 线程数 (含调用它的跟踪线程); <=0 取默认
    // 质量评估
    double inlier_dist = 0.3;               // 内点最近邻阈值(m)

    // 退化输入守卫: 降采样/动态滤除后点数低于该值直接判配准失败。
    // PCL 1.8 GICP 的 computeCovariances 要求点数 >= k_correspondences(20),
    // 实测 16 点输入会**直接段错误崩掉整个节点**(2026-10-17 20:06 实机死亡,
    // 单测 test_gicp_matcher_guard 复现 exit 139)。
    int    min_match_points = 50;

    // ---- Point-to-Plane (pp_icp) 专用 ----
    bool   use_corr_decay = true;           // 迭代内对应点半径衰减
    double corr_dist_init = 4.0;            // 初始关联半径(m)
    double corr_dist_min = 1.0;             // 末次关联半径下限(m)
    bool   use_huber = true;                // 兼容旧字段 (若配置 robust_kernel 则以其为准)
    double huber_delta = 0.25;              // 鲁棒核尺度(m)
    RobustKernel robust_kernel = RobustKernel::HUBER;  // NONE|HUBER|CAUCHY|TUKEY|GNC
    double gnc_mu0 = 1e4;      // GNC 初始 mu (大)
    double gnc_decay = 0.6;    // GNC 每迭代衰减 (mu *= decay)
    bool   use_edge_feature = false;        // 点到线边缘特征
    double edge_line_ratio = 0.12;          // 邻域协方差 λ1/λ2 线判据
    double edge_valid_thr = 0.10;           // 点到拟合直线最大垂距(m)
    double edge_min_extent = 0.20;          // 直线延伸长度下限(m)
    double edge_vertical_cos = 0.866;       // 仅保留竖直边缘(cos30°)

    // 退化门控
    bool   degeneracy_gate = true;          // JtJ 特征值退化方向门控
    double degeneracy_eig_ratio = 1e-3;     // 退化判据: eig < ratio*max
    int    min_correspondences = 20;        // 低于该有效对应数判失败

    // 动态/变化物剔除: 仅保留"贴近静态地图"的点 (人来人往/叉车/每天变的堆货
    // 未入图即被剔除, 定位以静态结构为准); 由 maintainer 沉淀的持久变化会进入地图
    bool   dynamic_filter = false;
    double dynamic_dist = 1.0;              // 与地图最近距离阈值(m), 超过视为动态

    // 参与匹配的点高度带裁剪 (map 系, 相对地面).
    // 地图没有地面点 -> 扫描地面点永远配不上, 只会撑大 coverage 分母 (实测 ~13%).
    // 默认只裁地面: [match_z_min, match_z_max) = [0.15, 10000), 天花板不裁.
    // 2026-11-23 现场要求: 地面在地图系 z≈0, 下界 0.15m 足够去掉地面/贴地点.
    bool   match_z_filter = true;
    double match_z_min = 0.15;              // 下界(m, 相对地面)
    double match_z_max = 10000.0;           // 上界(m), 默认不裁天花板
    // 平移协方差的退化方向处理 (2026-11-29): 长走廊里沿廊平移不可观测.
    // gicp 已用内点法向补算 6x6 信息矩阵 H_obs (前 3 旋转 / 后 3 平移):
    //   - 旋转块此前已按 λi 放大弱方向协方差;
    //   - 这里对平移块做同样处理: cov_t = (residual²/N)·H_t⁻¹, 弱方向自动放大,
    //     ESKF 随之降权, 由 odom/IMU 先验承担该方向, 不再"假装"匹配修正.
    // 0 = 关闭 (保持各向同性). 1e-2 ≈ 信息量差 100 倍以内不额外放大.
    double trans_cov_floor_ratio = 0.01;
    // 裁剪坐标系: 由安装外参 (URDF/TF/参数) 注入 lidar->base_footprint 的**旋转+平移**.
    // 地面在 base_footprint 系 z=0, 因此裁剪**与位姿 z 无关** —— 重定位/位姿 z 漂了也不会裁错.
    // valid=false 时才退回用 guess 投到 map 系 (不推荐, 依赖位姿 z).
    Eigen::Matrix3d crop_r = Eigen::Matrix3d::Identity();
    bool   crop_r_valid = false;
    // 雷达原点在 base_footprint 系的位置. **平移项不能省**: 点的离地高度 = (R·p + t).z,
    // 只转不平移时裁剪面落在"雷达安装高度 + 阈值" —— 本机 0.844+0.15 = 0.99m, 把墙裙/
    // 货架腿等近场约束点也裁掉了 (2026-11-23 回放对账: 实际裁掉 16~19% 而非预期的 ~13%).
    Eigen::Vector3d crop_t = Eigen::Vector3d::Zero();
    // 退化扫描打折: 裁剪后参与配准的点数低于该值时, fitness 按点数比例线性下调.
    // 被近处物体包围/遮挡时 (实车: 雷达四面 0.6~3.7m 全是遮挡, 降采样后仅 240 点)
    // "覆盖率"没有统计意义 —— 任何位姿都能拿 1.000, 节点据此判"已定位"并把位姿冻住.
    // 正常扫描实测 4400~5100 点. 0 = 关闭.
    int    min_coverage_points = 800;
    // 退化扫描打折的豁免线: 绝对内点数够多时, 点数少也不打折。
    // 小房间(雷达四面近墙)降采样后可能只有 379 点, 但 374 个内点、覆盖率 0.99 是可信的;
    // 而 2026-11-23 那次"240 点拿 1.000"的内点只有一百多, 仍应打折。
    int    min_inliers_full_score = 150;

    // 2.5D 平面 NDT (matcher: ndt2d): 在 (x,y,yaw) 求解, z/roll/pitch 取自初值
    double ndt2d_cell = 0.5;                // 2D 高斯格尺寸(m), 通常比 3D 体素粗
    double ndt2d_z_min = -1.0;              // 参与 2D 投影的 z 下界(m)
    double ndt2d_z_max = 1.0;               // z 上界(m)
};

// ==================== 局部地图配置 ====================
struct LocalMapConfig {
    double voxel_resolution = 0.3;   // 局部地图降采样
    double radius = 60.0;            // radius_submap: 邻域半径(m)
    double cell_size = 10.0;         // radius_submap: 体素哈希单元边长(m)
    int    max_keyframes = 15;       // keyframe_submap: 最近关键帧数上限
    // 2026-12-02: 即使走"工作图"模式, 也用 xzmap 的**真实关键帧**组成局部地图
    // (而不是把工作图按 10m 切块当虚拟关键帧)。配准目标的分辨率由
    // voxel_resolution 决定 (0 = 关键帧原始点云)。
    bool   use_map_keyframes = false;
    // 兜底虚拟关键帧 (工作图按 10m 分块) 的**提交点确认门**: 带 kNovel 标记的点 (维护器提交的
    // 新结构) w 低于它不进目标; 底图点不受它约束 (只按历史口径 w >= 64, 见 mapPointMatchable)。
    // 管道在有维护器时把它设成 maintainer.match_w_min; 这里的 64 只是无维护器时的历史值。
    // 0 = 提交点也只按历史口径。刻度是 0～1 (2026-12-26), 这里的 64/255 是无维护器时的历史值。
    double w_min = map_evidence::kBaseMatchFloor;
    // 兜底虚拟关键帧建块时, 带 kVolatile 的点算不算可匹配 (2026-12-27, P3): volatility_mode = apply 时为真,
    // 与载图门 mapPointMatchable 的第三个参数同一含义。在线与重启后是同一个门。
    bool   isolate_volatile = false;
    double cache_move = 0.5;         // 位姿移动小于该值时复用上一帧局部地图(m)
    // ---- 子图窗口锚 (2026-11-25 实验后默认关闭) ----
    // 想法: 只有"已验证帧"才把窗口中心吸附到匹配位姿, 弱帧保持旧锚点, 防止弱匹配
    // 把子图窗口带偏. 同包对照(见 docs/archive/LOCALIZATION_ANCHOR_2026-11-25.md):
    //   关闭 98.5~99.8%; 打开 lag=1m 99.4%; 打开 lag=8m+可信门限 85.6%(单次).
    // 没有证据显示更好, 而窗口滞后本身有"把匹配往后拽"的风险 -> 默认关, 仅留实验.
    bool   anchor_hold = false;          // 总开关; false = 按当前估计建图(旧行为)
    double anchor_max_lag = 1.0;         // 窗口中心允许的最大滞后(m)
    double anchor_min_eig_ratio = 1e-3;  // 视为"可观测"的最小 λmin/λmax
    double anchor_min_fitness = 0.0;     // 视为"可信帧"的最低 fitness (0=只看创新量)
};

// ==================== 关键帧 (keyframe_submap 输入) ====================
struct LocalKeyframe {
    PoseStamped pose;          // body -> world
    CloudType::Ptr cloud;      // body 系点云
};

// ==================== 运动先验配置 ====================
struct MotionPriorConfig {
    double max_dt = 0.2;             // IMU 积分最大间隔(s)
    double max_vel = 10.0;           // 常速外推速度上限(m/s)
    bool   use_odom = false;         // 融合轮式里程计(默认关: 洗地机打滑不可信)
    // 机体系 up 方向 (IMU 系): 由安装姿态参数给出 (TF/URDF/启动参数解析);
    // false 时由加速度静态标定自动估计. 偏航角速度统一 = ω·up_body (slam_types.h: imuYawRate).
    V3D    up_body = V3D::UnitZ();
    bool   up_body_valid = false;
    // 杆臂 (传感器系, slam_types.h: leverArmSensorFrame): 原地绕 base 自转时
    // 雷达绕 base 划弧, 位置积分需要 ω×ρ 轨道项; false = 未注入, 保持旧行为.
    V3D    lever_arm = V3D::Zero();
    bool   lever_valid = false;
    M3D    r_base_lidar = M3D::Identity();  // 体系速度(base系) -> 传感器系
    double slip_yaw_thresh = 0.3;    // 打滑判据: |odom_yaw_rate - imu_yaw_rate| 与它比较, 决定 odom 平移的权重
    double max_odom_speed = 3.0;     // odom 平移速度物理上限(m/s), 超出 = 打滑/毛刺样本, 降权
    // ---- imu_ekf 先验 (误差状态 EKF, 状态=[vx,vy] 体系速度) ----
    double ekf_q_v = 1.0;            // 过程噪声: 速度随机游走 (m/s)²/s
    double ekf_r_odom = 0.15;        // odom 速度观测噪声 (m/s)
    double ekf_r_match = 0.8;        // 激光位移速度观测噪声 (m/s, 低频弱观测)
    double ekf_chi2 = 5.99;          // 卡方门控阈值 (2 自由度 95%); 0=关
    // odom 速度观测的窗口差分 (2026-12-03, odom_vel_window.h): 这台车的 odom 位姿
    // "一帧不动、下一帧走双倍", 单帧差分 z 在 0/2v 交替、一半被挡在门外。只在"位置更新
    // 时刻"之间差分; 窗口不够长 (min_span) 不产生观测。min_span=0: 相邻两个更新时刻即可。
    double odom_vel_min_span = 0.08; // s (>= 2 个编码器更新周期)
    double odom_vel_max_span = 0.15; // s: 参与差分的最老样本时距上限
    // ---- IMU 零偏在线估计 (L11) ----
    int    imu_calib_samples = 200;  // 静止标定窗口样本数
    double static_gyro_std = 0.02;   // 静止判据: gyro 标准差(rad/s)
    double static_accel_std = 0.15;  // 静止判据: ‖acc‖ 与 g 的偏差 / acc 标准差(m/s^2)
    double gyro_bias_gain = 1.0;     // 陀螺零偏在线增益
    double gyro_bias_max = 0.5;      // 陀螺零偏上限(rad/s)
    double acc_bias_gain = 0.5;      // 加速度零偏在线增益
    double acc_bias_max = 5.0;       // 加速度零偏上限(m/s^2)
    bool   use_gravity = true;       // 用重力方向做 roll/pitch 校正
    double gravity = 9.81;
    double gravity_gain = 0.05;      // 重力校正融合增益
};

// ==================== 全局重定位配置 ====================
struct GlobalLocalizeConfig {
    double min_score = 0.5;          // 命中最低分
    double relocation_fitness = 0.85; // 冷启动接受线: 低于此值宁可保持 LOST 也不给假位姿
                                       // (2026-10-17: 曾用 min_score*0.9=0.45, 0.68 的弱
                                       //  重定位被反复接受 -> 僵尸循环: 接受->10s判丢->再接受)
    int    top_k = 5;                // 全局重定位多候选数
    // ---- 一阶段: 网格搜索恢复 (替代原 27 起点有界恢复) ----
    // 以当前位姿为中心, 扫描对工作图 2D 栅格做暴力平移×旋转搜索 (哈希/稠密栅格
    // 打分, 不用 GICP), 取前 K 个候选做 GICP 精配; 接受线 = relocation_fitness。
    // 旧实现: ±1.5m/±10° 共 27 起点, 每点一次完整 GICP (170ms~1.8s), 3s 预算内
    // 跑不完, 且搜不到 2~3m 级的位姿误差 —— 实机"永远恢复不了"的根因之一。
    double grid_radius = 6.0;         // 平移搜索半径 (m)
    double grid_cell = 0.3;           // 工作图 2D 栅格边长 (m)
    double grid_step_xy = 0.4;        // 平移搜索步长 (m)
    double grid_yaw_step_deg = 8.0;   // yaw 搜索步长 (deg), 覆盖 ±180°
    int    grid_candidates = 6;       // 粗筛后做 GICP 精配的候选数
    double grid_min_score = 0.35;     // 粗筛最低命中率 (低于此不进精配)
    // 恢复候选合理性 (2026-12-03): 网格恢复只看几何重合度, 会在货架/实心结构里
    // 锁到"机器人走进货架"的解 (实机 13:16 假锁进货架). 候选位置周围 3×3 格中
    // 被占据的格数 >= grid_solid_cells 判为落在实心区, GICP 前后都剔除。
    // <=0 = 关闭该检查。
    int    grid_solid_cells = 6;
    // fitness 相近时优先离预测位姿近的候选: score = fitness - near_weight·dist/R。
    // 0 = 只看 fitness (旧行为)。
    double grid_near_weight = 0.03;
    // 长走廊退化处理见 corridor_monitor (CorridorConfig): 状态机 + 后台沿轴搜索,
    // 不再用"窄窗网格"补丁. 见 include/algorithms/localization/corridor_monitor.h.
    int    retry_interval = 30;      // 丢失后重定位尝试间隔(帧, 节流)
    double voxel_resolution = 0.3;   // 精配准降采样
    double icp_max_corr_dist = 2.0;
    double icp_fitness_thresh = 1.0;
    int    icp_max_iter = 32;
    // 精配准局部子图半径(m): 全局重定位只需要候选附近的结构.
    // 全图上给每个候选跑 GICP 是重定位 20~45 s 的主要来源; 0 = 不裁剪(旧行为).
    double reloc_submap_radius = 30.0;
    // seed 帧防漂门限: 种子帧的 ICP 结果相对种子位姿的允许漂移.
    // 超过就判 seed 失败, 保持 INIT, 而不是"滑过去当成定位成功".
    // (2026-10-25: 之前硬编码 1.0m/15°, 实测拉偏 1m 后 ICP 能滑 0.84m
    //  并以 fitness 0.96 "锁定"在错位姿上 -> 假定位.)
    double seed_max_drift = 1.0;       // m
    double seed_max_yaw_deg = 15.0;    // deg
    // 种子"邻域最优性"校验: 在 ±trans / ±yaw 的候选里做同一帧匹配, 若有明显更优解,
    // 说明种子落在局部最优(实车: 偏 0.5m 也能拿 0.9+ 分), 宁可拒绝等人工也不锁死。
    bool   seed_neighbor_check = true;
    double seed_check_trans_m = 0.5;
    double seed_check_yaw_deg = 5.0;
    double seed_check_margin = 0.03;
    // ScanContext
    int    sc_num_rings = 20;
    int    sc_num_sectors = 60;
    double sc_max_radius = 80.0;
    double sc_min_radius = 2.0;
    double sc_dist_thresh = 0.4;
    double sc_candidate_ratio = 0.3;
    // ScanContext 描述子的高度截断(m): 取每格最大高度前先截到该值.
    // 本机雷达俯装, 远处点在不同帧/不同距离下高度差异极大, 不截断会导致
    // "同地点"描述子距离 >1 (阈值 0.4), 全局重定位永远召回失败.
    double sc_z_cap = 4.0;
    int    sc_min_overlap_cells = 60;  // 掩码距离至少要比较这么多格子(重叠不足则不可信)
    // true = 用"覆盖率给地点打分"代替描述子召回 (物理判据, 无描述子口径问题;
    // 单次 ~1~1.5s/365 地点, 后台线程). false = 用 ScanContext 描述子.
    bool   sc_use_coverage_score = true;
    // ---- 描述子库建库参数 (2026-11-26) ----
    // 库必须和查询"同口径": 查询是单帧扫描(雷达系->车体系->水平系), 所以库也按
    // 关键帧位姿**从全局图切一个视野**再算描述子, 而不是直接拿建图关键帧的原始点云
    // (那批点云是累积图、被 voxel/高度带裁过, 与单帧扫描系统性不同 -> 实测同地点
    //  描述子距离 0.75~0.81, 阈值 0.4, 召回不到).
    double sc_db_radius = 30.0;      // 每个地点的模拟视野半径(m)
    double sc_db_spacing = 5.0;      // 位姿抽稀: 互相至少隔这么远(m)
    int    sc_db_max_places = 800;   // 库条目上限
    // true = 用"从全局图切视野"建库(点位密集但无遮挡); false = 用建图关键帧原始点云
    // (真实扫描, 有遮挡). 两者都要和查询端**同样的降采样/高度带**才可比.
    bool   sc_db_from_map = false;
    // 车体->水平系的旋转 (row-major 3x3): 描述子只对"绕 z 的旋转"不变, 而本机内部
    // 坐标系是俯装的(雷达/IMU 倾斜 ~39°), 直接算描述子会同时混进俯仰 -> 同地点
    // 距离也过不了阈值, 列偏移也不再等于世界 yaw. 两边都先转到水平系再算.
    std::array<double, 9> sc_level_r{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
    // BBS (branch-and-bound) 分支定界 2D 全局搜索
    // 安装角 (base<-lidar 的 rpy, 度)。BBS 的 2D 搜索要求"水平安装":
    // 先把扫描与地图都转到 base(车体)系再投影, 最后把结果换回雷达系。0 = 不转换。
    // **首选**: base<-lidar 旋转矩阵(行优先9元素), 由 ROS 层从 TF 直接注入,
    // 彻底避免欧拉角顺序歧义(URDF rpy / Eigen eulerAngles / 打印顺序 三套约定)。
    std::array<double, 9> bbs_mount_r{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
    double bbs_mount_roll_deg = 0.0;
    double bbs_mount_pitch_deg = 0.0;
    double bbs_mount_yaw_deg = 0.0;
    double bbs_z_min = -1.0;          // 参与 2D 投影的 z 下界(m)
    double bbs_z_max = 1.0;           // z 上界(m)
    int    bbs_theta_bins = 60;       // 航向离散数
    int    bbs_max_levels = 6;        // 金字塔最大层数
    double bbs_min_points_per_cell = 5.0;  // 单格命中密度归一化上限
    // FPFH-RANSAC 6DoF 全局重定位
    // 注意: FPFH 自己用 fpfh_voxel_resolution, 不要复用 BBS 的 voxel_resolution(0.3);
    // 8m 特征半径在 6M 点地图上会把邻域放大到几万点, aarch64 实测数小时跑不完.
    double fpfh_normal_radius = 1.0;  // 法向估计半径(m)
    double fpfh_feature_radius = 3.0; // FPFH 特征半径(m)
    double fpfh_voxel_resolution = 1.0; // FPFH 专用降采样(m); <=0 时回退 voxel_resolution
    int    fpfh_threads = 2;          // Normal/FPFH OMP 线程数 (0 = 全部核心)
    int    fpfh_max_iter = 5000;      // RANSAC 最大迭代 (50000 在 25 万点地图上单场景 >10 min;
                                       // 有 .scdb 时优先用 scan_context, FPFH 只做无库兜底)
    double fpfh_inlier_fraction = 0.25;
    // 全局重定位单次预算(ms): 超了就带着已有候选返回, 不能无限跑
    int    reloc_budget_ms = 5000;
    double fpfh_similarity = 0.9;     // 预拒绝相似度阈值
    // RANSAC 随机子集种子: 0 = 用时钟(生产默认, 每帧采样不同 -> 多候选);
    // 非 0 = 固定种子, 用于可复现的回归测试/A-B (采样相同 -> 结果确定).
    uint32_t random_seed = 0;
    // 三角形描述子地点识别 (triangle_desc): 纯内存, 无落盘缓存.
    TriangleRelocConfig triangle;
};

// ==================== 位姿融合 (pose_fusion) ====================
// 把"配准结果(观测)"变成"位姿(状态)"的那一步. direct=直接采用(旧行为),
// eskf=IMU/odom 推进 + 带协方差观测做增益修正 (单帧修正有界, 防止 1m 级跳变).
struct PoseFusionConfig {
    double gain_trans = 0.6;              // 位置增益上限 (0~1)
    double gain_rot = 0.8;                // 旋转增益上限
    // 平移观测更新方式 (2026-11-30 长走廊):
    //   0 = legacy: 按世界轴取 cov 对角线 (旧行为)
    //   1 = directional: 在平移协方差的特征基里逐方向做增益 —— 沿廊弱方向自动降权,
    //       横向照常修正; 不需要 trans_cov_floor_ratio 那套"放大协方差"的间接手段
    //   2 = shadow: 两种都算, 只用 legacy, 差异写诊断 (上线前的对照观察)
    int    trans_update_mode = 0;
    // (2026-12-02) yaw 不再用固定增益互补滤波 (旧 yaw_gain=0.05 已删):
    // yaw 与 roll/pitch 一样按协方差取增益 K = P/(P+R), R 来自匹配 Hessian 的 yaw 块;
    // 并把陀螺残余零偏作为状态 b_yaw 估计 (随机游走), 用 yaw 新息吸收"持续同向"的偏差。
    // 旧实机现象: 匹配每帧正确地要求 +0.12° 修正, 但 5% 固定增益只采纳 0.006°,
    // 陀螺漂多少 yaw 就漂多少 (YawTrace: yaw_pf2 贴着 yaw_guess 而非 yaw_res)。
    double max_correction_trans = 0.15;   // 单帧最大平移修正 (m)
    double max_correction_rot_deg = 3.0;  // 单帧最大旋转修正 (deg)
    double gravity = 9.81;                // 重力加速度 (m/s^2), 用于 up_body 自动估计
    double gravity_tol = 0.5;             // 加速度模长与 g 的容差 (m/s^2)
    // 机体系 up 方向 (IMU 系): 由安装外参参数给出 (URDF/TF/启动参数注入);
    // false 时用加速度自动估计. 偏航角速度统一 = ω·up_body (slam_types.h: imuYawRate).
    V3D    up_body = V3D::UnitZ();
    bool   up_body_valid = false;
    // 杆臂 (传感器系, slam_types.h: leverArmSensorFrame): 位置积分的 ω×ρ 轨道项,
    // 与 EkfMotionPrior 同源; false = 未注入, 保持旧行为.
    V3D    lever_arm = V3D::Zero();
    bool   lever_valid = false;
    M3D    r_base_lidar = M3D::Identity();  // 体系速度(base系) -> 传感器系
    double trans_cov_floor = 0.02;        // 匹配平移协方差下限 (m^2)
    double rot_cov_floor = 0.001;         // 匹配旋转协方差下限 (rad^2)
    double process_trans = 0.05;          // 每帧位置过程噪声 (m^2)
    double process_rot = 0.01;            // 每帧旋转过程噪声 (rad^2)
    double chi2_gate = 20.0;              // 新息卡方门控 (6DoF, 99.9%≈22.5); 0=关
    double max_odom_speed = 3.0;          // odom 速度物理上限 (m/s)
    // odom 速度观测的窗口差分 (2026-12-03, odom_vel_window.h; 与 MotionPriorConfig 同名项同义)
    double odom_vel_min_span = 0.08;      // s
    double odom_vel_max_span = 0.15;      // s
    bool   reject_in_place_trans = true;  // 原地旋转时丢弃匹配的平移分量
    double in_place_yaw_step_deg = 2.0;   // 判定"原地旋转"的单帧航向变化阈值 (deg)
    // ---- odom 打滑门控 (打滑是常态: odom 不删, 只连续降权) ----
    double slip_ratio_lo = 0.5;           // |d_pose|/|d_odom| 低于此开始降权
    double slip_ratio_hi = 2.0;           // 高于此开始降权
    double slip_yaw_thresh_deg = 20.0;    // odom 横摆率与陀螺横摆率差的阈值 (deg/s)
    double odom_weight_min = 0.05;        // 权重下限 (保底, 不归零)
    // 2026-12-02 长走廊: 平移退化帧里"位姿没动"不能当成轮子打滑 —— 那正是
    // 匹配沿轴不可观测、位姿被冻住的时候; 这时必须以 odom/IMU 为主。
    // trans_ratio 低于此值时**暂停**位姿-odom 打滑门控 (横摆一致性门仍生效)。
    // <=0 = 关闭该行为 (恢复旧逻辑)。
    double degenerate_trans_ratio = 0.06;
    // ---- 相对观测的连续性保护 (LIO 复位/模式切换/丢帧) ----
    double rel_max_gap = 0.6;             // 两帧相对观测最大时间间隔 (s)
    double rel_max_step = 3.0;            // 单步相对位移上限 (m), 超过视为跳变
    double rel_chi2_gate = 16.0;          // 相对观测卡方门限 (3DoF, 99.9%≈16.3); 0=关
    // 激光位移速度观测噪声 (m/s): 相邻两次被接受匹配的位移 -> 体系速度.
    // odom_mode=none 时这是融合层**唯一**的速度来源 —— 没有它, 位置只能靠每帧限幅
    // 修正挪动 (0.15 m/帧 ≈ 0.75 m/s), 1~2 m/s 的推行必然落后 (2026-11-23 实车).
    // 有 odom 时 (50Hz, r=0.15) 它权重自然较低, 只做补充. 0 = 关闭.
    double match_vel_r = 0.3;
    // 只有平移可观性不低于此值时才用"匹配位移"当速度观测 (trans_ratio = λmin/λmax)。
    // 走廊里匹配沿轴滑移, 匹配位移不是速度; 喂进滤波器会形成正反馈。
    // 1.0 = 关闭该门 (任何帧都喂, 旧行为); 0.10 = 只喂几何良好的帧。
    double match_vel_min_ratio = 0.10;
};

// ==================== 健康监测 ====================
enum class MonitorLevel { INIT = 0, CREDIBLE = 1, DEGRADED = 2, LOST = 3 };

struct MonitorInput {
    MatchResult match;
    PoseStamped pose;
    double time = -1.0;
    double nees = -1.0;   // 归一化估计误差平方(Mahalanobis), <0=无效
};

struct MonitorConfig {
    bool   enabled = true;
    double credible_fitness = 0.75;  // >= 判 CREDIBLE
    double lost_fitness = 0.5;       // < 判 DEGRADED, 连续 patience 次判 LOST
    // 2026-11-29: 定位降级线。对底图支撑 < degraded_fitness 连续 patience 个 1Hz tick
    // -> 定位降级 -> 子图桥接(子图锚定)。阈值链: lost < degraded < credible。
    double degraded_fitness = 0.70;
    // 状态机唯一使用的两个连续帧计数器：
    //   INIT -> LOCALIZED 需要连续 localized_patience 帧健康；
    //   INIT/LOCALIZED -> LOST 需要连续 lost_patience 帧不健康。
    // 原 mediocre_patience / lost_patience_low / coast_patience 已合并到 lost_patience。
    int    localized_patience = 3;   // 连续健康帧数 -> LOCALIZED
    // 种子观察窗: 刚进入 LOCALIZED 的前 N 帧, 仍要求 fitness >= relocation_fitness
    // (而不是只要求 >= lost_fitness)。撑不住就退回 INIT —— 专治
    // "0.80~0.84 的局部自洽假锁": 假锁撑不过观察窗, 真锁不会掉。0=关闭。
    int    scrutiny_frames = 0;      // 默认关闭: 本站稳态 fitness 0.80~0.87, 用 0.85 复核会抖动
                                     // (实机 2026-11-21); 设备上如需可设 ~10 (~1s @10Hz)
    // 弱证据锁定 (2026-12-04): 初始化阶段, 低分 (被点数打折) 但被接收、且不打折的覆盖率
    // >= relocation_fitness 的帧记 +1, 没有证据的帧记 -1 (不为负), 收支累计到这个值即锁定
    // LOCALIZED (不进观察期); 验证率高于一半才攒得起来.
    // 轿厢等封闭小空间经 0.4m 体素降采样后得分上限 ~0.15, 到不了恢复线; 但扫描被地图
    // 解释 98% 以上, 位姿持续被验证. 0 = 关闭 (只认强证据).
    int    weak_lock_frames = 30;
    int    lost_patience = 100;      // 连续不健康帧数 -> LOST
    int    window_length = 20;       // windowed: 滑窗长度
    double window_std_k = 2.0;       // windowed: 均值±kσ 门限
    double max_trans_step = 1.0;     // 单帧位移跳变门限(m)
    double max_yaw_step_deg = 20.0;  // 单帧航向跳变门限(deg)
    double nees_threshold = 50.0;    // NEES 滑窗均值超此判不一致(DEGRADED)
};

// ==================== 配准接受判据 (s2m accept) ====================
struct AcceptConfig {
    // 0=仅覆盖率; 1=残差+多帧一致性
    int    mode = 1;
    double min_coverage = 0.5;       // 覆盖率门限
    double residual_margin = 0.10;   // 残差相对改善阈值
    int    consistent_frames = 2;    // 修正方向连续一致帧数
    bool   mahalanobis_gate = true;  // 用匹配协方差做 Mahalanobis 门控(抑制离群)
    double mahalanobis_chi2 = 16.81; // 6DoF 99% 卡方阈值
    // 协方差下限：GICP 的 cov 来自残差平方，容易把“正常但稍大的修正”
    // 误判成离群；这里给平移/旋转一个物理下限。
    double mahalanobis_trans_floor = 0.20;  // m
    double mahalanobis_rot_floor = 0.05;    // rad
    // 协方差 floor 的参考对应点数: 少于该值时按比例放宽门限
    int    mahalanobis_ref_points = 500;
    // 连续拒绝 (coast) 后马氏门限按 ×(1 + k·coast) 放宽. 预测一旦偏出门限, 即使匹配
    // 一直正确也永远被拒 -> 死锁 (2026-11-23 实车: 1.9m 创新量 d²=17.5 对门限 16.81,
    // 卡死到人工重锁). k=0.5: coast=1 过 1.5 倍, coast=4 过 3 倍. 0 = 关闭.
    double mahalanobis_coast_widen = 0.5;
    // 单帧位置创新量 (匹配位姿 - 预测位姿, m) 的绝对上限, 同样按 √(1 + k·coast) 放宽.
    // 协方差门限在点云充分时允许 ~1.9m, 挡不住两个相似结构之间 0.5~0.9m 的"中间解"
    // (实车推车: 把输出位姿拽歪, 来回跳). 0 = 关闭.
    double max_trans_innov = 0.6;
    // 2026-12-02 长走廊: 平移退化帧 (trans_ratio < 此值) 里, max_trans_innov 只
    // 约束**可观测方向**的位移; 沿弱轴的位移不参与绝对上限 —— 那里本来就不可观测,
    // 拿 0.6m 卡会把唯一可能的沿轴解每帧拒掉, 位姿冻结后判丢 (2026-12-02 18:15 实机)。
    // <=0 = 关闭该行为 (各向同性, 旧逻辑)。
    double degenerate_trans_ratio = 0.06;
    // 2026-12-03 锚回: 沿弱轴的新息上限按**预测沿轴不确定度**放宽 (k·σ_pred),
    // 不用固定米数 —— 走廊里 P 随过程噪声增长, 出走廊/特征处的新息就是累计漂移,
    // 固定 0.6m 会把它拒掉, 位姿锚不回来。0 = 关闭 (只用 max_trans_innov)。
    double anchor_innov_sigma = 3.0;
    // 旋转新息绝对上限 (deg): 不依赖协方差 —— 弱观测区协方差被放大后
    // Mahalanobis 门控会放过 72° 这类错误解 (2026-11-26 实机丢定位).
    double max_rot_innov_deg = 25.0;
    // 退化方向部分更新: 用 JtJ 特征分解把修正量按可观测度缩放.
    // 弱观测方向(eig < ratio_soft*eig_max)增益趋 0 => 只信先验, 不再让
    // "沿长墙滑动"这类退化解整体生效 (旋转时对应点集中在单面墙的典型失效).
    bool   degeneracy_partial_update = false;
    double degeneracy_ratio_soft = 0.05;    // 软门限: 特征值比低于该值逐步忽略
    // ---- 冻结逃逸 (2026-11-25) ----
    // 现场/回放复现: 位姿偏出 max_trans_innov 之后, 匹配每帧都能稳定找到同一个正确
    // 位姿, 但单帧修正超标被永久拒收 -> 速度先验衰减 + odom 被判 slip -> 位姿冻在
    // 原地, 只剩重定位试探(帧率从 10Hz 掉到 1.4Hz), relocalizer=none 时永不恢复.
    // 这里只在"连续 N 帧匹配结果彼此一致"时放行一次, 把位姿放回去.
    // 不新增 fitness 门限(沿用 min_coverage), 更不看点数.
    bool   escape_enabled = true;
    int    escape_frames = 6;         // 需要连续一致的被拒帧数
    int    escape_min_coast = 8;      // 先连续拒绝这么多帧才允许逃逸(不和正常门控抢)
    double escape_consist_trans = 0.20;     // 相邻两帧匹配位姿允许差(m)
    double escape_consist_rot_deg = 5.0;    // 相邻两帧匹配姿态允许差(deg)
    double escape_max_spread = 0.45;        // 候选相对首个候选的最大离散(m)
    double escape_max_jump = 8.0;           // 单次逃逸的最大位移(m), 防跨图乱跳
    double escape_cooldown_s = 3.0;         // 两次逃逸最小间隔(s), 防两个解之间来回跳
};

// ==================== 地面/平面约束 ====================
// 用"地图地面模型"把位姿约束到地形: 平地锁 z/roll/pitch, 坡道自然跟随。
// 仅用实时扫描是恒等式(无约束), 必须相对地图地面推理。
struct PlanarConstraintConfig {
    std::string mode = "none";   // none | lock_zrp | ground_plane
    double z = 0.0;              // lock_zrp: 目标高度(m)
    double sensor_height = 0.0;  // 传感器离地高(m); <=0 用首帧自动标定 (仅 scan_plane 参考)
    double cell = 1.0;           // 地面模型网格单元(m)
    double ground_band = 0.3;    // 地面点带厚度(m, 取每格最低点附近为地面)
    double max_tilt_deg = 35.0;  // 地面法向与竖直夹角上限, 超过则本帧不约束(异常/跳变)
    double max_correction_deg = 15.0;  // 单帧允许修正的最大倾角(超过视为跳变, 跳过)
    // ---- ground_plane: 车体系地面估计 ----
    int    floor_min_points = 80;   // 车体系地面带最少点数, 不足则判"地面不可观测"
    double max_z_step = 0.30;       // 单帧 z 修正限幅(m); |dz|>5m 视为异常, 整帧不修 z
    double ground_spread = 0.15;    // 邻域地图地面高度离散上限(m), 超过则地图地面不可信
};

// ==================== 绝对约束融合 (L19) ====================
// GNSS/UWB/反光标/二维码等绝对观测, 以"门控互补融合"接入定位(防跳变).
struct AbsoluteConfig {
    bool   enabled = false;
    double window = 0.5;         // 观测有效窗口(s, 超过则忽略)
    double alpha = 0.5;          // 融合权重 (0~1; 有平滑器时由平滑器统一)
    // (2026-12-05) 原此处的 max_trans "平移创新门限" 自 a46802a 起就没有任何代码使用, 已删除.
    // 核心不对绝对观测做创新门限: 错观测的完整性要在观测源头保证 (>=3 块反光板的残差自检).
    double max_yaw_deg = 30.0;   // 航向门限: 超此丢弃(deg)
    // 方向性采纳 (2026-11-30 长走廊/反光板): 绝对观测的协方差可能各向异性
    // (同一横截面的反光板: 横向很准, 沿视线方向很弱)。只跟随 σ<=sigma_max 的方向,
    // 弱方向交给其它源 —— 否则一次绝对观测会把沿廊位置也拽过去。
    double sigma_max = 0.4;      // 平移方向采纳上限 (m)
    double yaw_sigma_max = 0.10; // yaw 采纳上限 (rad ≈ 5.7°)
    double reset_trans = 0.5;    // 修正量超过此值: 完整重锚 (reset 先验/融合/子图)
    // 绝对强锚 (2026-12-05, 电梯期间 2D 激光 AMCL): 被本帧消费的绝对观测若平面内所有方向的
    // sigma <= strong_sigma 且航向 sigma <= strong_yaw_sigma, 本帧位姿就算由它支撑 —— 算强证据
    // (INIT 中连续 localized_patience 帧锁定, LOCALIZED 中不计丢失), 不看 3D 匹配的得分.
    // 轿厢里 3D 匹配 fitness ~0.13, 只有这条通路能让位姿被认可. 任一 <= 0 = 关闭.
    // 取值: AMCL 收敛后平面 sigma 3~11cm、航向 1~3deg (0.02~0.05rad).
    double strong_sigma = 0.15;      // m
    double strong_yaw_sigma = 0.06;  // rad (≈ 3.4°)
    // 可信绝对观测 (反光贴) 非电梯期间的单帧修正限幅: 首次锚定误差可达 1~2m,
    // 不能单帧硬重锚跳变 (回放无 AMCL 首次看到贴纸 1.2m 一帧跳); 按每帧最大步长渐进拉回.
    // <=0 关闭限幅 (恢复旧行为).
    double trusted_max_step = 0.35;       // m / 帧
    double trusted_max_yaw_deg = 2.0;     // deg / 帧
    // ---- 长走廊弱轴 2D 绝对观测: 多帧一致性 + 按协方差注入 (2026-12-22) ----
    // 多帧一致性确认 (confirm_frames/consistency_m/timeout) 保留; 不再用 reset_trans 硬拒绝
    // 或固定步长限幅: 确认后按 2D 协方差注入 ESKF, 新息过大按 Cauchy 平滑放大 R
    // (robustAbsCovScale), 增益由 P/(P+R_eff) 自然决定渐进修正. 独立开关见
    // localization.corridor.use_2d_assist.
    int    corridor_weak_confirm_frames = 2;    // 连续一致帧数
    double corridor_weak_timeout_s = 2.5;       // 超过该间隔重新计数
    double corridor_weak_consistency_m = 0.5;   // 相邻原始沿轴修正差异上限 (m)
    double corridor_weak_robust_scale = 0.25;   // 已废弃: 新流程由时序/运动/offset 门限替代 (保留键)
    double corridor_weak_gain_max = 0.10;       // direct 回退单次最大增益; ESKF 走 max_step/协方差
    double corridor_weak_max_offset_m = 2.0;    // 走廊弱轴残差硬上界 (m), 超过按坏观测拒收
    double corridor_weak_min_sigma_m = 0.15;    // 走廊弱轴观测 sigma 下限 (m)
    double corridor_weak_max_step_m = 0.25;     // 走廊弱轴单次确认更新的步长上限 (m)
};

// ==================== 地图维护 (map_maintainer) ====================
// 非破坏性: 冻结原始地图, 将"变化"以叠加层(overlay)形式记录, 配准目标=原图+叠加层.
struct MaintainerConfig {
    double fitness_trigger = 0.5;    // fitness 低于此判为环境变化
    double min_keyframe_dist = 1.0;  // 叠加关键帧最小间距(m)
    int    min_confirm = 2;          // 连续确认帧数(抑制误检)
    double radius = 60.0;            // 叠加层按位姿取用半径(m)
    double voxel = 0.3;              // 叠加层体素(去重)
    double cell = 10.0;              // 叠加层空间分块边长(m)
    int    persist_hits = 3;         // 体素需被观测到的最少次数才并入(2026-11-26: 1->3 动态过滤)
    int    refresh_frames = 0;       // 每 N 帧用叠加层刷新全局重定位器 (0=关闭)
    int    decay_frames = 0;         // 叠加层体素超过该帧数未再观测则移除 (0=不衰减)
    // ---- A 阶段: 体素可信度 w (方案 v3 §3) ----
    // w 是每个 overlay 体素的"高可信几何"权重: 被观测为占据 +8, 被自由空间雕刻 -8,
    // 0 时删除该体素。**参与决策**: 匹配目标按 target_w_min 过滤 (T2), 低 w 的
    // 动态/未确认结构不参与匹配。
    // ---- W (持久度) 的公开刻度是 0～1 (2026-12-26, 任务书 2.2)。255 格的整数运算只在 map_evidence.h 里。
    // 下面的类默认就是旧刻度的 128/255 与 1/255; YAML 里的旧值由 map_weight_config 按层换算。
    double persistency_anchor = map_evidence::kDefaultAnchorW;     // 旧 128
    // ---- w 的计票单位 (同一个体素在每个单位内最多 +1) ----
    // 0=frame(每帧) 1=view(每次重新进入视野) 2=session(每个任务会话) 3=day(每个自然日)
    // frame 与扫描频率耦合, 只用于 A/B; 2026-11-25 起一律 view: w ≈ "重新进入视野几次确认过".
    int    persistency_unit = 1;
    double persistency_hit_gain = map_evidence::kOneTickGain;      // 旧 1: 每个单位加多少 (= 满强度一票: 观测正好落在地图点上)
    // ---- view (计票单位 1) 的定义 (2026-12-02) ----
    // 位姿相对上一个视角位移 >= view_min_trans (m) 或旋转 >= view_min_rot_deg 才算新视角;
    // 原来硬编码 0.2m/2°: 走廊里 0.5m/s 每秒就是 2~3 个"视角", 同一个错位姿 6s 就能把
    // 刚提交的墙抬到 anchor (match_w_min), 然后它就"合法地"进匹配目标自证。
    // hit 与 free 对称 (同一个视角推进): 鬼影/判死的衰减也按同样的视角间距计票。
    // 位姿一直不越过这两个阈值 (原地打转/小于 2m 的往返) = 没有新视角: 不确认也不衰减。
    // <= 0: 回落到历史值 0.2m/2°。
    double view_min_trans = 2.0;
    double view_min_rot_deg = 30.0;
    // ---- w 证据模型 (2026-11-27, 移植 ELite 式 5/6; docs/architecture/SCHEME_PERSISTENT_MAP.md §3) ----
    // 一票的强度随"观测到地图点的距离 x"指数衰减, x → 1.2σ 时归零 (中性)。不再有
    // "落在体素里就记满票"的硬边界 —— 那个体素边界正是底图被侵蚀的根源 (实机 3 分钟
    // 判死 1.06 万点): free 票对掠过墙面 30cm 内的射线全记满, 命中票却只认与地图点同体素。
    double persistency_sigma_hit = 0.0;     // 占据证据 (扫描端点) 的距离尺度 σ_o (m)。
                                             // <=0: 自动 = voxel·5/6 -> 证据在 1.2σ = voxel = inlier_dist 处归零,
                                             // 即"账本的命中"与"匹配器的内点"是同一个距离判据
    double persistency_sigma_free = 0.0;    // 自由证据 (射线采样点) 的距离尺度 σ_f (m)。
                                             // <=0: 自动 = voxel/6 (0.3 体素 -> 5cm: 只有贴着地图点经过的射线才算)
    int    persistency_miss_confirm = 3;    // 连续 free 证据帧数 -> 判定消失(去抖)
    int    persistency_miss_action = 0;     // 0=删除  1=按 persistency_hit_gain 递减
    int    persistency_session_hours = 12;  // 会话超时自动换新(防长期不重启)
    bool   shadow = true;            // true: w 只用于 persistency_cov 观测, 不影响定位/插入
    // 写图要求的最小"诚实覆盖率" (res.fitness_all: 分母是动态滤除前的可见点)。
    // 2026-12-02: 非桥接态写图只保留这一个覆盖率下限 (原来 anchored/tracking 两个 0.85
    // 和 anchor_min_ratio 0.5 都是同一个覆盖率判了三遍)。
    double write_min_fitness = 0.60;
    // 写图要求匹配残差小 (rmse = 平均最近邻距离, m): 位姿不确定时不落图。
    // 0 = 关闭该条。
    double max_rmse = 0.20;          // 2026-11-25 实测校准: 0.3 体素 rmse 地板 ~0.14, 0.06 全拒
    // 参与匹配的最低可信度: w < 此值的 overlay 点只当"虚影", 不进匹配目标。
    // 默认 = persistency_anchor(128): 只有被反复确认(≈16 个 view)的结构才参与定位。
    double match_w_min = map_evidence::kDefaultMatchWMin;   // 旧 128
    // 旧即时升格的兼容开关 (2026-12-27, 任务书 2.2; 默认关)。match_w_min = 0 现在只关闭新点的附加门,
    // 新提交的点仍要达到底图的基础门 (64/255) 才进匹配目标, 与重启后的载图门一致。
    // 打开后恢复旧行为: match_w_min = 0 时入账即进匹配目标。
    bool   legacy_match_w_min_zero_immediate = false;
    // ---- 变化学习 (2026-12-27, 任务书 5.1、5.2; P3) ----
    // 三档: 0 = off (代码默认: 保留已存的 V, 不学习, 不用 V 调整匹配) / 1 = observe (内存里旁算,
    // 不提交) / 2 = apply (发布 V 与资格, 易变结构退出匹配和锚资格)。
    int    volatility_mode = 0;
    double volatility_half_life = map_evidence::kVolatilityHalfLife;   // 有效比较次数的半衰期 (任务书 5.1: 8)
    float  volatility_enter = map_evidence::kVolatilityEnter;          // V 到这里确认易变 (0.6)
    float  volatility_exit = map_evidence::kVolatilityExit;            // V 回到这里解除易变 (0.2)
    double volatility_range = map_evidence::kVolatilityRangeM;         // 学习半径 (m): 只统计这个距离内的证据
    bool   override_base = false;    // 叠加层压制同位置的原图点(处理"结构被移除/被替换")
    double delta_min = 0.3;          // 只沉淀"离原图 > 该距离(m)"的新结构(变化增量)
    int    novel_min_cluster = 3;    // 新结构最小簇(26 邻域内本帧新颖体素数, 含自身)
    int    carve_stride = 20;        // 自由空间雕刻时扫描点抽样步长
    double base_voxel_w = map_evidence::kDefaultBaseW;       // 旧 128: 统一工作图 Phase A: 底图体素初始 w (射线穿过可递减)
    double target_w_min = map_evidence::kDefaultTargetWMin;  // 旧 16: 匹配目标里 overlay 点的最低 w(0=不过滤):
                                     // 只让确认结构(固定物体)参与/压制, 动态与未确认忽略
                                     // (ELite 式4 的离散化; w 单位=hit_gain, 16=2 个计票单位)
    // ---- L13 位姿图维护 (可选) ----
    bool   pose_graph = false;       // true: 变化关键帧缓冲后用 GTSAM 位姿图平滑再写入
    int    pg_min_keyframes = 3;     // 触发一次位姿图优化的最少关键帧数
    // 叠加层容量上限 (体素). 超过后整体重置并告警, 防止长期运行无界增长.
    int    max_voxels = 400000;
    // ---- 插入门控 (规则 1~3) ----
    // LIO 相对观测与 S2M 的残差超过此值时不写入 (0=关闭该条).
    double max_insert_divergence = 0.2;
    // ---- 动态点剔除证据 (2026-12-01, 由 experimental.dynamic_removal 驱动) ----
    // 快照 = 最近被 free 证据删掉的**叠加层**体素 (!from_base)。这些体素代表
    // "之前有人/叉车/货箱，后来被射线穿过"的位置；当前扫描若又出现点，多半是移动物。
    // 只读快照, 不改账本语义; 关闭时完全不构建。
    bool   dynamic_enabled = false;
    int    dynamic_ttl_frames = 600;   // 体素被删后保留为"动态候选"的帧数
    int    dynamic_max_keys = 20000;   // 动态候选上限 (超出直接清空重建, 防无界)
};

// ==================== 动态点剔除 (experimental.dynamic_removal) ====================
// 默认关闭。shadow 只统计不删; apply 才真正在匹配前剔除落在动态体素里的点。
struct DynamicRemovalConfig {
    bool   enabled = false;
    bool   shadow = true;
    bool   apply_to_scan = true;      // 匹配前剔除当前扫描里的动态点
    bool   apply_to_target = false;   // 预留: 也剔除目标云里的动态点
    double voxel = 0.3;               // 与 maintainer.voxel 一致
    double max_removed_ratio = 0.6;   // 单帧删除比例超过此值 -> 判证据异常, 本帧不删
    double log_interval_s = 2.0;      // shadow/apply 统计日志节流
};

} // namespace rosiwit_slam
