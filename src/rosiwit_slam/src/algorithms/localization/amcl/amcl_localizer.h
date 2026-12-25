// ============================================================
// AMCL (自适应蒙特卡洛定位) — 仓库自实现, 不依赖 ROS 的 amcl 包. 2026-12-05.
//
// 用途: 电梯期间用 2D 激光对占据栅格维持定位 (轿厢内斜装 3D 雷达只能看到几条细线,
//       对 0.3m 体素底图 fitness ~0.13; 2D 激光在离地 0.19m 看到完整的三面墙).
//
// 算法与参数约定对照 ROS1 noetic amcl (已对着源码核对: amcl_laser.cpp / amcl_odom.cpp / pf.c / amcl_node.cpp /
// map_cspace.cpp) 与《概率机器人》:
//   运动模型   差速里程计模型 (odom_alpha1..4), 按《概率机器人》5.4.2, 噪声项与参考一致: 方差 =
//              alpha1 * 旋转量^2 + alpha2 * 位移^2 (表 5.6 是 alpha1 * |旋转量| + alpha2 * 位移), 且旋转量对
//              前进 / 倒车对称 (取 |角| 与 |角 - pi| 中小的那个) —— 倒车时 drot1 = ±pi 只是表示方式, 机体并没有转.
//   测量模型   似然场, 与参考一致: 每束 pz = z_hit*exp(-d^2/2sigma^2) + z_rand/range_max, 逐束立方后
//              求和 p = 1 + sum pz^3, 新权重 = 旧权重 * p; 束按 (n-1)/(max_beams-1) 等间隔抽稀
//   距离场     到最近障碍格的精确欧氏距离, 上限 2m (参考用优先队列求精确距离; 这里用 Felzenszwalb
//              平方距离变换, 线性时间), 越界按上限计
//   重采样     KLD 自适应粒子数 (kld_err / kld_conf, 每抽一个样本就检查停止条件), 参考默认每帧重采样
//   恢复       随机粒子注入, 比例 (1 - w_fast / w_slow - 死区) / (1 - 死区)
//              (w_slow / w_fast 是主模式平均似然的慢 / 快滑动平均)
// 与参考实现的有意差异 (都有实测依据, 见各配置项注释):
//   估计       后验单峰时取全体粒子加权均值, 多峰时取权重最大模式的均值 (均值漂移);
//              协方差取全体粒子的离散度 (多峰时变大, 上层据此不信). 参考取最大簇的均值与协方差,
//              多峰时会报出一个很小的协方差.
//   恢复       基线预热 / 隔帧注入 / 死区 / 统计量只看主模式 / 注入后不清零 (参考: 首帧就定基线,
//              每帧注入, 注入一次后清零 —— 从粗略种子起步后不久丢失时恢复不了, 见 recovery_* 注释)
//   重采样后给复制的粒子加小扰动 (resample_jitter): 车不动时运动模型没有散布, 否则粒子云几秒内贫化
//   默认参数   sigma_hit 0.1 (参考 0.2); update_min_d/a = 0 (参考 0.2m / 30deg: 车不动就不更新,
//              电梯里必须更新); max_beams 60 (参考 30); resample_interval 1 (参考 2)
// 随机数用固定种子 (可配置): 同样的输入结果可复现, 可单测.
// 只依赖标准库, 不依赖 ROS/PCL/Eigen.
// ============================================================
#ifndef ROSIWIT_SLAM__ALGORITHMS__LOCALIZATION__AMCL__AMCL_LOCALIZER_HPP_
#define ROSIWIT_SLAM__ALGORITHMS__LOCALIZATION__AMCL__AMCL_LOCALIZER_HPP_

#include <cstdint>
#include <random>
#include <vector>
#include "algorithms/localization/planar_scan_matcher.hpp"   // PlanarGrid, PlanarPoint

namespace rosiwit_slam
{

/// 占据栅格的似然场: 每格到最近障碍格中心的精确欧氏距离 (Felzenszwalb 平方距离变换).
class AmclMap
{
public:
    void setGrid(const PlanarGrid & grid);
    bool ready() const { return !dist_.empty(); }

    /// (x, y) 所在格到最近障碍格中心的距离 (m); 越界 / 未就绪返回 maxOccDist().
    double distanceAt(double x, double y) const;
    /// 射线 (x0,y0)->(x1,y1) 是否"先穿过障碍格、随后又离开障碍格继续走到终点附近".
    /// 终点前 margin 米内遇到障碍不算穿障 (那正是激光应命中的墙/轨道端面). 对所有地图障碍通用,
    /// 不区分障碍类型; 用来惩罚"地图说这里有障碍, 但激光却穿过去了"的位姿假设.
    bool rayPassesThroughObstacle(double x0, double y0, double x1, double y1, double margin) const;
    double maxOccDist() const { return max_occ_dist_; }

    /// 已知自由格 (0 <= data < 100) 的线性下标 —— 全局初始化与随机粒子恢复只在这些格里撒粒子.
    const std::vector<int> & freeCellIndex() const { return free_cells_; }
    const PlanarGrid & grid() const { return grid_; }

private:
    PlanarGrid grid_;
    std::vector<float> dist_;        // [iy * width + ix], 米
    std::vector<int> free_cells_;
    double max_occ_dist_ = 2.0;
};

struct AmclConfig
{
    // 粒子数 (KLD 自适应在此范围内)
    int min_particles = 500;
    int max_particles = 2000;
    // 随机粒子恢复: 主模式平均似然的慢/快滑动平均学习率 (任一为 0 = 关闭恢复);
    // 注入的粒子均匀撒在已知自由格上, 比例见 recoveryFraction()
    double recovery_alpha_slow = 0.001;
    double recovery_alpha_fast = 0.1;
    // 恢复基线的预热: 播种后先累计这么多帧, 再用当时主模式的平均似然初始化 w_slow / w_fast.
    // 参考实现在第一次更新时就初始化 —— 那时滤波器还没收敛, 基线很低; 之后 w_slow 以 alpha_slow
    // 缓慢爬升 (时间常数 1000 帧). 若这期间丢失, 丢失态的似然仍高于基线 -> 注入比例恒为 0,
    // 永不恢复 (实测: 播种 10 帧后搬走, 600 帧内没有注入过一个粒子). <= 0 = 参考实现的行为.
    int recovery_warmup = 30;
    // 注入节拍: 待注入期间每 period 次重采样注入一次 (1 = 每次都注入).
    // 连续注入时注入比例可到 0.9 以上, 落到正确位置的粒子在注入帧里的期望后代数只有
    // (1 - w_diff) * p / p_avg ~ 1, 很容易绝嗣 —— 实测连续注入 500 帧也没恢复, 粒子落到正确位置
    // 11 个都没繁殖起来 (参考实现的注释称之为 "spiraling off into complete randomness", 它靠
    // 注入一次后清零统计量来避免, 代价是一次爆发里落到正确位置的概率不到 1%).
    // 隔帧注入: 注入帧之间是正常重采样, 正确粒子的后代数是 p / p_avg (~15), 两三帧就接管.
    int recovery_inject_period = 2;
    // 注入死区: 主模式的平均似然相对基线下降超过它才开始注入 (0 = 参考实现的行为: 一降就注入).
    // 粒子云收紧 / 重采样会让平均似然有百分之几的起伏; 回放实测 (2026-12-05 现场图) 1.4% 的起伏
    // 触发了 1% 的注入, 之后自我强化到 30%.
    double recovery_min_drop = 0.15;
    // 差速里程计模型噪声
    double odom_alpha1 = 0.2;      // 旋转 -> 旋转
    double odom_alpha2 = 0.2;      // 平移 -> 旋转
    double odom_alpha3 = 0.2;      // 平移 -> 平移
    double odom_alpha4 = 0.2;      // 旋转 -> 平移
    // 似然场测量模型
    // laser_sigma_hit: ROS1 (noetic amcl_node.cpp) 与 Nav2 的默认值都是 0.2. 取 0.1 (离线实验用的值;
    //   实测位置偏差最小, 收敛速度与 0.2 相同):
    //   逐束立方后等效峰宽 sigma/sqrt(3) ~ 5.8cm; 再小 (0.05) 会被 0.05m 栅格的离散噪声
    //   (墙点到最近障碍格中心 0~3.5cm) 主导, 峰的位置会被格心吸附.
    double laser_sigma_hit = 0.1;   // m
    double laser_z_hit = 0.95;
    double laser_z_rand = 0.05;
    int laser_max_beams = 60;      // 参与打分的束数上限 (等间隔抽稀)
    double laser_range_max = 30.0; // z_rand 项按 1/range_max 计
    // KLD 自适应: 置信度 kld_conf, 误差 kld_err; 空间分箱 (也用作估计的核半径: xy 同, 航向固定 30 度)
    double kld_err = 0.01;
    double kld_conf = 0.99;
    double spatial_resolution_xy = 0.5;     // m
    double spatial_resolution_yaw_deg = 10.0;
    // 每隔多少次测量更新重采样一次 (参考实现默认 2, Nav2 默认 1)
    int resample_interval = 1;
    // 选择性重采样 (参考实现的 selective_resampling 选项, 默认关; 这里保持关): 权重还很均匀
    // (n_eff > resample_neff_ratio * N) **且后验单峰**时跳过本次重采样. 打开后静止漂移略小
    // (0.34 -> 0.04cm), 但收敛末期收紧变慢: 车动过之后航向误差 1.3s 时 1.5deg -> 2.0deg;
    // 不加"单峰"条件时全局初始化 + 原地旋转剪不掉错误模式. 抖动比例从 0.5 降到 0.1 之后,
    // 始终重采样的静止漂移已经只有 0.34cm/50 帧, 不需要靠它.
    // 若打开: 有随机粒子待注入、或多峰 (主模式权重 < selective_min_cluster_weight) 时仍然重采样 ——
    // 丢失时所有粒子似然都低、权重接近均匀, 正好满足"跳过"的条件, 而注入只在重采样里发生;
    // 几个候选模式权重相近时 n_eff 也高, 不重采样错误模式剪不掉.
    bool selective_resampling = false;
    double resample_neff_ratio = 0.5;
    double selective_min_cluster_weight = 0.9;   // 主模式权重低于此 = 多峰
    // 两次测量更新之间, 机器人至少移动/转动多少才更新 (0 = 每次都更新; 电梯里车不动, 必须 0)
    double update_min_d = 0.0;
    double update_min_a = 0.0;
    // 重采样抖动 (粒子滤波里常规的"正则化", 可关): 重采样复制出来的粒子加零均值高斯扰动,
    // sigma = jitter_ratio * 模式内标准差 (按协方差主轴各向异性), 夹在 [min, max] 之间.
    // 为什么需要: 车不动时运动模型不产生任何散布, 重采样只能在**已有**粒子里挑选. 实测 (单测
    // Stationary 场景, 关掉扰动): 不同粒子的数量每代 x0.6~0.9 (1528 -> 448, 8 代), 几秒内粒子云
    // 贫化成少数几个粒子, 估计从此冻结在那一刻粒子恰好所在的位置, 没法再细化.
    // 比例为什么是 0.1 (实测, 合成房间): 0.5 时粒子云被撑到似然峰之外 —— 平均似然从 45 掉到 32,
    //   协方差虚高到 14cm/2deg (贴着核心的强锚门限), 还会让恢复统计量误判"似然下降"而注入随机粒子
    //   (静止 57 帧后 sd 飙到 43cm/15.6deg). 0.1 时粒子云 3.8cm/0.78deg, 静止漂移 0.34cm/50 帧.
    //   下限 1cm/0.2deg 保证车动过之后仍有探索 (下限 0.5cm 时运动后航向收敛明显变慢).
    bool resample_jitter = true;
    double jitter_ratio = 0.1;
    double jitter_min_xy = 0.01;               // m
    double jitter_max_xy = 0.05;               // m
    double jitter_min_yaw_deg = 0.2;
    double jitter_max_yaw_deg = 1.0;
    // 随机数种子 (0 = 随机)
    uint64_t seed = 12345;
};

struct AmclEstimate
{
    bool valid = false;
    // 位姿估计: 后验单峰时 = 全体粒子的加权均值 (最优估计); 多峰时 = 权重最大那个模式的均值
    // (均值漂移 + 核内加权均值; 航向为圆均值). cluster_weight = 所取模式占总权重的比例.
    double x = 0.0, y = 0.0, yaw = 0.0;      // 地图系; yaw: rad
    // 协方差是**全体粒子**的离散度 (含其它模式): 多峰时变大 -> 上层不该信.
    double cov_xx = 0.0, cov_xy = 0.0, cov_yy = 0.0, cov_yaw = 0.0;
    // 所取模式内部的离散度 (单峰时即全体协方差), 供诊断/抖动尺度用.
    double cluster_cov_xx = 0.0, cluster_cov_xy = 0.0, cluster_cov_yy = 0.0, cluster_cov_yaw = 0.0;
    double cluster_weight = 0.0;
    int particles = 0;
    double n_effective = 0.0;                // 1 / sum(w^2)
    double avg_likelihood = 0.0;             // 本帧主模式的平均似然 (按旧权重加权; 恢复统计量用)
    // 扫描被地图解释的程度 = avg_likelihood / 全部参与打分的束都贴合时的似然 (0~1), 与环境无关的绝对量.
    // 它是**所报位姿 (主模式)** 处的解释度, 不是全体粒子的平均 (那会被远处的随机粒子稀释).
    // 似然平坦时 (图里没有 2D 雷达看到的墙) 权重均匀, 粒子云不散开, 协方差不会变大 —— 位姿其实只是
    // 里程计推算. 上层据此判断这个位姿有没有观测支撑.
    // 量级 (单测, 合成房间): 贴合 0.80; 地图里没有的圆弧在真值处 < 0.1, 但注入的粒子会在全图找到它
    //   最好的错解 —— 与墙 / 柱子棱相切处 0.27~0.32 (相切点 ±24deg 内的束都落在 sigma_hit 以内).
    double explained = 0.0;
    // 候选峰差 (2026-12-25 E09): 1 = 没有可与当前解竞争的别名; 0 = 旋转 90°/180° 的位姿同样
    // 解释这份扫描 (近方形轿厢). 只有 NDT 填 (见 Ndt2dLocalizer::update); AMCL 用 cluster_weight
    // 表达多峰, 保持 1.
    double peak_margin = 1.0;
};

struct AmclParticle
{
    double x = 0.0, y = 0.0, yaw = 0.0, weight = 0.0;
};

class AmclLocalizer
{
public:
    void configure(const AmclConfig & cfg);
    void setMap(const PlanarGrid & grid);
    /// 换一张同坐标系的地图（例如 ROI 窗口随车移动后重新裁剪），保留粒子云 / 估计状态。
    void refreshMap(const PlanarGrid & grid);
    bool ready() const { return map_.ready(); }

    /// 以 (x, y, yaw[rad]) 为中心的高斯初始化 (协方差同地图系). 会清掉已有的恢复统计.
    void initPose(double x, double y, double yaw,
                  double cov_xx, double cov_xy, double cov_yy, double cov_yaw);
    /// 全局初始化: 粒子均匀撒在已知自由格上, 航向均匀.
    bool initGlobal();

    /// 里程计累计位姿 (任意固定坐标系). 每次测量更新时取与上次的增量做运动传播.
    void setOdometry(double x, double y, double yaw);

    /// 一次测量更新. pts_base: 车体系下的 2D 点 (x 前 y 左), 只含有回波的束.
    /// sensor_x/sensor_y: 2D 雷达原点在 base_link 下的位置 (射线一致性从此点出发).
    /// 返回 false = 本次没有更新 (未初始化 / 地图未就绪 / 运动量未到 update_min_*).
    bool update(const std::vector<PlanarPoint> & pts_base);
    bool update(const std::vector<PlanarPoint> & pts_base, double sensor_x, double sensor_y);

    /// 只评估某一位姿对当前扫描的解释度 (0~1, 与 estimate().explained 同口径, 含射线一致性),
    /// 不改粒子云/状态. 供上层校验 /initialpose 候选是否明显输给当前 AMCL 位姿.
    double explainedAt(double x, double y, double yaw,
                       const std::vector<PlanarPoint> & pts_base,
                       double sensor_x, double sensor_y) const;

    AmclEstimate estimate() const { return est_; }
    int particleCount() const { return static_cast<int>(particles_.size()); }
    const std::vector<AmclParticle> & particles() const { return particles_; }
    int resampleCount() const { return resample_count_; }
    double wSlow() const { return w_slow_; }
    double wFast() const { return w_fast_; }
    /// 随机粒子注入比例 = (主模式平均似然的下降比例 - 死区) / (1 - 死区), 夹在 [0, 1] (0 = 没有待注入的粒子)
    double recoveryFraction() const;
    const AmclConfig & config() const { return cfg_; }

private:
    void sampleMotion(double dx, double dy, double dyaw);
    void measurementUpdate(const std::vector<PlanarPoint> & pts_base, double sensor_x, double sensor_y);
    /// 估计 (位姿 / 协方差) + 恢复统计量. w_old: 本帧更新前的权重; total: 更新后归一化前的权重和
    /// (0 = 本帧似然全为 0, 不更新统计量).
    void computeEstimate(const std::vector<double> & w_old, double total);
    void resample();
    int kldLimit(int k) const;
    int64_t binKey(double x, double y, double yaw) const;
    void drawRandomFree(AmclParticle & p);
    void resetFilterState();
    bool inFree(double x, double y) const;

    AmclConfig cfg_;
    AmclMap map_;
    std::vector<AmclParticle> particles_;
    AmclEstimate est_;
    std::mt19937_64 rng_;
    bool have_odom_ = false;        // setOdometry 调用过
    bool ever_updated_ = false;     // 做过至少一次测量更新
    double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;              // 最新里程计
    double ref_odom_x_ = 0.0, ref_odom_y_ = 0.0, ref_odom_yaw_ = 0.0;  // 上次更新时的里程计
    double w_slow_ = 0.0, w_fast_ = 0.0;
    int updates_since_seed_ = 0;    // 播种以来的更新次数 (恢复基线预热用)
    int updates_since_resample_ = 0;
    int resample_count_ = 0;
};

}  // namespace rosiwit_slam

#endif  // ROSIWIT_SLAM__ALGORITHMS__LOCALIZATION__AMCL__AMCL_LOCALIZER_HPP_
